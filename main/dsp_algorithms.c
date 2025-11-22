/**
 * @file dsp_algorithms.c
 * @brief 基于ESP-DSP库的高级数字信号处理算法实现
 */

#include "dsp_algorithms.h"
#include "esp_log.h"
#include "dsps_mul.h"
#include "dsps_fft2r.h"
#include "dsps_view.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG = "DSP_ALG";

// ==================== 扩展卡尔曼滤波实现 ====================

void ekf_init(extended_kalman_t *ekf, float dt)
{
    ekf->dt = dt;

    // 初始化状态向量 [pitch, roll, yaw, gyro_x_bias, gyro_y_bias, gyro_z_bias]
    memset(ekf->state, 0, sizeof(ekf->state));

    // 初始化协方差矩阵（较大的初始不确定性）
    for (int i = 0; i < 36; i++) {
        ekf->P[i] = (i % 7 == 0) ? 1.0f : 0.0f;  // 对角矩阵
    }

    // 初始化状态转移矩阵 F
    memset(ekf->F, 0, sizeof(ekf->F));
    ekf->F[0] = 1.0f; ekf->F[1] = dt;   // pitch = pitch + gyro_y * dt
    ekf->F[7] = 1.0f; ekf->F[6] = -dt;  // roll = roll - gyro_x * dt
    ekf->F[14] = 1.0f; ekf->F[11] = dt; // yaw = yaw + gyro_z * dt
    ekf->F[21] = 1.0f;  // gyro_x_bias = gyro_x_bias
    ekf->F[28] = 1.0f;  // gyro_y_bias = gyro_y_bias
    ekf->F[35] = 1.0f;  // gyro_z_bias = gyro_z_bias

    // 初始化观测矩阵 H（只观测姿态角）
    memset(ekf->H, 0, sizeof(ekf->H));
    ekf->H[0] = 1.0f;  // 观测pitch
    ekf->H[7] = 1.0f;  // 观测roll
    ekf->H[14] = 1.0f; // 观测yaw

    // 初始化过程噪声协方差 Q
    memset(ekf->Q, 0, sizeof(ekf->Q));
    ekf->Q[0] = 0.001f; ekf->Q[7] = 0.001f; ekf->Q[14] = 0.001f;  // 姿态噪声
    ekf->Q[21] = 0.0001f; ekf->Q[28] = 0.0001f; ekf->Q[35] = 0.0001f; // 陀螺仪偏差噪声

    // 初始化观测噪声协方差 R
    memset(ekf->R, 0, sizeof(ekf->R));
    ekf->R[0] = 0.1f; ekf->R[4] = 0.1f; ekf->R[8] = 0.1f;  // 加速度计噪声

    ESP_LOGI(TAG, "扩展卡尔曼滤波器初始化完成");
}

void ekf_predict(extended_kalman_t *ekf, float gyro_x, float gyro_y, float gyro_z)
{
    // 简化的卡尔曼预测（只更新姿态角）
    float dt = ekf->dt;

    // 更新状态（简化版）
    ekf->state[0] += dt * (gyro_y - ekf->state[4]);  // pitch
    ekf->state[1] += dt * -(gyro_x - ekf->state[3]); // roll
    ekf->state[2] += dt * (gyro_z - ekf->state[5]);  // yaw

    // 姿态角归一化到 [-180, 180]
    if (ekf->state[0] > 180.0f) ekf->state[0] -= 360.0f;
    if (ekf->state[0] < -180.0f) ekf->state[0] += 360.0f;
    if (ekf->state[1] > 180.0f) ekf->state[1] -= 360.0f;
    if (ekf->state[1] < -180.0f) ekf->state[1] += 360.0f;
    if (ekf->state[2] > 180.0f) ekf->state[2] -= 360.0f;
    if (ekf->state[2] < -180.0f) ekf->state[2] += 360.0f;

    // 偏差更新（简单积分）
    ekf->state[3] *= 0.999f;  // 陀螺仪偏差衰减
    ekf->state[4] *= 0.999f;
    ekf->state[5] *= 0.999f;
}

void ekf_update(extended_kalman_t *ekf, float accel_x, float accel_y, float accel_z,
                float *pitch, float *roll, float *yaw)
{
    // 计算观测值（从加速度计计算姿态角）
    float accel_pitch = atan2f(accel_y, sqrtf(accel_x * accel_x + accel_z * accel_z)) * 180.0f / M_PI;
    float accel_roll = atan2f(-accel_x, accel_z) * 180.0f / M_PI;

    // 简化的卡尔曼更新（使用互补滤波思想）
    float alpha = 0.98f;  // 融合系数

    // 融合陀螺仪积分和加速度计测量
    ekf->state[0] = alpha * ekf->state[0] + (1.0f - alpha) * accel_pitch;
    ekf->state[1] = alpha * ekf->state[1] + (1.0f - alpha) * accel_roll;

    // 更新陀螺仪偏差（简单估计）
    float pitch_error = accel_pitch - ekf->state[0];
    float roll_error = accel_roll - ekf->state[1];
    ekf->state[4] += 0.001f * pitch_error;  // pitch bias
    ekf->state[3] += 0.001f * roll_error;   // roll bias

    // 限制偏差范围
    ekf->state[3] = fmaxf(-2.0f, fminf(2.0f, ekf->state[3]));
    ekf->state[4] = fmaxf(-2.0f, fminf(2.0f, ekf->state[4]));
    ekf->state[5] = fmaxf(-2.0f, fminf(2.0f, ekf->state[5]));

    // 输出姿态角
    *pitch = ekf->state[0];
    *roll = ekf->state[1];
    *yaw = ekf->state[2];
}

// ==================== FIR滤波器实现 ====================

void fir_init(fir_filter_t *fir, const float *coeffs, float *delay_line, int num_coeffs)
{
    fir->coeffs = (float*)coeffs;
    fir->delay_line = delay_line;
    fir->num_coeffs = num_coeffs;
    fir->index = 0;

    memset(fir->delay_line, 0, num_coeffs * sizeof(float));
}

float fir_process(fir_filter_t *fir, float input)
{
    fir->delay_line[fir->index] = input;

    float output = 0.0f;
    int coeff_index = fir->index;

    for (int i = 0; i < fir->num_coeffs; i++) {
        output += fir->coeffs[i] * fir->delay_line[coeff_index];
        coeff_index--;
        if (coeff_index < 0) {
            coeff_index = fir->num_coeffs - 1;
        }
    }

    fir->index = (fir->index + 1) % fir->num_coeffs;
    return output;
}

void fir_lowpass_design(float *coeffs, int num_coeffs, float cutoff, int window_type)
{
    float M = num_coeffs - 1;
    float sum = 0.0f;

    // 计算理想低通滤波器脉冲响应
    for (int n = 0; n < num_coeffs; n++) {
        float m = n - M / 2.0f;
        if (fabsf(m) < 1e-6) {
            coeffs[n] = 2.0f * cutoff;
        } else {
            coeffs[n] = sinf(2.0f * M_PI * cutoff * m) / (M_PI * m);
        }
        sum += coeffs[n];
    }

    // 归一化
    for (int i = 0; i < num_coeffs; i++) {
        coeffs[i] /= sum;
    }

    // 应用窗函数
    switch (window_type) {
        case 0: // 汉明窗
            for (int n = 0; n < num_coeffs; n++) {
                coeffs[n] *= 0.54f - 0.46f * cosf(2.0f * M_PI * n / M);
            }
            break;
        case 1: // 汉宁窗
            for (int n = 0; n < num_coeffs; n++) {
                coeffs[n] *= 0.5f * (1.0f - cosf(2.0f * M_PI * n / M));
            }
            break;
        case 2: // 布莱克曼窗
            for (int n = 0; n < num_coeffs; n++) {
                coeffs[n] *= 0.42f - 0.5f * cosf(2.0f * M_PI * n / M) +
                            0.08f * cosf(4.0f * M_PI * n / M);
            }
            break;
    }
}

// ==================== IIR滤波器实现 ====================

void iir_init(iir_filter_t *iir, const float *b_coeffs, const float *a_coeffs,
              float *x_history, float *y_history, int b_order, int a_order)
{
    iir->b_coeffs = (float*)b_coeffs;
    iir->a_coeffs = (float*)a_coeffs;
    iir->x_history = x_history;
    iir->y_history = y_history;
    iir->b_order = b_order;
    iir->a_order = a_order;

    memset(iir->x_history, 0, (b_order + 1) * sizeof(float));
    memset(iir->y_history, 0, a_order * sizeof(float));
}

float iir_process(iir_filter_t *iir, float input)
{
    // 更新输入历史
    memmove(&iir->x_history[1], &iir->x_history[0], iir->b_order * sizeof(float));
    iir->x_history[0] = input;

    // 计算输出
    float output = 0.0f;
    for (int i = 0; i <= iir->b_order; i++) {
        output += iir->b_coeffs[i] * iir->x_history[i];
    }
    for (int i = 1; i <= iir->a_order; i++) {
        output -= iir->a_coeffs[i] * iir->y_history[i-1];
    }

    // 更新输出历史
    memmove(&iir->y_history[1], &iir->y_history[0], (iir->a_order - 1) * sizeof(float));
    iir->y_history[0] = output;

    return output;
}

void butterworth_lowpass_design(float *b_coeffs, float *a_coeffs, int order, float cutoff)
{
    // 简化的巴特沃斯滤波器设计（双线性变换）
    // 注意：这是一个简化版本，实际应用中可能需要更精确的设计方法

    float tan_wc = tanf(M_PI * cutoff);
    float sqrt2 = sqrtf(2.0f);

    if (order == 1) {
        // 一阶巴特沃斯
        float denom = 1.0f + sqrt2 * tan_wc + tan_wc * tan_wc;
        b_coeffs[0] = tan_wc * tan_wc / denom;
        b_coeffs[1] = tan_wc * tan_wc / denom;
        a_coeffs[0] = 1.0f;
        a_coeffs[1] = (2.0f * (tan_wc * tan_wc - 1.0f)) / denom;
        a_coeffs[2] = (1.0f - sqrt2 * tan_wc + tan_wc * tan_wc) / denom;
    } else if (order == 2) {
        // 二阶巴特沃斯
        float denom = 1.0f + sqrt2 * tan_wc + tan_wc * tan_wc;
        b_coeffs[0] = tan_wc * tan_wc / denom;
        b_coeffs[1] = 2.0f * tan_wc * tan_wc / denom;
        b_coeffs[2] = tan_wc * tan_wc / denom;
        a_coeffs[0] = 1.0f;
        a_coeffs[1] = (2.0f * (tan_wc * tan_wc - 1.0f)) / denom;
        a_coeffs[2] = (1.0f - sqrt2 * tan_wc + tan_wc * tan_wc) / denom;
    }
}

// ==================== FFT分析实现 ====================

esp_err_t fft_init(fft_analyzer_t *fft, int fft_size)
{
    if (fft_size & (fft_size - 1)) {
        ESP_LOGE(TAG, "FFT size must be power of 2");
        return ESP_ERR_INVALID_ARG;
    }

    fft->fft_size = fft_size;

    // 分配内存
    fft->input = malloc(fft_size * sizeof(float));
    fft->output_real = malloc(fft_size * sizeof(float));
    fft->output_imag = malloc(fft_size * sizeof(float));
    fft->magnitude = malloc(fft_size / 2 * sizeof(float));
    fft->window = malloc(fft_size * sizeof(float));
    fft->fft_work = malloc(fft_size * sizeof(float) * 2);

    if (!fft->input || !fft->output_real || !fft->output_imag ||
        !fft->magnitude || !fft->window || !fft->fft_work) {
        ESP_LOGE(TAG, "Failed to allocate memory for FFT");
        return ESP_ERR_NO_MEM;
    }

    // 初始化FFT表
    dsps_fft2r_init_fc32(fft->fft_work, fft_size);

    // 生成汉宁窗
    for (int i = 0; i < fft_size; i++) {
        fft->window[i] = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (fft_size - 1)));
    }

    ESP_LOGI(TAG, "FFT analyzer initialized with size %d", fft_size);
    return ESP_OK;
}

void fft_analyze(fft_analyzer_t *fft, const float *data, float sample_rate)
{
    // 应用窗函数
    fft_apply_window(fft, (float*)data);

    // 复制到输出缓冲区
    memcpy(fft->output_real, fft->input, fft->fft_size * sizeof(float));
    memset(fft->output_imag, 0, fft->fft_size * sizeof(float));

    // 执行FFT（使用正确的API）
    dsps_fft2r_fc32(fft->output_real, fft->fft_size);
    dsps_bit_rev_fc32(fft->output_real, fft->fft_size);

    // 转换为复数形式
    for (int i = 0; i < fft->fft_size / 2; i++) {
        fft->output_imag[i] = fft->output_real[fft->fft_size - 1 - i];
        fft->output_imag[fft->fft_size - 1 - i] = 0;
    }

    // 计算幅值谱
    for (int i = 0; i < fft->fft_size / 2; i++) {
        fft->magnitude[i] = sqrtf(fft->output_real[i] * fft->output_real[i] +
                                   fft->output_imag[i] * fft->output_imag[i]);
    }
}

void fft_apply_window(fft_analyzer_t *fft, float *data)
{
    for (int i = 0; i < fft->fft_size; i++) {
        fft->input[i] = data[i] * fft->window[i];
    }
}

void fft_get_features(fft_analyzer_t *fft, float sample_rate, motion_features_t *features)
{
    float freq_resolution = sample_rate / fft->fft_size;
    float total_energy = 0.0f;
    float weighted_sum = 0.0f;
    float max_magnitude = 0.0f;
    int peak_bin = 0;

    // 计算频谱特征
    for (int i = 1; i < fft->fft_size / 2; i++) {
        float magnitude = fft->magnitude[i];
        float frequency = i * freq_resolution;

        total_energy += magnitude * magnitude;
        weighted_sum += frequency * magnitude * magnitude;

        if (magnitude > max_magnitude) {
            max_magnitude = magnitude;
            peak_bin = i;
        }
    }

    features->spectral_centroid = total_energy > 0 ? weighted_sum / total_energy : 0.0f;
    features->peak_frequency = peak_bin * freq_resolution;
}

// ==================== 信号特征提取 ====================

void calculate_signal_features(const float *data, int length, motion_features_t *features)
{
    // 计算均值
    float mean = 0.0f;
    for (int i = 0; i < length; i++) {
        mean += data[i];
    }
    mean /= length;

    // 计算方差、标准差、偏度、峰度
    float variance = 0.0f;
    float skewness_sum = 0.0f;
    float kurtosis_sum = 0.0f;
    float sum_sq = 0.0f;

    for (int i = 0; i < length; i++) {
        float diff = data[i] - mean;
        float diff_sq = diff * diff;
        variance += diff_sq;
        sum_sq += diff_sq;
        skewness_sum += diff * diff_sq;
        kurtosis_sum += diff_sq * diff_sq;
    }

    variance /= length;
    float std_dev = sqrtf(variance);
    features->variance = variance;
    features->rms = sqrtf(sum_sq / length);

    // 计算偏度和峰度
    if (std_dev > 1e-6) {
        float std_dev_cubed = std_dev * std_dev * std_dev;
        float std_dev_fourth = std_dev_cubed * std_dev;
        features->skewness = skewness_sum / (length * std_dev_cubed);
        features->kurtosis = kurtosis_sum / (length * std_dev_fourth) - 3.0f;
    } else {
        features->skewness = 0.0f;
        features->kurtosis = 0.0f;
    }

    // 计算能量
    features->energy = 0.0f;
    for (int i = 0; i < length; i++) {
        features->energy += data[i] * data[i];
    }
    features->energy /= length;

    // 计算零交叉率
    int crossings = 0;
    for (int i = 1; i < length; i++) {
        if ((data[i] >= 0 && data[i-1] < 0) || (data[i] < 0 && data[i-1] >= 0)) {
            crossings++;
        }
    }
    features->zero_crossing_rate = (float)crossings / (length - 1);
}

// ==================== 自适应滤波器 ====================

void adaptive_filter_lms(const float *input, const float *desired, float *output,
                        float *weights, float *error, int num_weights, float mu)
{
    // 计算滤波器输出
    float y = 0.0f;
    for (int i = 0; i < num_weights; i++) {
        y += weights[i] * input[i];
    }

    // 计算误差
    float e = *desired - y;
    *output = y;
    *error = e;

    // 更新权重
    for (int i = 0; i < num_weights; i++) {
        weights[i] += mu * e * input[i];
    }
}

// ==================== 峰值检测（亚像素精度） ====================

int peak_detection_interp(const float *data, int length, float *peaks,
                         float *peak_values, int max_peaks, float threshold)
{
    int count = 0;

    for (int i = 1; i < length - 1; i++) {
        if (data[i] > threshold &&
            data[i] > data[i-1] &&
            data[i] > data[i+1]) {

            if (count < max_peaks) {
                // 二次插值提高精度
                float alpha = data[i-1];
                float beta = data[i];
                float gamma = data[i+1];

                float delta = 0.5f * (alpha - gamma) / (alpha - 2.0f * beta + gamma);
                float peak_pos = i + delta;
                float peak_val = beta - 0.25f * (alpha - gamma) * delta;

                peaks[count] = peak_pos;
                peak_values[count] = peak_val;
                count++;
            }
        }
    }

    return count;
}