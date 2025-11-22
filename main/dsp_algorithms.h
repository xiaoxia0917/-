/**
 * @file dsp_algorithms.h
 * @brief 基于ESP-DSP库的高级数字信号处理算法
 */

#ifndef DSP_ALGORITHMS_H
#define DSP_ALGORITHMS_H

#include "esp_err.h"
#include "esp_dsp.h"
#include "dsps_math.h"
#include "dsps_fft2r.h"
#include "dsps_mul.h"
#include "mpu6050.h"
#include "euler_angles.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

//卡尔曼滤波器结构体（扩展版）
typedef struct {
    // 状态向量 [pitch, roll, yaw, gyro_x_bias, gyro_y_bias, gyro_z_bias]
    float state[6];

    // 状态协方差矩阵 (6x6)
    float P[36];

    // 状态转移矩阵 (6x6)
    float F[36];

    // 观测矩阵 (3x6)
    float H[18];

    // 过程噪声协方差 (6x6)
    float Q[36];

    // 观测噪声协方差 (3x3)
    float R[9];

    // 卡尔曼增益 (6x3)
    float K[18];

    // 临时矩阵
    float temp1[36];
    float temp2[36];
    float temp3[18];

    // 时间步长
    float dt;
} extended_kalman_t;

// FIR滤波器结构体
typedef struct {
    float *coeffs;      // 滤波器系数
    float *delay_line;  // 延迟线
    int num_coeffs;     // 系数个数
    int index;          // 当前索引
} fir_filter_t;

// IIR滤波器结构体
typedef struct {
    float *b_coeffs;    // 前向系数
    float *a_coeffs;    // 反馈系数
    float *x_history;   // 输入历史
    float *y_history;   // 输出历史
    int b_order;        // 前向阶数
    int a_order;        // 反馈阶数
} iir_filter_t;

// FFT分析结构体
typedef struct {
    float *input;       // 输入缓冲区
    float *output_real; // 输出实部
    float *output_imag; // 输出虚部
    float *magnitude;   // 幅值谱
    float *window;      // 窗函数
    int fft_size;       // FFT大小
    float *fft_work;    // FFT工作缓冲区
} fft_analyzer_t;

// 运动特征提取结构体
typedef struct {
    float energy;       // 信号能量
    float zero_crossing_rate; // 零交叉率
    float spectral_centroid;  // 频谱质心
    float peak_frequency;     // 峰值频率
    float rms;          // 均方根值
    float variance;     // 方差
    float skewness;     // 偏度
    float kurtosis;     // 峰度
} motion_features_t;

// ==================== 卡尔曼滤波算法 ====================

/**
 * @brief 初始化扩展卡尔曼滤波器
 * @param ekf EKF结构体
 * @param dt 时间步长
 */
void ekf_init(extended_kalman_t *ekf, float dt);

/**
 * @brief 扩展卡尔曼滤波预测步骤
 * @param ekf EKF结构体
 * @param gyro_x 陀螺仪X轴角速度
 * @param gyro_y 陀螺仪Y轴角速度
 * @param gyro_z 陀螺仪Z轴角速度
 */
void ekf_predict(extended_kalman_t *ekf, float gyro_x, float gyro_y, float gyro_z);

/**
 * @brief 扩展卡尔曼滤波更新步骤
 * @param ekf EKF结构体
 * @param accel_x 加速度计X轴
 * @param accel_y 加速度计Y轴
 * @param accel_z 加速度计Z轴
 * @param pitch 输出pitch角
 * @param roll 输出roll角
 * @param yaw 输出yaw角
 */
void ekf_update(extended_kalman_t *ekf, float accel_x, float accel_y, float accel_z,
                float *pitch, float *roll, float *yaw);

// ==================== FIR滤波器 ====================

/**
 * @brief 初始化FIR滤波器
 * @param fir FIR结构体
 * @param coeffs 系数数组
 * @param delay_line 延迟线缓冲区
 * @param num_coeffs 系数个数
 */
void fir_init(fir_filter_t *fir, const float *coeffs, float *delay_line, int num_coeffs);

/**
 * @brief FIR滤波器处理
 * @param fir FIR结构体
 * @param input 输入值
 * @return 滤波后输出
 */
float fir_process(fir_filter_t *fir, float input);

/**
 * @brief 创建低通FIR滤波器系数（使用窗函数法）
 * @param coeffs 输出系数数组
 * @param num_coeffs 系数个数
 * @param cutoff 截止频率（归一化）
 * @param window_type 窗类型
 */
void fir_lowpass_design(float *coeffs, int num_coeffs, float cutoff, int window_type);

// ==================== IIR滤波器 ====================

/**
 * @brief 初始化IIR滤波器
 * @param iir IIR结构体
 * @param b_coeffs 前向系数
 * @param a_coeffs 反馈系数
 * @param x_history 输入历史缓冲区
 * @param y_history 输出历史缓冲区
 * @param b_order 前向阶数
 * @param a_order 反馈阶数
 */
void iir_init(iir_filter_t *iir, const float *b_coeffs, const float *a_coeffs,
              float *x_history, float *y_history, int b_order, int a_order);

/**
 * @brief IIR滤波器处理
 * @param iir IIR结构体
 * @param input 输入值
 * @return 滤波后输出
 */
float iir_process(iir_filter_t *iir, float input);

/**
 * @brief 设计Butterworth低通IIR滤波器
 * @param b_coeffs 输出前向系数
 * @param a_coeffs 输出反馈系数
 * @param order 滤波器阶数
 * @param cutoff 截止频率（归一化）
 */
void butterworth_lowpass_design(float *b_coeffs, float *a_coeffs, int order, float cutoff);

// ==================== FFT频谱分析 ====================

/**
 * @brief 初始化FFT分析器
 * @param fft FFT结构体
 * @param fft_size FFT大小（必须是2的幂）
 */
esp_err_t fft_init(fft_analyzer_t *fft, int fft_size);

/**
 * @brief 执行FFT分析
 * @param fft FFT结构体
 * @param data 输入数据
 * @param sample_rate 采样率
 */
void fft_analyze(fft_analyzer_t *fft, const float *data, float sample_rate);

/**
 * @brief 获取频谱特征
 * @param fft FFT结构体
 * @param sample_rate 采样率
 * @param features 输出特征
 */
void fft_get_features(fft_analyzer_t *fft, float sample_rate, motion_features_t *features);

/**
 * @brief 应用窗函数
 * @param fft FFT结构体
 * @param data 输入数据
 */
void fft_apply_window(fft_analyzer_t *fft, float *data);

// ==================== 高级信号处理算法 ====================

/**
 * @brief 计算信号统计特征
 * @param data 输入数据
 * @param length 数据长度
 * @param features 输出特征
 */
void calculate_signal_features(const float *data, int length, motion_features_t *features);

/**
 * @brief 自适应滤波器（LMS算法）
 * @param input 输入信号
 * @param desired 期望信号
 * @param output 输出信号
 * @param weights 滤波器权重
 * @param error 误差信号
 * @param num_weights 权重个数
 * @param mu 学习率
 */
void adaptive_filter_lms(const float *input, const float *desired, float *output,
                        float *weights, float *error, int num_weights, float mu);

/**
 * @brief 希尔伯特变换（用于包络检测）
 * @param real_in 输入实部
 * @param imag_out 输出虚部
 * @param envelope 输出包络
 * @param length 数据长度
 */
void hilbert_transform(const float *real_in, float *imag_out, float *envelope, int length);

/**
 * @peak 峰值检测与插值（亚像素精度）
 * @param data 输入数据
 * @param length 数据长度
 * @param peaks 输出峰值位置
 * *peak_values 输出峰值幅值
 * @param max_peaks 最大峰值数
 * @param threshold 阈值
 * @return 检测到的峰值数
 */
int peak_detection_interp(const float *data, int length, float *peaks,
                         float *peak_values, int max_peaks, float threshold);

/**
 * @brief 计算互相关函数
 * @param x 信号x
 * @param y 信号y
 * @param length 信号长度
 * @param correlation 输出互相关
 * @param max_lag 最大延迟
 */
void cross_correlation(const float *x, const float *y, int length,
                      float *correlation, int max_lag);

/**
 * @brief 小波变换（简化版Haar小波）
 * @param input 输入信号
 * @param approx 输出近似系数
 * @param detail 输出细节系数
 * @param length 信号长度（必须是2的幂）
 */
void haar_wavelet_transform(const float *input, float *approx, float *detail, int length);

#ifdef __cplusplus
}
#endif

#endif // DSP_ALGORITHMS_H