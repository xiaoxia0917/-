/**
 * @file esp_dsp_lib.c
 * @brief ESP-DSP库的正确实现
 */

#include "esp_dsp_lib.h"
#include "esp_log.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "ESP_DSP";

esp_err_t esp_dsp_fft_init(esp_dsp_fft_t *fft, int size)
{
    if (size & (size - 1)) {
        ESP_LOGE(TAG, "FFT size must be power of 2");
        return ESP_ERR_INVALID_ARG;
    }

    fft->size = size;

    // 分配内存（数据格式：Re[0], Im[0], Re[1], Im[1], ... Re[N-1], Im[N-1]）
    fft->data = (float*)malloc(size * 2 * sizeof(float));
    fft->magnitude = (float*)malloc(size / 2 * sizeof(float));
    fft->window = (float*)malloc(size * sizeof(float));

    if (!fft->data || !fft->magnitude || !fft->window) {
        ESP_LOGE(TAG, "Failed to allocate memory");
        esp_dsp_fft_free(fft);
        return ESP_ERR_NO_MEM;
    }

    // 初始化FFT表（传入NULL表示内部自动分配）
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, size);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize FFT table: %d", ret);
        return ret;
    }

    // 生成汉宁窗
    for (int i = 0; i < size; i++) {
        fft->window[i] = 0.5f * (1.0f - cosf(2.0f * M_PI * i / (size - 1)));
    }

    ESP_LOGI(TAG, "ESP-DSP FFT initialized with size %d", size);
    return ESP_OK;
}

esp_err_t esp_dsp_fft_process(esp_dsp_fft_t *fft, const float *input)
{
    // 应用窗函数并复制数据
    for (int i = 0; i < fft->size; i++) {
        fft->data[i] = input[i] * fft->window[i];
        fft->data[fft->size + i] = 0.0f;  // 虚部设为0
    }

    // 执行FFT（2个实数同时变换）
    esp_err_t ret = dsps_fft2r_fc32(fft->data, fft->size);
    if (ret != ESP_OK) {
        return ret;
    }

    // 位反转
    ret = dsps_bit_rev_fc32(fft->data, fft->size);
    if (ret != ESP_OK) {
        return ret;
    }

    // 转换为实数结果
    ret = dsps_cplx2reC_fc32_ansi(fft->data, fft->size);
    if (ret != ESP_OK) {
        return ret;
    }

    // 计算幅值谱
    for (int i = 0; i < fft->size / 2; i++) {
        float real_part = fft->data[i];
        float imag_part = fft->data[fft->size + i];
        fft->magnitude[i] = sqrtf(real_part * real_part + imag_part * imag_part);
    }

    return ESP_OK;
}

void esp_dsp_fft_get_spectrum(esp_dsp_fft_t *fft, float *frequency,
                               float *magnitude, float sample_rate)
{
    float freq_resolution = sample_rate / fft->size;

    for (int i = 0; i < fft->size / 2; i++) {
        frequency[i] = i * freq_resolution;
        magnitude[i] = fft->magnitude[i];
    }
}

void esp_dsp_fft_free(esp_dsp_fft_t *fft)
{
    if (fft) {
        free(fft->data);
        free(fft->magnitude);
        free(fft->window);
        fft->data = NULL;
        fft->magnitude = NULL;
        fft->window = NULL;
    }
}