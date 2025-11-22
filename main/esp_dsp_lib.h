/**
 * @file esp_dsp_lib.h
 * @brief 正确使用ESP-DSP库的封装
 */

#ifndef ESP_DSP_LIB_H
#define ESP_DSP_LIB_H

#include "esp_err.h"
#include "esp_dsp.h"
#include "dsps_fft2r.h"
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// ESP-DSP FFT封装
typedef struct {
    float *data;        // 输入/输出数据（2*N大小，实部虚部交替）
    float *magnitude;   // 幅值谱
    float *window;      // 窗函数
    int size;           // FFT大小
} esp_dsp_fft_t;

/**
 * @brief 初始化ESP-DSP FFT
 * @param fft FFT结构体
 * @param size FFT大小（必须是2的幂）
 * @return ESP_OK 成功
 */
esp_err_t esp_dsp_fft_init(esp_dsp_fft_t *fft, int size);

/**
 * @brief 执行FFT分析
 * @param fft FFT结构体
 * @param input 输入数据（实数）
 * @return ESP_OK 成功
 */
esp_err_t esp_dsp_fft_process(esp_dsp_fft_t *fft, const float *input);

/**
 * @brief 获取幅值谱
 * @param fft FFT结构体
 * @param frequency 频率数组输出
 * @param magnitude 幅值数组输出
 * @param sample_rate 采样率
 */
void esp_dsp_fft_get_spectrum(esp_dsp_fft_t *fft, float *frequency,
                               float *magnitude, float sample_rate);

/**
 * @brief 释放FFT资源
 * @param fft FFT结构体
 */
void esp_dsp_fft_free(esp_dsp_fft_t *fft);

#ifdef __cplusplus
}
#endif

#endif // ESP_DSP_LIB_H