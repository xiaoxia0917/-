/**
 * @file mpu6050_calibration.h
 * @brief MPU6050校准管理模块
 *
 * 提供快速校准、校准值保存和自动校准功能
 */

#ifndef MPU6050_CALIBRATION_H
#define MPU6050_CALIBRATION_H

#include "esp_err.h"
#include "mpu6050.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

// 校准状态枚举
typedef enum {
    CALIBRATION_NOT_DONE,      // 未校准
    CALIBRATION_QUICK_DONE,    // 快速校准完成
    CALIBRATION_FULL_DONE,     // 完整校准完成
    CALIBRATION_ERROR          // 校准错误
} calibration_status_t;

/**
 * @brief 初始化校准模块
 * @return ESP_OK 成功
 */
esp_err_t calibration_init(void);

/**
 * @brief 从NVS加载保存的校准值
 * @param calibration 输出的校准值
 * @return ESP_OK 成功
 * @return ESP_ERR_NOT_FOUND 没有保存的校准值
 */
esp_err_t calibration_load_from_nvs(mpu6050_calibration_t *calibration);

/**
 * @brief 保存校准值到NVS
 * @param calibration 要保存的校准值
 * @return ESP_OK 成功
 */
esp_err_t calibration_save_to_nvs(const mpu6050_calibration_t *calibration);

/**
 * @brief 执行快速校准（20个样本）
 * @param calibration 输出的校准值
 * @return ESP_OK 成功
 */
esp_err_t calibration_quick(mpu6050_calibration_t *calibration);

/**
 * @brief 执行完整校准（100个样本）
 * @param calibration 输出的校准值
 * @return ESP_OK 成功
 */
esp_err_t calibration_full(mpu6050_calibration_t *calibration);

/**
 * @brief 获取校准状态
 * @return 校准状态
 */
calibration_status_t calibration_get_status(void);

/**
 * @brief 启动后台校准任务
 * @return ESP_OK 成功
 */
esp_err_t calibration_start_background_task(void);

/**
 * @brief 检查是否需要重新校准
 * @param mpu_data 当前MPU6050数据
 * @return true 需要重新校准
 * @return false 不需要重新校准
 */
bool calibration_needs_recalibration(const mpu6050_data_t *mpu_data);

/**
 * @brief 获取当前有效的校准值
 * @param calibration 输出的校准值
 * @return ESP_OK 成功
 */
esp_err_t calibration_get_current(mpu6050_calibration_t *calibration);

/**
 * @brief 强制重新校准并保存
 * @return ESP_OK 成功
 */
esp_err_t calibration_force_recalibrate(void);

#ifdef __cplusplus
}
#endif

#endif // MPU6050_CALIBRATION_H