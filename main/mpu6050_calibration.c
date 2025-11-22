/**
 * @file mpu6050_calibration.c
 * @brief MPU6050校准管理模块实现
 */

#include "mpu6050_calibration.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_timer.h"
#include "startup_config.h"
#include <string.h>
#include <math.h>

static const char *TAG = "MPU_CALIB";
static const char *NVS_NAMESPACE = "mpu6050";
static const char *CALIB_KEY = "calibration";

// 全局校准值和状态
static mpu6050_calibration_t current_calibration = {0};
static calibration_status_t calib_status = CALIBRATION_NOT_DONE;
static TaskHandle_t background_task_handle = NULL;

esp_err_t calibration_init(void)
{
    // 尝试从NVS加载校准值
    esp_err_t ret = calibration_load_from_nvs(&current_calibration);
    if (ret == ESP_OK) {
        calib_status = CALIBRATION_FULL_DONE;
        ESP_LOGI(TAG, "从NVS加载校准值成功");
        ESP_LOGI(TAG, "陀螺仪偏移: X=%.3f, Y=%.3f, Z=%.3f",
                 current_calibration.gyro_x_offset,
                 current_calibration.gyro_y_offset,
                 current_calibration.gyro_z_offset);
        ESP_LOGI(TAG, "加速度计偏移: X=%.3f, Y=%.3f, Z=%.3f",
                 current_calibration.accel_x_offset,
                 current_calibration.accel_y_offset,
                 current_calibration.accel_z_offset);
    } else {
        ESP_LOGW(TAG, "NVS中没有保存的校准值，将进行快速校准");

        // 执行快速校准
        ret = calibration_quick(&current_calibration);
        if (ret == ESP_OK) {
            calib_status = CALIBRATION_QUICK_DONE;
            ESP_LOGI(TAG, "快速校准完成");
        } else {
            ESP_LOGE(TAG, "快速校准失败");
            calib_status = CALIBRATION_ERROR;
        }
    }

    return ESP_OK;
}

esp_err_t calibration_load_from_nvs(mpu6050_calibration_t *calibration)
{
    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);

    if (ret != ESP_OK) {
        return ret;
    }

    size_t required_size = sizeof(mpu6050_calibration_t);
    ret = nvs_get_blob(nvs_handle, CALIB_KEY, calibration, &required_size);
    nvs_close(nvs_handle);

    return ret;
}

esp_err_t calibration_save_to_nvs(const mpu6050_calibration_t *calibration)
{
    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "打开NVS失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nvs_set_blob(nvs_handle, CALIB_KEY, calibration, sizeof(mpu6050_calibration_t));
    if (ret == ESP_OK) {
        ret = nvs_commit(nvs_handle);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "校准值已保存到NVS");
        }
    }

    nvs_close(nvs_handle);
    return ret;
}

esp_err_t calibration_quick(mpu6050_calibration_t *calibration)
{
    ESP_LOGI(TAG, "开始快速校准（%d个样本）...", QUICK_CALIBRATION_SAMPLES);

    float gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
    float accel_x_sum = 0, accel_y_sum = 0, accel_z_sum = 0;
    int valid_samples = 0;

    for (int i = 0; i < QUICK_CALIBRATION_SAMPLES; i++) {
        mpu6050_data_t data;
        if (mpu6050_read_data(&data) == ESP_OK) {
            gyro_x_sum += data.gyro_x;
            gyro_y_sum += data.gyro_y;
            gyro_z_sum += data.gyro_z;
            accel_x_sum += data.accel_x;
            accel_y_sum += data.accel_y;
            accel_z_sum += data.accel_z;
            valid_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(50)); // 50ms间隔
    }

    if (valid_samples > 0) {
        calibration->gyro_x_offset = gyro_x_sum / valid_samples;
        calibration->gyro_y_offset = gyro_y_sum / valid_samples;
        calibration->gyro_z_offset = gyro_z_sum / valid_samples;
        calibration->accel_x_offset = accel_x_sum / valid_samples;
        calibration->accel_y_offset = accel_y_sum / valid_samples;
        calibration->accel_z_offset = (accel_z_sum / valid_samples) - 1.0f; // Z轴应为1g

        ESP_LOGI(TAG, "快速校准完成（有效样本: %d）", valid_samples);
        return ESP_OK;
    }

    ESP_LOGE(TAG, "快速校准失败：无有效样本");
    return ESP_FAIL;
}

esp_err_t calibration_full(mpu6050_calibration_t *calibration)
{
    ESP_LOGI(TAG, "开始完整校准（%d个样本）...", CALIBRATION_SAMPLES);

    float gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
    float accel_x_sum = 0, accel_y_sum = 0, accel_z_sum = 0;
    int valid_samples = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        mpu6050_data_t data;
        if (mpu6050_read_data(&data) == ESP_OK) {
            gyro_x_sum += data.gyro_x;
            gyro_y_sum += data.gyro_y;
            gyro_z_sum += data.gyro_z;
            accel_x_sum += data.accel_x;
            accel_y_sum += data.accel_y;
            accel_z_sum += data.accel_z;
            valid_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // 10ms间隔

        if (i % 20 == 0 && i > 0) {
            ESP_LOGD(TAG, "校准进度: %d%%", (i * 100) / CALIBRATION_SAMPLES);
        }
    }

    if (valid_samples > 0) {
        calibration->gyro_x_offset = gyro_x_sum / valid_samples;
        calibration->gyro_y_offset = gyro_y_sum / valid_samples;
        calibration->gyro_z_offset = gyro_z_sum / valid_samples;
        calibration->accel_x_offset = accel_x_sum / valid_samples;
        calibration->accel_y_offset = accel_y_sum / valid_samples;
        calibration->accel_z_offset = (accel_z_sum / valid_samples) - 1.0f; // Z轴应为1g

        ESP_LOGI(TAG, "完整校准完成（有效样本: %d）", valid_samples);
        ESP_LOGI(TAG, "陀螺仪偏移: X=%.3f, Y=%.3f, Z=%.3f",
                 calibration->gyro_x_offset,
                 calibration->gyro_y_offset,
                 calibration->gyro_z_offset);
        ESP_LOGI(TAG, "加速度计偏移: X=%.3f, Y=%.3f, Z=%.3f",
                 calibration->accel_x_offset,
                 calibration->accel_y_offset,
                 calibration->accel_z_offset);

        return ESP_OK;
    }

    ESP_LOGE(TAG, "完整校准失败：无有效样本");
    return ESP_FAIL;
}

calibration_status_t calibration_get_status(void)
{
    return calib_status;
}

void background_calibration_task(void *parameter)
{
    // 等待指定时间后开始校准
    vTaskDelay(pdMS_TO_TICKS(CALIBRATION_DELAY_MS));

    ESP_LOGI(TAG, "开始后台自动校准...");

    mpu6050_calibration_t new_calibration;
    esp_err_t ret = calibration_full(&new_calibration);

    if (ret == ESP_OK) {
        // 检查新校准值是否合理
        float gyro_diff = fabsf(new_calibration.gyro_x_offset - current_calibration.gyro_x_offset) +
                         fabsf(new_calibration.gyro_y_offset - current_calibration.gyro_y_offset) +
                         fabsf(new_calibration.gyro_z_offset - current_calibration.gyro_z_offset);

        // 如果差异较大，更新校准值
        if (gyro_diff > 0.5f || calib_status == CALIBRATION_QUICK_DONE) {
            memcpy(&current_calibration, &new_calibration, sizeof(mpu6050_calibration_t));
            calib_status = CALIBRATION_FULL_DONE;

            #if SAVE_CALIBRATION_TO_NVS
            calibration_save_to_nvs(&current_calibration);
            #endif

            ESP_LOGI(TAG, "后台校准完成，校准值已更新");
        } else {
            ESP_LOGI(TAG, "后台校准完成，校准值变化较小，保持原值");
        }
    } else {
        ESP_LOGE(TAG, "后台校准失败");
    }

    background_task_handle = NULL;
    vTaskDelete(NULL);
}

esp_err_t calibration_start_background_task(void)
{
    if (background_task_handle != NULL) {
        ESP_LOGW(TAG, "后台校准任务已在运行");
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t ret = xTaskCreate(
        background_calibration_task,
        "mpu_calib",
        4096,
        NULL,
        5, // 优先级
        &background_task_handle
    );

    if (ret == pdPASS) {
        ESP_LOGI(TAG, "后台校准任务已启动，将在%d秒后开始", CALIBRATION_DELAY_MS / 1000);
        return ESP_OK;
    }

    ESP_LOGE(TAG, "创建后台校准任务失败");
    return ESP_FAIL;
}

bool calibration_needs_recalibration(const mpu6050_data_t *mpu_data)
{
    #if FORCE_RECALIBRATION_ON_ERROR
    // 检查数据是否异常
    if (fabsf(mpu_data->gyro_x) > 10.0f || fabsf(mpu_data->gyro_y) > 10.0f || fabsf(mpu_data->gyro_z) > 10.0f) {
        ESP_LOGW(TAG, "检测到陀螺仪数据异常，可能需要重新校准");
        return true;
    }

    // 静止状态下检查加速度
    float accel_magnitude = sqrtf(mpu_data->accel_x * mpu_data->accel_x +
                                  mpu_data->accel_y * mpu_data->accel_y +
                                  mpu_data->accel_z * mpu_data->accel_z);

    if (fabsf(accel_magnitude - 1.0f) > 0.2f) {
        ESP_LOGW(TAG, "检测到加速度数据异常，可能需要重新校准");
        return true;
    }
    #endif

    return false;
}

esp_err_t calibration_get_current(mpu6050_calibration_t *calibration)
{
    if (calib_status == CALIBRATION_ERROR) {
        return ESP_ERR_INVALID_STATE;
    }

    memcpy(calibration, &current_calibration, sizeof(mpu6050_calibration_t));
    return ESP_OK;
}

esp_err_t calibration_force_recalibrate(void)
{
    ESP_LOGI(TAG, "开始强制重新校准...");

    esp_err_t ret = calibration_full(&current_calibration);
    if (ret == ESP_OK) {
        calib_status = CALIBRATION_FULL_DONE;

        #if SAVE_CALIBRATION_TO_NVS
        calibration_save_to_nvs(&current_calibration);
        #endif

        ESP_LOGI(TAG, "强制校准完成，校准值已更新");
        return ESP_OK;
    }

    ESP_LOGE(TAG, "强制校准失败");
    return ESP_FAIL;
}