/**
 * @file mpu6050.c
 * @brief MPU6050 六轴姿态传感器驱动程序实现
 *
 * 本文件实现了MPU6050传感器的完整驱动功能，包括：
 * - I2C通信协议实现
 * - 传感器初始化和配置
 * - 多轴传感器数据读取
 * - 传感器校准功能
 * - 数据格式转换
 *
 * 技术细节：
 * - 标准I2C通信协议
 * - 自动设备检测
 * - 优化的数据读取流程
 * - 完整的错误处理
 * - 符合MPU6050数据手册规范
 */

#include "mpu6050.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <math.h>

// 标签用于日志输出
static const char *TAG = "MPU6050";

// 全局变量：存储当前使用的I2C端口
static i2c_port_t i2c_port = I2C_NUM_0;

/**
 * @brief 初始化MPU6050传感器
 *
 * 执行MPU6050的完整初始化序列：
 * 1. 配置I2C接口和时钟
 * 2. 检测设备存在性（WHO_AM_I寄存器）
 * 3. 复位设备到默认状态
 * 4. 唤醒传感器并配置工作模式
 * 5. 设置采样率和数字滤波器
 * 6. 配置传感器量程范围
 *
 * 注意：即使MPU6050检测失败也会返回ESP_OK，让系统能继续运行
 *
 * @param i2c_num I2C端口号
 * @param sda_pin SDA数据引脚
 * @param scl_pin SCL时钟引脚
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 * @return ESP_FAIL I2C配置失败
 */
esp_err_t mpu6050_init(i2c_port_t i2c_num, gpio_num_t sda_pin, gpio_num_t scl_pin) {
    i2c_port = i2c_num;

    ESP_LOGI(TAG, "配置I2C接口 - SDA: %d, SCL: %d", sda_pin, scl_pin);

    // 配置I2C参数
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sda_pin,
        .scl_io_num = scl_pin,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,    // 启用SDA上拉电阻
        .scl_pullup_en = GPIO_PULLUP_ENABLE,    // 启用SCL上拉电阻
        .master.clk_speed = MPU6050_I2C_CLK_SPEED,  // 设置I2C时钟频率
    };

    // 配置I2C参数
    esp_err_t ret = i2c_param_config(i2c_port, &conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C参数配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 安装I2C驱动
    ret = i2c_driver_install(i2c_port, conf.mode, 0, 0, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C驱动安装失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGD(TAG, "I2C接口配置成功");
    // 减少等待时间以提高启动速度
    vTaskDelay(pdMS_TO_TICKS(10));  // 减少到10ms

    // 检测MPU6050设备存在性
    uint8_t who_am_i_reg = MPU6050_WHO_AM_I;
    uint8_t who_am_i_val = 0;

    ret = i2c_master_write_read_device(i2c_port, MPU6050_ADDR,
                                        &who_am_i_reg, 1,
                                        &who_am_i_val, 1,
                                        pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "MPU6050未检测到 (I2C错误: %s)", esp_err_to_name(ret));
        ESP_LOGW(TAG, "系统将继续运行，但MPU6050功能不可用");
        return ESP_OK;  // 不返回错误，让系统继续运行
    }

    // 验证设备ID
    if (who_am_i_val != MPU6050_EXPECTED_ID) {
        ESP_LOGW(TAG, "MPU6050设备ID不匹配 (期望: 0x%02x, 实际: 0x%02x)",
                 MPU6050_EXPECTED_ID, who_am_i_val);
        return ESP_OK;  // 不返回错误，让系统继续运行
    }

    ESP_LOGD(TAG, "MPU6050检测成功 (设备ID: 0x%02x)", who_am_i_val);

    // 1. 复位设备到默认状态（可选：跳过复位以加快启动）
    #ifdef CONFIG_MPU6050_RESET_ON_INIT
        uint8_t reset_data[] = {MPU6050_PWR_MGMT_1, 0x80};  // 复位位
        ret = i2c_master_write_to_device(i2c_port, MPU6050_ADDR, reset_data, 2,
                                          pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));
        if (ret == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(50));  // 减少等待时间
            ESP_LOGD(TAG, "MPU6050设备复位完成");
        }
    #else
        ESP_LOGD(TAG, "跳过MPU6050复位以加快启动");
        ret = ESP_OK;
    #endif

    // 2. 唤醒设备（退出睡眠模式）
    uint8_t wake_data[] = {MPU6050_PWR_MGMT_1, 0x00};  // 清除睡眠位
    ret = i2c_master_write_to_device(i2c_port, MPU6050_ADDR, wake_data, 2,
                                     pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "唤醒MPU6050失败");
        return ret;
    }
    // 减少唤醒等待时间
    vTaskDelay(pdMS_TO_TICKS(5));  // 减少到5ms

    // 3. 配置采样率分频器 (1kHz / (1+7) = 125Hz)
    uint8_t sample_data[] = {MPU6050_SMPLRT_DIV, MPU6050_SAMPLE_RATE_125HZ};
    i2c_master_write_to_device(i2c_port, MPU6050_ADDR, sample_data, 2,
                               pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));

    // 4. 配置数字低通滤波器 (DLPF=6, 5Hz带宽)
    uint8_t config_data[] = {MPU6050_CONFIG, MPU6050_DLPF_5HZ};
    i2c_master_write_to_device(i2c_port, MPU6050_ADDR, config_data, 2,
                               pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));

    // 5. 配置陀螺仪量程 (±250°/s)
    uint8_t gyro_data[] = {MPU6050_GYRO_CONFIG, 0x00};  // ±250°/s
    i2c_master_write_to_device(i2c_port, MPU6050_ADDR, gyro_data, 2,
                               pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));

    // 6. 配置加速度计量程 (±2g)
    uint8_t accel_data[] = {MPU6050_ACCEL_CONFIG, 0x00};  // ±2g
    i2c_master_write_to_device(i2c_port, MPU6050_ADDR, accel_data, 2,
                               pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));

    ESP_LOGD(TAG, "MPU6050初始化完成 - 量程: 加速度±2g, 陀螺仪±250°/s");
    return ESP_OK;
}

/**
 * @brief 读取MPU6050传感器数据
 *
 * 一次性连续读取所有传感器的原始数据：
 * - 加速度计：X、Y、Z三轴
 * - 温度传感器：内部温度
 * - 陀螺仪：X、Y、Z三轴
 * 自动转换为标准物理单位
 *
 * @param data 指向存储读取结果的结构体
 * @return ESP_OK 读取成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 * @return ESP_FAIL I2C通信失败
 */
esp_err_t mpu6050_read_data(mpu6050_data_t *data) {
    if (!data) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buffer[14];  // 存储14字节原始数据
    uint8_t reg_addr = MPU6050_ACCEL_XOUT_H;  // 起始寄存器地址

    // 使用I2C写读操作，一次性读取所有传感器数据
    esp_err_t ret = i2c_master_write_read_device(i2c_port, MPU6050_ADDR,
                                                  &reg_addr, 1,
                                                  buffer, 14,
                                                  pdMS_TO_TICKS(MPU6050_I2C_TIMEOUT_MS));
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "MPU6050数据读取失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 解析16位原始数据（高位在前）
    int16_t accel_x = (buffer[0] << 8) | buffer[1];   // X轴加速度
    int16_t accel_y = (buffer[2] << 8) | buffer[3];   // Y轴加速度
    int16_t accel_z = (buffer[4] << 8) | buffer[5];   // Z轴加速度
    int16_t temp = (buffer[6] << 8) | buffer[7];      // 温度
    int16_t gyro_x = (buffer[8] << 8) | buffer[9];    // X轴角速度
    int16_t gyro_y = (buffer[10] << 8) | buffer[11];  // Y轴角速度
    int16_t gyro_z = (buffer[12] << 8) | buffer[13];  // Z轴角速度

    // 转换为标准物理单位
    data->accel_x = accel_x / MPU6050_ACCEL_SCALE_2G;  // 转换为g
    data->accel_y = accel_y / MPU6050_ACCEL_SCALE_2G;  // 转换为g
    data->accel_z = accel_z / MPU6050_ACCEL_SCALE_2G;  // 转换为g

    data->gyro_x = gyro_x / MPU6050_GYRO_SCALE_250;    // 转换为°/s
    data->gyro_y = gyro_y / MPU6050_GYRO_SCALE_250;    // 转换为°/s
    data->gyro_z = gyro_z / MPU6050_GYRO_SCALE_250;    // 转换为°/s

    // 温度转换：°C = (原始值 / 340) + 36.53
    data->temperature = (temp / MPU6050_TEMP_SCALE) + MPU6050_TEMP_OFFSET;

    return ESP_OK;
}

esp_err_t mpu6050_calibrate(mpu6050_calibration_t *calibration) {
    ESP_LOGI(TAG, "开始MPU6050校准，请保持设备静止...");

    const int calibration_samples = 100;
    float gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
    float accel_x_sum = 0, accel_y_sum = 0, accel_z_sum = 0;

    for (int i = 0; i < calibration_samples; i++) {
        mpu6050_data_t data;
        if (mpu6050_read_data(&data) == ESP_OK) {
            gyro_x_sum += data.gyro_x;
            gyro_y_sum += data.gyro_y;
            gyro_z_sum += data.gyro_z;
            accel_x_sum += data.accel_x;
            accel_y_sum += data.accel_y;
            accel_z_sum += data.accel_z;
        }
        vTaskDelay(pdMS_TO_TICKS(10));

        if (i % 20 == 0) {
            ESP_LOGI(TAG, "校准进度: %d%%", (i * 100) / calibration_samples);
        }
    }

    calibration->gyro_x_offset = gyro_x_sum / calibration_samples;
    calibration->gyro_y_offset = gyro_y_sum / calibration_samples;
    calibration->gyro_z_offset = gyro_z_sum / calibration_samples;
    calibration->accel_x_offset = accel_x_sum / calibration_samples;
    calibration->accel_y_offset = accel_y_sum / calibration_samples;
    calibration->accel_z_offset = (accel_z_sum / calibration_samples) - 1.0f; // Z轴应为1g

    ESP_LOGI(TAG, "校准完成:");
    ESP_LOGI(TAG, "陀螺仪偏移: X=%.2f, Y=%.2f, Z=%.2f",
             calibration->gyro_x_offset, calibration->gyro_y_offset, calibration->gyro_z_offset);
    ESP_LOGI(TAG, "加速度计偏移: X=%.2f, Y=%.2f, Z=%.2f",
             calibration->accel_x_offset, calibration->accel_y_offset, calibration->accel_z_offset);

    return ESP_OK;
}

void mpu6050_apply_calibration(mpu6050_data_t *data, const mpu6050_calibration_t *calibration) {
    data->gyro_x -= calibration->gyro_x_offset;
    data->gyro_y -= calibration->gyro_y_offset;
    data->gyro_z -= calibration->gyro_z_offset;
    data->accel_x -= calibration->accel_x_offset;
    data->accel_y -= calibration->accel_y_offset;
    data->accel_z -= calibration->accel_z_offset;
}

esp_err_t mpu6050_deinit(void) {
    ESP_LOGI(TAG, "MPU6050 deinitialized");
    return i2c_driver_delete(i2c_port);
}
