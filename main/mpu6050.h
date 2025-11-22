/**
 * @file mpu6050.h
 * @brief MPU6050 六轴姿态传感器驱动程序
 *
 * 本驱动程序实现了MPU6050传感器的完整功能，包括：
 * - I2C通信协议
 * - 三轴加速度计和三轴陀螺仪数据读取
 * - 传感器校准功能
 * - 温度测量
 * - 姿态角度计算支持
 *
 * 硬件要求：
 * - MPU6050传感器模块
 * - I2C连接（SDA/SCL引脚）
 * - 3.3V供电
 *
 * @author ESP32-S3 Team
 * @version 1.0.0
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c.h"

// MPU6050 I2C地址
#define MPU6050_ADDR                 0x68  // MPU6050默认I2C地址

// 寄存器地址定义
#define MPU6050_WHO_AM_I            0x75  // 设备ID寄存器
#define MPU6050_PWR_MGMT_1          0x6B  // 电源管理寄存器1
#define MPU6050_SMPLRT_DIV          0x19  // 采样率分频器
#define MPU6050_CONFIG              0x1A  // 配置寄存器
#define MPU6050_GYRO_CONFIG         0x1B  // 陀螺仪配置寄存器
#define MPU6050_ACCEL_CONFIG        0x1C  // 加速度计配置寄存器
#define MPU6050_ACCEL_XOUT_H        0x3B  // 加速度计X轴高字节
#define MPU6050_GYRO_XOUT_H         0x43  // 陀螺仪X轴高字节

// 传感器量程和精度配置
#define MPU6050_ACCEL_SCALE_2G      16384.0f  // ±2g量程的灵敏度
#define MPU6050_GYRO_SCALE_250      131.0f    // ±250°/s量程的灵敏度
#define MPU6050_TEMP_SCALE          340.0f    // 温度传感器灵敏度
#define MPU6050_TEMP_OFFSET         36.53f    // 温度传感器偏移量

// 配置参数
#define MPU6050_I2C_CLK_SPEED       100000    // I2C时钟频率：100kHz
#define MPU6050_SAMPLE_RATE_125HZ   0x07      // 采样率分频器：125Hz
#define MPU6050_DLPF_5HZ            0x06      // 数字低通滤波器：5Hz带宽
#define MPU6050_CALIBRATION_SAMPLES 100       // 校准采样次数
#define MPU6050_I2C_TIMEOUT_MS      1000      // I2C通信超时时间

// 设备ID验证
#define MPU6050_EXPECTED_ID         0x68      // 期望的设备ID值

/**
 * @brief MPU6050传感器数据结构
 *
 * 存储MPU6050传感器读取的物理量数据：
 * - 加速度：三轴加速度（单位：g）
 * - 陀螺仪：三轴角速度（单位：°/s）
 * - 温度：传感器温度（单位：°C）
 */
typedef struct {
    float accel_x;          /**< X轴加速度 (g) */
    float accel_y;          /**< Y轴加速度 (g) */
    float accel_z;          /**< Z轴加速度 (g) */
    float gyro_x;           /**< X轴角速度 (°/s) */
    float gyro_y;           /**< Y轴角速度 (°/s) */
    float gyro_z;           /**< Z轴角速度 (°/s) */
    float temperature;      /**< 传感器温度 (°C) */
} mpu6050_data_t;

/**
 * @brief MPU6050传感器校准数据结构
 *
 * 存储传感器的零点偏移校准值，用于补偿传感器的固有偏差：
 * - 陀螺仪偏移：静止时的角速度偏差
 * - 加速度计偏移：静止时的加速度偏差
 */
typedef struct {
    float gyro_x_offset;    /**< X轴陀螺仪偏移 (°/s) */
    float gyro_y_offset;    /**< Y轴陀螺仪偏移 (°/s) */
    float gyro_z_offset;    /**< Z轴陀螺仪偏移 (°/s) */
    float accel_x_offset;   /**< X轴加速度计偏移 (g) */
    float accel_y_offset;   /**< Y轴加速度计偏移 (g) */
    float accel_z_offset;   /**< Z轴加速度计偏移 (g) */
} mpu6050_calibration_t;

/**
 * @brief 校准MPU6050传感器
 *
 * 通过多次采样计算传感器的零点偏移：
 * - 采样100次数据
 * - 计算平均值作为偏移量
 * - Z轴加速度计期望为1g（重力加速度）
 *
 * @param calibration 指向存储校准结果的结构体
 * @return ESP_OK 校准成功
 * @return ESP_FAIL 校准失败
 */
esp_err_t mpu6050_calibrate(mpu6050_calibration_t *calibration);

/**
 * @brief 应用传感器校准数据
 *
 * 从原始传感器数据中减去校准偏移量：
 * - 补偿陀螺仪零点漂移
 * - 补偿加速度计零点漂移
 *
 * @param data 指向原始传感器数据
 * @param calibration 指向校准数据
 */
void mpu6050_apply_calibration(mpu6050_data_t *data, const mpu6050_calibration_t *calibration);

/**
 * @brief 初始化MPU6050传感器
 *
 * 完成MPU6050的完整初始化流程：
 * - 配置I2C接口
 * - 检测设备存在性
 * - 复位并唤醒传感器
 * - 配置采样率和滤波器
 * - 设置量程范围
 *
 * @param i2c_num I2C端口号
 * @param sda_pin SDA引脚
 * @param scl_pin SCL引脚
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 * @return ESP_FAIL I2C通信失败
 */
esp_err_t mpu6050_init(i2c_port_t i2c_num, gpio_num_t sda_pin, gpio_num_t scl_pin);

/**
 * @brief 读取MPU6050传感器数据
 *
 * 一次性读取所有传感器数据：
 * - 三轴加速度计
 * - 三轴陀螺仪
 * - 温度传感器
 * 自动转换为物理单位
 *
 * @param data 指向存储读取结果的结构体
 * @return ESP_OK 读取成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 * @return ESP_FAIL I2C通信失败
 */
esp_err_t mpu6050_read_data(mpu6050_data_t *data);

/**
 * @brief 反初始化MPU6050传感器
 *
 * 清理I2C驱动资源，释放引脚
 *
 * @return ESP_OK 反初始化成功
 * @return ESP_FAIL 操作失败
 */
esp_err_t mpu6050_deinit(void);

#endif // MPU6050_H