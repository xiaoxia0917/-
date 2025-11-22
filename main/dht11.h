/**
 * @file dht11.h
 * @brief DHT11 温湿度传感器驱动程序
 *
 * 本驱动程序实现了DHT11传感器的完整功能，包括：
 * - 单总线通信协议
 * - 数据校验机制
 * - 自动重试机制
 * - 错误处理和恢复
 *
 * 硬件要求：
 * - DHT11传感器模块
 * - GPIO连接（建议使用内部上拉��阻）
 * - 3.3V供电
 *
 * @author ESP32-S3 Team
 * @version 1.0.0
 */

#ifndef DHT11_H
#define DHT11_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"

// 错误码定义
#define DHT11_OK               ESP_OK               // 操作成功
#define DHT11_TIMEOUT_ERROR    ESP_ERR_TIMEOUT      // 超时错误
#define DHT11_CHECKSUM_ERROR   ESP_ERR_INVALID_CRC  // 校验和错误
#define DHT11_CONNECTION_ERROR ESP_ERR_INVALID_RESPONSE  // 连接错误

// 常量定义
#define DHT11_RESPONSE_TIMEOUT_US   200   // 响应超时时间（微秒）
#define DHT11_BIT_TIMEOUT_US        200   // 位数据超时时间（微秒）
#define DHT11_STABILIZE_TIME_MS     1000  // 传感器稳定时间（毫秒）
#define DHT11_START_SIGNAL_US       20000 // 启动信号时长（微秒）
#define DHT11_START_RESPONSE_US     30    // 启动响应延时（微秒）
#define DHT11_MAX_RETRIES_DEFAULT   3     // 默认最大重试次数
#define DHT11_RETRY_INTERVAL_MS     2000  // 重试间隔（毫秒）

/**
 * @brief DHT11传感器数据结构
 *
 * 存储从DHT11传感器读取的原始数据：
 * - humidity_int: 湿度整数部分（%）
 * - humidity_dec: 湿度小数部分（%，DHT11通常为0）
 * - temperature_int: 温度整数部分（°C）
 * - temperature_dec: 温度小数部分（°C，DHT11通常为0）
 */
typedef struct {
    uint8_t humidity_int;      /**< 湿度整数部分 (0-50%) */
    uint8_t humidity_dec;      /**< 湿度小数部分 (0%) */
    uint8_t temperature_int;   /**< 温度整数部分 (-40-80°C) */
    uint8_t temperature_dec;   /**< 温度小数部分 (0°C) */
} dht11_data_t;

/**
 * @brief 初始化DHT11传感器
 *
 * 配置GPIO引脚，启用内部上拉电阻，并等待传感器稳定
 *
 * @param pin GPIO引脚号
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效的GPIO引脚
 * @return ESP_FAIL GPIO配置失败
 */
esp_err_t dht11_init(gpio_num_t pin);

/**
 * @brief 读取DHT11传感器数据（单次）
 *
 * 执行完整的数据读取过程，包括：
 * - 发送启动信号
 * - 等待传感器响应
 * - 读取40位数据
 * - 校验数据有效性
 *
 * @param data 指向存储读取结果的结构体
 * @return ESP_OK 读取成功
 * @return DHT11_TIMEOUT_ERROR 响应超时
 * @return DHT11_CHECKSUM_ERROR 数据校验失败
 * @return DHT11_CONNECTION_ERROR 传感器无响应
 * @return ESP_ERR_INVALID_ARG 无效参数
 */
esp_err_t dht11_read_data(dht11_data_t *data);

/**
 * @brief 读取DHT11数据（带重试机制）
 *
 * 在读取失败时自动重试，提高数据读取可靠性
 *
 * @param data 指向存储读取结果的结构体
 * @param max_retries 最大重试次数（1-10）
 * @return ESP_OK 读取成功
 * @return other 最后一次读取的错误码
 */
esp_err_t dht11_read_data_with_retry(dht11_data_t *data, uint8_t max_retries);

/**
 * @brief 反初始化DHT11传感器
 *
 * 将GPIO引脚设置为输入模式，释放引脚资源
 */
void dht11_deinit(void);

#endif // DHT11_H