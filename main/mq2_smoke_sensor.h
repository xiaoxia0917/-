/**
 * @file mq2_smoke_sensor.h
 * @brief MQ-2 烟雾传感器驱动程序
 *
 * 本驱动程序实现了MQ-2烟雾传感器的完整功能，包括：
 * - ADC数据读取
 * - 烟雾浓度计算
 * - 报警阈值判断
 * - 传感器校准
 * - 防抖机制
 *
 * 硬件要求：
 * - MQ-2烟雾传感器模块
 * - ADC引脚连接
 * - 5V供电（MQ-2工作电压）
 * - 3.3V逻辑电平（A0输出兼容ESP32）
 *
 * @author ESP32-S3 Team
 * @version 1.0.0
 */

#ifndef MQ2_SMOKE_SENSOR_H
#define MQ2_SMOKE_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

// MQ-2传感器常量定义
#define MQ2_ADC_UNIT                ADC_UNIT_1
#define MQ2_ADC_ATTEN               ADC_ATTEN_DB_12

// 报警阈值配置
#define MQ2_SMOKE_THRESHOLD_NORMAL     300   // 正常报警阈值
#define MQ2_SMOKE_THRESHOLD_HIGH       500   // 高级报警阈值
#define MQ2_SMOKE_THRESHOLD_CRITICAL   800   // 严重报警阈值

// 传感器校准参数
#define MQ2_RL_VALUE                  10.0f  // 负载电阻 (kΩ)
#define MQ2_RO_CLEAN_AIR_FACTOR       9.83f  // 清洁空气中的Ro/Rs比例
#define MQ2_CALIBRATION_SAMPLES       100    // 校准采样次数
#define MQ2_CALIBRATION_INTERVAL_MS   50     // 校准采样间隔

// 防抖配置
#define MQ2_DEBOUNCE_TIME_MS          3000   // 报警防抖时间（3秒）
#define MQ2_SAMPLE_INTERVAL_MS        500    // 采样间隔（500ms）

/**
 * @brief 烟雾浓度等级
 */
typedef enum {
    SMOKE_LEVEL_SAFE = 0,      // 安全
    SMOKE_LEVEL_LOW,           // 低浓度
    SMOKE_LEVEL_MEDIUM,        // 中等浓度
    SMOKE_LEVEL_HIGH,          // 高浓度
    SMOKE_LEVEL_CRITICAL       // 危险浓度
} smoke_level_t;

/**
 * @brief MQ-2传感器数据结构
 */
typedef struct {
    uint32_t raw_adc;          // 原始ADC值
    float voltage;             // 电压值 (V)
    float resistance;          // 传感器电阻值 (kΩ)
    float smoke_ratio;         // 烟雾浓度比例 (Rs/Ro)
    smoke_level_t level;       // 烟雾等级
    bool alarm_active;         // 是否触发报警
    int64_t last_alarm_time;   // 上次报警时间（用于防抖）
} mq2_data_t;

/**
 * @brief MQ-2传感器配置结构
 */
typedef struct {
    adc_channel_t adc_channel;   // ADC通道
    float smoke_threshold;       // 自定义报警阈值
    bool enable_debounce;        // 是否启用防抖
    int debounce_time_ms;        // 防抖时间
} mq2_config_t;

/**
 * @brief 初始化MQ-2烟雾传感器
 *
 * 配置ADC，初始化校准参数，并等待传感器稳定
 *
 * @param config 传感器配置参数
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效的配置参数
 * @return ESP_FAIL ADC初始化失败
 */
esp_err_t mq2_init(const mq2_config_t *config);

/**
 * @brief 校准MQ-2传感器
 *
 * 在清洁空气中校准传感器，计算Ro值
 * 注意：校准过程中需要确保传感器处于清洁空气环境
 *
 * @return ESP_OK 校准成功
 * @return ESP_FAIL 校准失败
 */
esp_err_t mq2_calibrate(void);

/**
 * @brief 读取MQ-2传感器数据
 *
 * 读取ADC值，计算烟雾浓度和等级
 *
 * @param data 指向存储读取结果的结构体
 * @return ESP_OK 读取成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 * @return ESP_FAIL 读取失败
 */
esp_err_t mq2_read_data(mq2_data_t *data);

/**
 * @brief 检查烟雾报警状态
 *
 * 判断当前烟雾浓度是否触发报警，支持防抖机制
 *
 * @param current_time 当前时间戳（毫秒）
 * @return true 触发报警
 * @return false 未触发报警
 */
bool mq2_is_alarm_triggered(int64_t current_time);

/**
 * @brief 获取烟雾浓度描述文本
 *
 * @param level 烟雾等级
 * @return 对应的描述字符串
 */
const char* mq2_get_level_description(smoke_level_t level);

/**
 * @brief 设置烟雾报警阈值
 *
 * @param threshold 报警阈值
 */
void mq2_set_alarm_threshold(float threshold);

/**
 * @brief 获取当前报警阈值
 *
 * @return 当前报警阈值
 */
float mq2_get_alarm_threshold(void);

/**
 * @brief 反初始化MQ-2传感器
 *
 * 关闭ADC，释放资源
 */
void mq2_deinit(void);

#endif // MQ2_SMOKE_SENSOR_H