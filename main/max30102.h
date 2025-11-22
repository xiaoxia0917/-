#ifndef MAX30102_H
#define MAX30102_H

#include "esp_err.h"
#include "driver/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

// MAX30102 I2C地址
#define MAX30102_I2C_ADDR       0x57

// MAX30102寄存器地址
#define MAX30102_INT_STATUS_1   0x00
#define MAX30102_INT_STATUS_2   0x01
#define MAX30102_INT_ENABLE_1   0x02
#define MAX30102_INT_ENABLE_2   0x03
#define MAX30102_FIFO_WR_PTR    0x04
#define MAX30102_FIFO_OVF_CTR   0x05
#define MAX30102_FIFO_RD_PTR    0x06
#define MAX30102_FIFO_DATA      0x07
#define MAX30102_FIFO_CONFIG    0x08
#define MAX30102_MODE_CONFIG    0x09
#define MAX30102_SPO2_CONFIG    0x0A
#define MAX30102_LED1_PA        0x0C  // Red LED
#define MAX30102_LED2_PA        0x0D  // IR LED
#define MAX30102_PILOT_PA       0x10
#define MAX30102_MULTI_LED_1    0x11
#define MAX30102_MULTI_LED_2    0x12
#define MAX30102_TEMP_INT       0x1F
#define MAX30102_TEMP_FRAC      0x20
#define MAX30102_TEMP_CONFIG    0x21
#define MAX30102_REV_ID         0xFE
#define MAX30102_PART_ID        0xFF

// 模式配置
#define MAX30102_MODE_HR        0x02  // 心率模式
#define MAX30102_MODE_SPO2      0x03  // 血氧模式
#define MAX30102_MODE_MULTI     0x07  // 多LED模式

// 采样率配置
#define MAX30102_SAMPLE_RATE_50   0x00
#define MAX30102_SAMPLE_RATE_100  0x01
#define MAX30102_SAMPLE_RATE_200  0x02
#define MAX30102_SAMPLE_RATE_400  0x03
#define MAX30102_SAMPLE_RATE_800  0x04
#define MAX30102_SAMPLE_RATE_1000 0x05
#define MAX30102_SAMPLE_RATE_1600 0x06
#define MAX30102_SAMPLE_RATE_3200 0x07

// 脉冲宽度配置
#define MAX30102_PULSE_WIDTH_69   0x00  // 69us, ADC分辨率15位
#define MAX30102_PULSE_WIDTH_118  0x01  // 118us, ADC分辨率16位
#define MAX30102_PULSE_WIDTH_215  0x02  // 215us, ADC分辨率17位
#define MAX30102_PULSE_WIDTH_411  0x03  // 411us, ADC分辨率18位

// ADC量程配置
#define MAX30102_ADC_RANGE_2048   0x00
#define MAX30102_ADC_RANGE_4096   0x01
#define MAX30102_ADC_RANGE_8192   0x02
#define MAX30102_ADC_RANGE_16384  0x03

/**
 * @brief MAX30102传感器数据结构
 */
typedef struct {
    uint32_t red;           // 红光LED值
    uint32_t ir;            // 红外LED值
    float temperature;      // 温度 (°C)
    int32_t heart_rate;     // 心率 (BPM)
    float spo2;             // 血氧饱和度 (%)
    bool valid;             // 数据是否有效
} max30102_data_t;

/**
 * @brief 初始化MAX30102传感器
 *
 * @param i2c_port I2C端口号
 * @param sda_pin SDA引脚
 * @param scl_pin SCL引脚
 * @param int_pin 中断引脚（可选，设置为-1表示不使用中断）
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_init(i2c_port_t i2c_port, int sda_pin, int scl_pin, int int_pin);

/**
 * @brief 反初始化MAX30102传感器
 *
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_deinit(void);

/**
 * @brief 读取MAX30102原始数据（红光和红外）
 *
 * @param red 红光LED值指针
 * @param ir 红外LED值指针
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_read_fifo(uint32_t *red, uint32_t *ir);

/**
 * @brief 读取MAX30102温度
 *
 * @param temperature 温度指针
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_read_temperature(float *temperature);

/**
 * @brief 读取并计算心率和血氧
 *
 * @param data MAX30102数据结构指针
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_read_data(max30102_data_t *data);

/**
 * @brief 软复位MAX30102
 *
 * @return esp_err_t ESP_OK成功，其他值失败
 */
esp_err_t max30102_reset(void);

#ifdef __cplusplus
}
#endif

#endif // MAX30102_H
