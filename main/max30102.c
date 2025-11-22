#include "max30102.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "MAX30102";

static i2c_port_t g_i2c_port = I2C_NUM_0;
static int g_int_pin = -1;
static bool g_initialized = false;

// 心率和血氧计算相关
#define BUFFER_SIZE 100
static uint32_t ir_buffer[BUFFER_SIZE];
static uint32_t red_buffer[BUFFER_SIZE];
static int32_t buffer_index = 0;

/**
 * @brief 写入MAX30102寄存器
 */
static esp_err_t max30102_write_reg(uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_write_to_device(g_i2c_port, MAX30102_I2C_ADDR,
                                      write_buf, sizeof(write_buf),
                                      pdMS_TO_TICKS(1000));
}

/**
 * @brief 读取MAX30102寄存器
 */
static esp_err_t max30102_read_reg(uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(g_i2c_port, MAX30102_I2C_ADDR,
                                        &reg_addr, 1,
                                        data, len,
                                        pdMS_TO_TICKS(1000));
}

/**
 * @brief 检测MAX30102设备
 */
static esp_err_t max30102_check_device(void)
{
    uint8_t part_id = 0;
    esp_err_t ret = max30102_read_reg(MAX30102_PART_ID, &part_id, 1);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "无法读取设备ID");
        return ret;
    }

    ESP_LOGI(TAG, "设备ID: 0x%02X (期望: 0x15)", part_id);

    if (part_id != 0x15) {
        ESP_LOGE(TAG, "设备ID不匹配");
        return ESP_ERR_NOT_FOUND;
    }

    return ESP_OK;
}

esp_err_t max30102_reset(void)
{
    // 发送软复位命令
    esp_err_t ret = max30102_write_reg(MAX30102_MODE_CONFIG, 0x40);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "软复位失败");
        return ret;
    }

    // 等待复位完成
    vTaskDelay(pdMS_TO_TICKS(100));

    // 验证复位成功（MODE_CONFIG应该为0x00）
    uint8_t mode = 0;
    ret = max30102_read_reg(MAX30102_MODE_CONFIG, &mode, 1);
    if (ret != ESP_OK || (mode & 0x40)) {
        ESP_LOGE(TAG, "复位验证失败");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "软复位成功");
    return ESP_OK;
}

esp_err_t max30102_init(i2c_port_t i2c_port, int sda_pin, int scl_pin, int int_pin)
{
    if (g_initialized) {
        ESP_LOGW(TAG, "MAX30102已初始化");
        return ESP_OK;
    }

    g_i2c_port = i2c_port;
    g_int_pin = int_pin;

    // 配置I2C（如果MPU6050已经初始化I2C，这里会复用）
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sda_pin,
        .scl_io_num = scl_pin,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,  // 400kHz
    };

    esp_err_t ret = i2c_param_config(i2c_port, &conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C参数配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 尝试安装I2C驱动（如果已安装会失败，但不影响使用）
    ret = i2c_driver_install(i2c_port, conf.mode, 0, 0, 0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "I2C驱动安装失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 检测设备
    ret = max30102_check_device();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MAX30102设备检测失败");
        return ret;
    }

    // 软复位
    ret = max30102_reset();
    if (ret != ESP_OK) {
        return ret;
    }

    // 配置中断引脚（如果提供）
    if (g_int_pin >= 0) {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << g_int_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_NEGEDGE,  // 下降沿触发
        };
        ret = gpio_config(&io_conf);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "中断引脚配置失败");
            return ret;
        }
        ESP_LOGI(TAG, "中断引脚GPIO%d配置成功", g_int_pin);
    }

    // 启用中断（FIFO数据就绪和新FIFO数据）
    ret = max30102_write_reg(MAX30102_INT_ENABLE_1, 0x40);  // 使能A_FULL中断
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "中断使能失败");
        return ret;
    }

    // 配置FIFO
    // FIFO_A_FULL = 0 (不使用FIFO满中断)
    // FIFO采样平均: 4个样本平均
    // FIFO回滚: 禁用
    ret = max30102_write_reg(MAX30102_FIFO_CONFIG, 0x4F);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FIFO配置失败");
        return ret;
    }

    // 配置模式为SpO2模式（同时使用红光和红外LED）
    ret = max30102_write_reg(MAX30102_MODE_CONFIG, MAX30102_MODE_SPO2);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "模式配置失败");
        return ret;
    }

    // 配置SpO2
    // ADC量程: 4096 (0x01 << 5)
    // 采样率: 100Hz (0x01 << 2)
    // 脉冲宽度: 411us/18位分辨率 (0x03)
    ret = max30102_write_reg(MAX30102_SPO2_CONFIG, 0x27);  // 0b00100111
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SpO2配置失败");
        return ret;
    }

    // 配置LED电流
    // Red LED电流: 6.4mA (0x1F = 31 * 0.2mA ≈ 6.2mA)
    ret = max30102_write_reg(MAX30102_LED1_PA, 0x24);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Red LED配置失败");
        return ret;
    }

    // IR LED电流: 6.4mA
    ret = max30102_write_reg(MAX30102_LED2_PA, 0x24);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "IR LED配置失败");
        return ret;
    }

    // 清空FIFO
    max30102_write_reg(MAX30102_FIFO_WR_PTR, 0x00);
    max30102_write_reg(MAX30102_FIFO_OVF_CTR, 0x00);
    max30102_write_reg(MAX30102_FIFO_RD_PTR, 0x00);

    g_initialized = true;
    ESP_LOGI(TAG, "MAX30102初始化成功");

    return ESP_OK;
}

esp_err_t max30102_deinit(void)
{
    if (!g_initialized) {
        return ESP_OK;
    }

    // 关闭传感器（进入待机模式）
    max30102_write_reg(MAX30102_MODE_CONFIG, 0x00);

    g_initialized = false;
    ESP_LOGI(TAG, "MAX30102已停止");

    return ESP_OK;
}

esp_err_t max30102_read_fifo(uint32_t *red, uint32_t *ir)
{
    if (!g_initialized || !red || !ir) {
        return ESP_ERR_INVALID_STATE;
    }

    // 读取FIFO数据寄存器（6字节：3字节红光 + 3字节红外）
    uint8_t buffer[6];
    esp_err_t ret = max30102_read_reg(MAX30102_FIFO_DATA, buffer, 6);

    if (ret != ESP_OK) {
        return ret;
    }

    // 组合为18位数据（只取低18位）
    *red = ((uint32_t)buffer[0] << 16) | ((uint32_t)buffer[1] << 8) | buffer[2];
    *red &= 0x3FFFF;  // 18位掩码

    *ir = ((uint32_t)buffer[3] << 16) | ((uint32_t)buffer[4] << 8) | buffer[5];
    *ir &= 0x3FFFF;   // 18位掩码

    return ESP_OK;
}

esp_err_t max30102_read_temperature(float *temperature)
{
    if (!g_initialized || !temperature) {
        return ESP_ERR_INVALID_STATE;
    }

    // 启动温度转换
    esp_err_t ret = max30102_write_reg(MAX30102_TEMP_CONFIG, 0x01);
    if (ret != ESP_OK) {
        return ret;
    }

    // 等待转换完成（通常需要29ms）
    vTaskDelay(pdMS_TO_TICKS(50));

    // 读取温度值
    uint8_t temp_int, temp_frac;
    ret = max30102_read_reg(MAX30102_TEMP_INT, &temp_int, 1);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = max30102_read_reg(MAX30102_TEMP_FRAC, &temp_frac, 1);
    if (ret != ESP_OK) {
        return ret;
    }

    // 计算温度（整数部分 + 小数部分*0.0625）
    *temperature = (int8_t)temp_int + (temp_frac * 0.0625f);

    return ESP_OK;
}

/**
 * @brief 简单的心率检测算法（基于峰值检测）
 */
static esp_err_t calculate_heart_rate_spo2(int32_t *heart_rate, float *spo2, bool *valid)
{
    *valid = false;
    *heart_rate = 0;
    *spo2 = 0.0f;

    if (buffer_index < BUFFER_SIZE) {
        return ESP_OK;  // 数据不足
    }

    // 简单的峰值检测算法
    int32_t peak_count = 0;
    uint32_t ir_mean = 0;
    uint32_t red_mean = 0;

    // 计算平均值
    for (int i = 0; i < BUFFER_SIZE; i++) {
        ir_mean += ir_buffer[i];
        red_mean += red_buffer[i];
    }
    ir_mean /= BUFFER_SIZE;
    red_mean /= BUFFER_SIZE;

    // 检查信号强度（必须有手指）
    // 只在状态变化时输出日志，避免刷屏
    static bool last_has_finger = false;

    if (ir_mean < 10000) {  // 降低阈值从50000到10000
        if (last_has_finger) {
            ESP_LOGW(TAG, "手指移开 (IR均值: %lu)", (unsigned long)ir_mean);
            last_has_finger = false;
        }
        return ESP_OK;
    }

    // 有信号，只在首次检测时输出
    if (!last_has_finger) {
        ESP_LOGI(TAG, "检测到手指，开始测量 - IR: %lu, RED: %lu",
                 (unsigned long)ir_mean, (unsigned long)red_mean);
        last_has_finger = true;
    }

    // 检测峰值（上升后下降）
    for (int i = 5; i < BUFFER_SIZE - 5; i++) {
        if (ir_buffer[i] > ir_mean + 1000 &&
            ir_buffer[i] > ir_buffer[i - 1] &&
            ir_buffer[i] > ir_buffer[i + 1]) {
            peak_count++;
        }
    }

    // 计算心率（采样率100Hz，缓冲区100样本 = 1秒数据）
    if (peak_count > 0 && peak_count < 200) {
        *heart_rate = peak_count * 60;  // BPM

        // 简单的SpO2估算（基于红光/红外比率）
        float ratio = (float)red_mean / (float)ir_mean;
        *spo2 = 110.0f - 25.0f * ratio;  // 简化的线性近似公式

        // 限制SpO2范围
        if (*spo2 > 100.0f) *spo2 = 100.0f;
        if (*spo2 < 70.0f) *spo2 = 70.0f;

        // 合理性检查
        if (*heart_rate >= 40 && *heart_rate <= 200 && *spo2 >= 70.0f) {
            *valid = true;
            // 只在数据有效时输出测量结果
            ESP_LOGI(TAG, "测量成功 - 心率: %ldBPM, 血氧: %.1f%%, 峰值数: %ld",
                     (long)*heart_rate, *spo2, (long)peak_count);
        }
    }

    return ESP_OK;
}

esp_err_t max30102_read_data(max30102_data_t *data)
{
    if (!g_initialized || !data) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(data, 0, sizeof(max30102_data_t));

    // 读取FIFO数据
    esp_err_t ret = max30102_read_fifo(&data->red, &data->ir);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "读取FIFO失败");
        return ret;
    }

    // 每50次输出一次原始数据用于调试（避免刷屏）
    static int debug_count = 0;
    if (++debug_count >= 50) {
        debug_count = 0;
        ESP_LOGD(TAG, "原始数据 - RED: %lu, IR: %lu", (unsigned long)data->red, (unsigned long)data->ir);
    }

    // 存储到缓冲区用于心率计算
    if (buffer_index < BUFFER_SIZE) {
        ir_buffer[buffer_index] = data->ir;
        red_buffer[buffer_index] = data->red;
        buffer_index++;
    } else {
        // 缓冲区满，移动数据
        memmove(ir_buffer, ir_buffer + 1, sizeof(uint32_t) * (BUFFER_SIZE - 1));
        memmove(red_buffer, red_buffer + 1, sizeof(uint32_t) * (BUFFER_SIZE - 1));
        ir_buffer[BUFFER_SIZE - 1] = data->ir;
        red_buffer[BUFFER_SIZE - 1] = data->red;
    }

    // 计算心率和血氧
    calculate_heart_rate_spo2(&data->heart_rate, &data->spo2, &data->valid);

    // 读取温度（可选，不影响心率血氧）
    ret = max30102_read_temperature(&data->temperature);
    if (ret != ESP_OK) {
        data->temperature = 0.0f;
    }

    return ESP_OK;
}
