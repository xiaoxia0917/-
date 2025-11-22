/**
 * @file dht11.c
 * @brief DHT11 温湿度传感器驱动程序实现
 *
 * 本文件实现了DHT11传感器的完整驱动功能，包括：
 * - 单总线通信协议实现
 * - 精确的时序控制
 * - 数据校验和错误处理
 * - 自动重试机制
 *
 * 技术细节：
 * - 使用临界区确保时序精度
 * - 内部上拉电阻支持
 * - 完整的错误处理机制
 * - 符合DHT11通信规范
 */

#include "dht11.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_rom_sys.h"

// 标签用于日志输出
static const char *TAG = "DHT11";

// 全局变量：存储当前使用的GPIO引脚
static gpio_num_t dht_pin = GPIO_NUM_NC;

/**
 * @brief 初始化DHT11传感器
 *
 * 配置指定的GPIO引脚用于DHT11通信：
 * - 设置GPIO为输出模式
 * - 启用内部上拉电阻（简化硬件连接）
 * - 初始化总线为高电平
 * - 等待传感器稳定
 *
 * @param pin 要使用的GPIO引脚号
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效的GPIO引脚
 * @return ESP_FAIL GPIO配置失败
 */
esp_err_t dht11_init(gpio_num_t pin) {
    // 参数验证
    if (pin < GPIO_NUM_0 || pin >= GPIO_NUM_MAX) {
        ESP_LOGE(TAG, "无效的GPIO引脚: %d", pin);
        return ESP_ERR_INVALID_ARG;
    }

    dht_pin = pin;

    // 配置GPIO参数
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << dht_pin),
        .mode = GPIO_MODE_OUTPUT,           // 设置为输出模式
        .pull_up_en = GPIO_PULLUP_ENABLE,   // 启用内部上拉电阻
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,     // 禁用中断
    };

    // 应用GPIO配置
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 初始化总线为高电平（空闲状态）
    gpio_set_level(dht_pin, 1);

    // 等待传感器稳定（DHT11上电后需要稳定时间）
    vTaskDelay(pdMS_TO_TICKS(DHT11_STABILIZE_TIME_MS));

    ESP_LOGI(TAG, "DHT11初始化完成，使用GPIO %d", dht_pin);
    return ESP_OK;
}

/**
 * @brief 等待GPIO电平变化
 *
 * 这是一个内部辅助函数，用于精确等待GPIO引脚电平变化。
 * 使用微秒级精度进行超时检测。
 *
 * @param level 期望的电平（0或1）
 * @param timeout_us 超时时间（微秒）
 * @return ESP_OK 电平变化成功
 * @return DHT11_TIMEOUT_ERROR 等待超时
 */
static esp_err_t dht11_wait_for_level(int level, uint32_t timeout_us) {
    int64_t start = esp_timer_get_time();

    // 循环等待电平变化
    while (gpio_get_level(dht_pin) != level) {
        // 检查是否超时
        if (esp_timer_get_time() - start > timeout_us) {
            return DHT11_TIMEOUT_ERROR;
        }
    }

    return ESP_OK;
}

/**
 * @brief 读取单个数据位
 *
 * 根据DHT11通信协议，读取一位数据：
 * - 高电平持续26-28μs表示数据位0
 * - 高电平持续70μs表示数据位1
 * - 使用40μs作为判断阈值
 *
 * @param bit 指向存储读取结果的指针
 * @return ESP_OK 读取成功
 * @return DHT11_TIMEOUT_ERROR 等待超时
 */
static esp_err_t dht11_read_bit(uint8_t *bit) {
    esp_err_t ret;

    // 等待数据位开始（高电平）
    ret = dht11_wait_for_level(1, DHT11_BIT_TIMEOUT_US);
    if (ret != ESP_OK) return ret;

    // 记录高电平开始时间
    uint32_t start_time = esp_timer_get_time();

    // 等待数据位结束（低电平）
    ret = dht11_wait_for_level(0, DHT11_BIT_TIMEOUT_US);
    if (ret != ESP_OK) return ret;

    // 计算高电平持续时间
    uint32_t duration = esp_timer_get_time() - start_time;

    // DHT11协议：
    // - 高电平26-28μs: 数据位0
    // - 高电平70μs: 数据位1
    // - 使用40μs作为判断阈值
    *bit = (duration > 40) ? 1 : 0;

    return ESP_OK;
}

esp_err_t dht11_read_data(dht11_data_t *data) {
    if (dht_pin == GPIO_NUM_NC || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw_data[5] = {0};

    // 禁用中断，确保时序准确
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);

    // 发送启动信号：拉低至少18ms
    gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(dht_pin, 0);
    esp_rom_delay_us(20000);  // 精确延时20ms

    // 拉高20-40μs后释放总线
    gpio_set_level(dht_pin, 1);
    esp_rom_delay_us(30);  // 精确延时30μs

    // 切换到输入模式，等待DHT11响应
    gpio_set_direction(dht_pin, GPIO_MODE_INPUT);

    // 等待DHT11拉低（响应信号，80μs）
    esp_err_t ret = dht11_wait_for_level(0, DHT11_RESPONSE_TIMEOUT_US);
    if (ret != ESP_OK) {
        portEXIT_CRITICAL(&mux);
        ESP_LOGE(TAG, "No response from sensor (timeout waiting for LOW)");
        gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
        gpio_set_level(dht_pin, 1);
        return DHT11_CONNECTION_ERROR;
    }

    // 等待DHT11拉高（准备发送数据，80μs）
    ret = dht11_wait_for_level(1, DHT11_RESPONSE_TIMEOUT_US);
    if (ret != ESP_OK) {
        portEXIT_CRITICAL(&mux);
        ESP_LOGE(TAG, "Sensor response timeout (timeout waiting for HIGH)");
        gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
        gpio_set_level(dht_pin, 1);
        return DHT11_TIMEOUT_ERROR;
    }

    // 等待DHT11拉低（开始发送数据）
    ret = dht11_wait_for_level(0, DHT11_RESPONSE_TIMEOUT_US);
    if (ret != ESP_OK) {
        portEXIT_CRITICAL(&mux);
        ESP_LOGE(TAG, "Sensor ready timeout (timeout waiting for data start)");
        gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
        gpio_set_level(dht_pin, 1);
        return DHT11_TIMEOUT_ERROR;
    }

    // 读取40位数据
    for (int i = 0; i < 40; i++) {
        uint8_t bit = 0;
        ret = dht11_read_bit(&bit);
        if (ret != ESP_OK) {
            portEXIT_CRITICAL(&mux);
            ESP_LOGE(TAG, "Failed to read bit %d", i);
            gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
            gpio_set_level(dht_pin, 1);
            return ret;
        }

        raw_data[i / 8] <<= 1;
        raw_data[i / 8] |= bit;
    }

    // 退出临界区
    portEXIT_CRITICAL(&mux);

    gpio_set_direction(dht_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(dht_pin, 1);

    uint8_t checksum = raw_data[0] + raw_data[1] + raw_data[2] + raw_data[3];
    if (raw_data[4] != checksum) {
        ESP_LOGE(TAG, "Checksum error: calculated %02x, received %02x", checksum, raw_data[4]);
        return DHT11_CHECKSUM_ERROR;
    }

    data->humidity_int = raw_data[0];
    data->humidity_dec = raw_data[1];
    data->temperature_int = raw_data[2];
    data->temperature_dec = raw_data[3];

    ESP_LOGD(TAG, "Raw data: %02x %02x %02x %02x %02x",
             raw_data[0], raw_data[1], raw_data[2], raw_data[3], raw_data[4]);

    return ESP_OK;
}

esp_err_t dht11_read_data_with_retry(dht11_data_t *data, uint8_t max_retries) {
    if (max_retries == 0) {
        max_retries = 1;
    }
    if (max_retries > 10) {
        max_retries = 10;  // 限制最大重试次数
    }

    esp_err_t ret = ESP_FAIL;
    for (uint8_t i = 0; i < max_retries; i++) {
        ret = dht11_read_data(data);

        if (ret == ESP_OK) {
            if (i > 0) {
                ESP_LOGI(TAG, "Read success after %d retries", i);
            }
            return ESP_OK;
        }

        // 读取失败，等待2秒后重试（DHT11需要至少2秒恢复时间）
        if (i < max_retries - 1) {
            ESP_LOGW(TAG, "Read failed (attempt %d/%d), retrying in 2s...", i + 1, max_retries);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    ESP_LOGE(TAG, "Failed to read after %d attempts", max_retries);
    return ret;
}

void dht11_deinit(void) {
    if (dht_pin != GPIO_NUM_NC) {
        gpio_set_direction(dht_pin, GPIO_MODE_INPUT);
        dht_pin = GPIO_NUM_NC;
    }
}
