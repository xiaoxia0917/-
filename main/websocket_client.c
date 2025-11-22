#include "websocket_client.h"
#include "esp_websocket_client.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "wifi_manager.h"
#include <string.h>
#include <stdio.h>
#include <sys/time.h>

// 外部函数声明（在sensor_websocket_main.c中定义）
extern int64_t get_current_timestamp_ms(void);

static const char *TAG = "WEBSOCKET_CLIENT";

// WebSocket客户端句柄
static esp_websocket_client_handle_t s_client = NULL;
static websocket_state_t s_state = WS_DISCONNECTED;
static websocket_config_t s_config = {0};
static TimerHandle_t s_heartbeat_timer = NULL;

// 心跳定时器回调
static void heartbeat_timer_callback(TimerHandle_t xTimer)
{
    if (websocket_is_connected()) {
        websocket_send_heartbeat();
    }
}

// WebSocket事件处理函数
static void websocket_event_handler(void *handler_args, esp_event_base_t base,
                                    int32_t event_id, void *event_data)
{
    esp_websocket_event_data_t *data = (esp_websocket_event_data_t *)event_data;

    switch (event_id) {
        case WEBSOCKET_EVENT_CONNECTED:
            ESP_LOGI(TAG, "✅ WebSocket连接成功");
            s_state = WS_CONNECTED;

            // 发送初始连接消息（符合标准格式）
            char connect_msg[512];
            snprintf(connect_msg, sizeof(connect_msg),
                    "{\"type\":\"connect\",\"senderId\":\"%s\",\"deviceType\":\"esp32_mic\",\"timestamp\":\"%lld\"}",
                    s_config.device_id, get_current_timestamp_ms());
            websocket_send_text(connect_msg);
            ESP_LOGI(TAG, "📤 发送初始连接消息");

            
            // 启动心跳定时器
            if (s_heartbeat_timer && s_config.heartbeat_interval_ms > 0) {
                xTimerStart(s_heartbeat_timer, 0);
            }
            break;

        case WEBSOCKET_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "❌ WebSocket断开连接");
            s_state = WS_DISCONNECTED;

            // 停止心跳定时器
            if (s_heartbeat_timer) {
                xTimerStop(s_heartbeat_timer, 0);
            }
            break;

        case WEBSOCKET_EVENT_DATA:
            ESP_LOGI(TAG, "📨 收到WebSocket数据");

            if (data->op_code == 0x01) {  // 文本帧
                ESP_LOGI(TAG, "收到文本消息 (长度=%d)", data->data_len);

                // 直接传递原始数据，避免复制和缓冲区问题
                if (s_config.on_message) {
                    s_config.on_message((const char*)data->data_ptr, data->data_len);
                }
            } else if (data->op_code == 0x02) {  // 二进制帧
                ESP_LOGI(TAG, "收到二进制数据 (长度=%d)", data->data_len);

                // 调用用户回调
                if (s_config.on_message) {
                    s_config.on_message((const char *)data->data_ptr, data->data_len);
                }
            } else if (data->op_code == 0x08) {  // 关闭帧
                ESP_LOGI(TAG, "收到关闭帧");
            } else if (data->op_code == 0x09) {  // Ping帧
                ESP_LOGD(TAG, "收到Ping帧");
            } else if (data->op_code == 0x0a) {  // Pong帧
                ESP_LOGD(TAG, "收到Pong帧");
            }
            break;

        case WEBSOCKET_EVENT_ERROR:
            ESP_LOGE(TAG, "❌ WebSocket错误");
            s_state = WS_ERROR;
            break;

        default:
            ESP_LOGD(TAG, "其他WebSocket事件: %ld", event_id);
            break;
    }
}

esp_err_t websocket_client_init(const websocket_config_t *config)
{
    if (!config || !config->uri || !config->device_id) {
        ESP_LOGE(TAG, "配置参数无效");
        return ESP_ERR_INVALID_ARG;
    }

    if (s_client) {
        ESP_LOGW(TAG, "WebSocket客户端已初始化");
        return ESP_OK;
    }

    // 保存配置
    s_config = *config;

    // 配置WebSocket客户端
    esp_websocket_client_config_t ws_cfg = {
        .uri = s_config.uri,
        .reconnect_timeout_ms = s_config.reconnect_timeout_ms > 0 ?
                                s_config.reconnect_timeout_ms : 5000,
        .network_timeout_ms = 10000,
        .buffer_size = 512,      // 进一步减小缓冲区减少内存压力
    };

    ESP_LOGI(TAG, "初始化WebSocket客户端");
    ESP_LOGI(TAG, "服务器URI: %s", s_config.uri);
    ESP_LOGI(TAG, "设备ID: %s", s_config.device_id);

    s_client = esp_websocket_client_init(&ws_cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "WebSocket客户端初始化失败");
        return ESP_FAIL;
    }

    // 注册事件处理器
    esp_err_t ret = esp_websocket_register_events(s_client,
                                                   WEBSOCKET_EVENT_ANY,
                                                   websocket_event_handler,
                                                   NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "注册事件处理器失败");
        esp_websocket_client_destroy(s_client);
        s_client = NULL;
        return ret;
    }

    // 临时禁用心跳定时器以减少定时器任务压力
    ESP_LOGI(TAG, "心跳定时器已禁用（减少内存压力）");
    /*
    if (s_config.heartbeat_interval_ms > 0) {
        s_heartbeat_timer = xTimerCreate(
            "heartbeat",
            pdMS_TO_TICKS(s_config.heartbeat_interval_ms),
            pdTRUE,  // 自动重载
            NULL,
            heartbeat_timer_callback
        );

        if (!s_heartbeat_timer) {
            ESP_LOGW(TAG, "创建心跳定时器失败");
        }
    }
    */

    ESP_LOGI(TAG, "WebSocket客户端初始化完成");
    return ESP_OK;
}

esp_err_t websocket_client_start(void)
{
    if (!s_client) {
        ESP_LOGE(TAG, "WebSocket客户端未初始化");
        return ESP_ERR_INVALID_STATE;
    }

    if (!wifi_manager_is_connected()) {
        ESP_LOGE(TAG, "WiFi未连接");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "启动WebSocket连接...");
    s_state = WS_CONNECTING;

    esp_err_t ret = esp_websocket_client_start(s_client);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "启动WebSocket失败: %s", esp_err_to_name(ret));
        s_state = WS_ERROR;
        return ret;
    }

    return ESP_OK;
}

esp_err_t websocket_client_stop(void)
{
    if (!s_client) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "停止WebSocket连接");

    // 停止心跳定时器
    if (s_heartbeat_timer) {
        xTimerStop(s_heartbeat_timer, 0);
        xTimerDelete(s_heartbeat_timer, 0);
        s_heartbeat_timer = NULL;
    }

    esp_err_t ret = esp_websocket_client_stop(s_client);
    esp_websocket_client_destroy(s_client);
    s_client = NULL;
    s_state = WS_DISCONNECTED;

    return ret;
}

esp_err_t websocket_send_text(const char *message)
{
    if (!s_client || !websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送消息");
        return ESP_ERR_INVALID_STATE;
    }

    if (!message) {
        return ESP_ERR_INVALID_ARG;
    }

    int len = strlen(message);
    int ret = esp_websocket_client_send_text(s_client, message, len, portMAX_DELAY);

    if (ret < 0) {
        ESP_LOGE(TAG, "发送文本消息失败");
        return ESP_FAIL;
    }

    ESP_LOGD(TAG, "发送文本消息成功 (长度=%d)", len);
    return ESP_OK;
}

esp_err_t websocket_send_binary(const uint8_t *data, size_t len)
{
    if (!s_client || !websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送数据");
        return ESP_ERR_INVALID_STATE;
    }

    if (!data || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    int ret = esp_websocket_client_send_bin(s_client, (const char *)data, len, portMAX_DELAY);

    if (ret < 0) {
        ESP_LOGE(TAG, "发送二进制数据失败");
        return ESP_FAIL;
    }

    ESP_LOGD(TAG, "发送二进制数据成功 (长度=%d)", len);
    return ESP_OK;
}

esp_err_t websocket_send_dht11_data(const dht11_data_t *dht_data)
{
    if (!dht_data) {
        return ESP_ERR_INVALID_ARG;
    }

    float temperature = dht_data->temperature_int + (dht_data->temperature_dec / 10.0f);
    float humidity = dht_data->humidity_int + (dht_data->humidity_dec / 10.0f);

    // 符合服务器标准格式：使用data字段包含传感器数据的JSON字符串
    char json_msg[512];
    snprintf(json_msg, sizeof(json_msg),
            "{\"type\":\"sensor_data\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"sensor\":\"DHT11\",\"temperature\":%.1f,\"humidity\":%.1f}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            temperature, humidity);

    ESP_LOGI(TAG, "发送DHT11数据: %.1f°C, %.1f%%", temperature, humidity);
    return websocket_send_text(json_msg);
}

esp_err_t websocket_send_mpu6050_data(const mpu6050_data_t *mpu_data,
                                       const euler_angles_t *angles)
{
    if (!mpu_data || !angles) {
        return ESP_ERR_INVALID_ARG;
    }

    // 符合服务器标准格式：使用data字段包含传感器数据
    char json_msg[768];
    snprintf(json_msg, sizeof(json_msg),
            "{\"type\":\"sensor_data\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"sensor\":\"MPU6050\","
            "\"accel\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
            "\"gyro\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
            "\"euler\":{\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f},"
            "\"temperature\":%.1f}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            mpu_data->accel_x, mpu_data->accel_y, mpu_data->accel_z,
            mpu_data->gyro_x, mpu_data->gyro_y, mpu_data->gyro_z,
            angles->roll, angles->pitch, angles->yaw,
            mpu_data->temperature);

    ESP_LOGI(TAG, "发送MPU6050数据: Roll:%.1f° Pitch:%.1f° Yaw:%.1f°",
             angles->roll, angles->pitch, angles->yaw);
    return websocket_send_text(json_msg);
}

esp_err_t websocket_send_all_sensors(const dht11_data_t *dht_data,
                                      const mpu6050_data_t *mpu_data,
                                      const euler_angles_t *angles)
{
    if (!dht_data || !mpu_data || !angles) {
        return ESP_ERR_INVALID_ARG;
    }

    float dht_temp = dht_data->temperature_int + (dht_data->temperature_dec / 10.0f);
    float humidity = dht_data->humidity_int + (dht_data->humidity_dec / 10.0f);

    // 符合服务器标准格式：使用data字段包含所有传感器数据
    char json_msg[1024];
    snprintf(json_msg, sizeof(json_msg),
            "{\"type\":\"sensor_data\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"sensor\":\"ALL\","
            "\"dht11\":{\"temperature\":%.1f,\"humidity\":%.1f},"
            "\"mpu6050\":{"
            "\"accel\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
            "\"gyro\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
            "\"euler\":{\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f},"
            "\"temperature\":%.1f}}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            dht_temp, humidity,
            mpu_data->accel_x, mpu_data->accel_y, mpu_data->accel_z,
            mpu_data->gyro_x, mpu_data->gyro_y, mpu_data->gyro_z,
            angles->roll, angles->pitch, angles->yaw,
            mpu_data->temperature);

    ESP_LOGI(TAG, "发送所有传感器数据");
    return websocket_send_text(json_msg);
}

esp_err_t websocket_send_heartbeat(void)
{
    char heartbeat_msg[256];
    snprintf(heartbeat_msg, sizeof(heartbeat_msg),
            "{\"type\":\"heartbeat\",\"data\":\"ping\",\"timestamp\":\"%lld\"}",
            get_current_timestamp_ms());

    ESP_LOGD(TAG, "发送心跳包");
    return websocket_send_text(heartbeat_msg);
}

esp_err_t websocket_send_fall_alert(float roll, float pitch, float yaw,
                                   float accel_magnitude, int64_t timestamp)
{
    if (!websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送摔倒报警");
        return ESP_ERR_INVALID_STATE;
    }

    char alert_msg[512];
    snprintf(alert_msg, sizeof(alert_msg),
            "{\"type\":\"alert\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"alert_type\":\"fall_detected\","
            "\"severity\":\"high\","
            "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
            "\"accel_magnitude\":%.2f,"
            "\"location\":\"helmet\","
            "\"timestamp_us\":\"%lld\","
            "\"message\":\"安全头盔检测到摔倒！\"}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            roll, pitch, yaw, accel_magnitude, timestamp);

    ESP_LOGE(TAG, "🚨 发送摔倒报警: Roll:%.1f° Pitch:%.1f° Accel:%.2fg",
             roll, pitch, accel_magnitude);
    return websocket_send_text(alert_msg);
}

esp_err_t websocket_send_fall_recovered(float roll, float pitch, float yaw,
                                       int64_t timestamp)
{
    if (!websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送姿态恢复消息");
        return ESP_ERR_INVALID_STATE;
    }

    char recover_msg[512];
    snprintf(recover_msg, sizeof(recover_msg),
            "{\"type\":\"alert\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"alert_type\":\"fall_recovered\","
            "\"severity\":\"info\","
            "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
            "\"location\":\"helmet\","
            "\"timestamp_us\":\"%lld\","
            "\"message\":\"安全头盔检测到姿态恢复正常！\"}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            roll, pitch, yaw, timestamp);

    ESP_LOGI(TAG, "✅ 发送姿态恢复: Roll:%.1f° Pitch:%.1f° Yaw:%.1f°",
             roll, pitch, yaw);
    return websocket_send_text(recover_msg);
}

esp_err_t websocket_send_sensor_error(bool dht_failed, bool mpu_failed)
{
    if (!s_client || !websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送错误消息");
        return ESP_ERR_INVALID_STATE;
    }

    // 使用标准格式发送传感器状态
    char error_msg[512];
    char status_text[128];

    if (dht_failed && mpu_failed) {
        snprintf(status_text, sizeof(status_text), "传感器故障：DHT11和MPU6050都无响应");
    } else if (dht_failed) {
        snprintf(status_text, sizeof(status_text), "传感器故障：DHT11无响应");
    } else if (mpu_failed) {
        snprintf(status_text, sizeof(status_text), "传感器故障：MPU6050无响应");
    } else {
        snprintf(status_text, sizeof(status_text), "传感器状态：全部正常");
    }

    snprintf(error_msg, sizeof(error_msg),
            "{\"type\":\"data\",\"data\":\"%s\",\"timestamp\":\"%lld\"}",
            status_text, get_current_timestamp_ms());

    ESP_LOGI(TAG, "发送传感器状态: DHT11=%s, MPU6050=%s",
             dht_failed ? "失败" : "正常",
             mpu_failed ? "失败" : "正常");

    return websocket_send_text(error_msg);
}


esp_err_t websocket_send_max30102_data(const max30102_data_t *max_data)
{
    if (!max_data) {
        return ESP_ERR_INVALID_ARG;
    }

    // 符合服务器标准格式：使用data字段包含传感器数据
    char json_msg[768];
    snprintf(json_msg, sizeof(json_msg),
            "{\"type\":\"sensor_data\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"sensor\":\"MAX30102\","
            "\"heart_rate\":%ld,\"spo2\":%.1f,"
            "\"red\":%lu,\"ir\":%lu,"
            "\"temperature\":%.1f,\"valid\":%s}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            (long)max_data->heart_rate, max_data->spo2,
            (unsigned long)max_data->red, (unsigned long)max_data->ir,
            max_data->temperature,
            max_data->valid ? "true" : "false");

    ESP_LOGI(TAG, "发送MAX30102数据: HR:%ldBPM, SpO2:%.1f%%, Valid:%s",
             (long)max_data->heart_rate, max_data->spo2,
             max_data->valid ? "是" : "否");
    return websocket_send_text(json_msg);
}

esp_err_t websocket_send_smoke_alert(float smoke_ratio, smoke_level_t level,
                                   float voltage, int64_t timestamp)
{
    if (!websocket_is_connected()) {
        ESP_LOGW(TAG, "WebSocket未连接，无法发送烟雾报警");
        return ESP_ERR_INVALID_STATE;
    }

    char alert_msg[768];

    // 将smoke_level_t转换为字符串
    const char *level_str;
    const char *severity;

    switch (level) {
        case SMOKE_LEVEL_SAFE:
            level_str = "安全";
            severity = "low";
            break;
        case SMOKE_LEVEL_LOW:
            level_str = "低浓度";
            severity = "medium";
            break;
        case SMOKE_LEVEL_MEDIUM:
            level_str = "中等浓度";
            severity = "high";
            break;
        case SMOKE_LEVEL_HIGH:
            level_str = "高浓度";
            severity = "critical";
            break;
        case SMOKE_LEVEL_CRITICAL:
            level_str = "危险";
            severity = "critical";
            break;
        default:
            level_str = "未知";
            severity = "medium";
            break;
    }

    snprintf(alert_msg, sizeof(alert_msg),
            "{\"type\":\"alert\",\"senderId\":\"%s\",\"timestamp\":\"%lld\","
            "\"data\":{\"alert_type\":\"smoke_detected\","
            "\"severity\":\"%s\","
            "\"smoke_ratio\":%.2f,"
            "\"smoke_level\":\"%s\","
            "\"voltage\":%.3f,"
            "\"threshold\":%.1f,"
            "\"location\":\"helmet\","
            "\"timestamp_us\":\"%lld\","
            "\"message\":\"安全头盔检测到烟雾！等级：%s\"}}",
            s_config.device_id,
            get_current_timestamp_ms(),
            severity,
            smoke_ratio,
            level_str,
            voltage,
            mq2_get_alarm_threshold(),
            timestamp,
            level_str);

    ESP_LOGE(TAG, "🔥 发送烟雾报警: 浓度=%.2f, 等级=%s, 电压=%.3fV",
             smoke_ratio, level_str, voltage);
    return websocket_send_text(alert_msg);
}

websocket_state_t websocket_get_state(void)
{
    return s_state;
}

bool websocket_is_connected(void)
{
    return s_state == WS_CONNECTED && s_client != NULL &&
           esp_websocket_client_is_connected(s_client);
}
