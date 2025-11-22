#ifndef WEBSOCKET_CLIENT_H
#define WEBSOCKET_CLIENT_H

#include "esp_err.h"
#include "dht11.h"
#include "mpu6050.h"
#include "euler_angles.h"
#include "max30102.h"
#include "mq2_smoke_sensor.h"

/**
 * @brief WebSocket连接状态
 */
typedef enum {
    WS_DISCONNECTED,
    WS_CONNECTING,
    WS_CONNECTED,
    WS_ERROR
} websocket_state_t;

/**
 * @brief 接收消息的回调函数类型
 * @param data 接收到的数据
 * @param len 数据长度
 */
typedef void (*websocket_receive_callback_t)(const char *data, size_t len);

/**
 * @brief WebSocket配置结构体
 */
typedef struct {
    const char *uri;                        // WebSocket服务器URI (ws://host:port/path)
    const char *device_id;                  // 设备ID (如: "xiaozhi-esp32")
    websocket_receive_callback_t on_message; // 接收消息回调
    uint32_t reconnect_timeout_ms;          // 重连超时��间
    uint32_t heartbeat_interval_ms;         // 心跳间隔
} websocket_config_t;

/**
 * @brief 初始化WebSocket客户端
 * @param config WebSocket配置
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_client_init(const websocket_config_t *config);

/**
 * @brief 启动WebSocket连接
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_client_start(void);

/**
 * @brief 停止WebSocket连接
 * @return ESP_OK 成功
 */
esp_err_t websocket_client_stop(void);

/**
 * @brief 发送文本消息
 * @param message 消息内容
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_text(const char *message);

/**
 * @brief 发送二进制数据
 * @param data 数据指针
 * @param len 数据长度
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_binary(const uint8_t *data, size_t len);

/**
 * @brief 发送DHT11传感器数据
 * @param dht_data DHT11数据
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_dht11_data(const dht11_data_t *dht_data);

/**
 * @brief 发送MPU6050传感器数据
 * @param mpu_data MPU6050数据
 * @param angles 欧拉角数据
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_mpu6050_data(const mpu6050_data_t *mpu_data,
                                       const euler_angles_t *angles);

/**
 * @brief 发送所有传感器数据
 * @param dht_data DHT11数据
 * @param mpu_data MPU6050数据
 * @param angles 欧拉角数据
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_all_sensors(const dht11_data_t *dht_data,
                                      const mpu6050_data_t *mpu_data,
                                      const euler_angles_t *angles);

/**
 * @brief 发送心跳包
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_heartbeat(void);

/**
 * @brief 发送摔倒报警消息
 * @param roll Roll角度
 * @param pitch Pitch角度
 * @param yaw Yaw角度
 * @param accel_magnitude 加速度幅值
 * @param timestamp 时间戳
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_fall_alert(float roll, float pitch, float yaw,
                                   float accel_magnitude, int64_t timestamp);

/**
 * @brief 发送姿态恢复消息
 * @param roll Roll角度
 * @param pitch Pitch角度
 * @param yaw Yaw角度
 * @param timestamp 时间戳
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_fall_recovered(float roll, float pitch, float yaw,
                                       int64_t timestamp);

/**
 * @brief 发送传感器错误消息
 * @param dht_failed DHT11是否失败
 * @param mpu_failed MPU6050是否失败
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_sensor_error(bool dht_failed, bool mpu_failed);


/**
 * @brief 发送MAX30102传感器数据
 * @param max_data MAX30102数据
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_max30102_data(const max30102_data_t *max_data);

/**
 * @brief 发送烟雾报警消息
 * @param smoke_ratio 烟雾浓度比例
 * @param level 烟雾等级
 * @param voltage 传感器电压
 * @param timestamp 时间戳
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t websocket_send_smoke_alert(float smoke_ratio, smoke_level_t level,
                                   float voltage, int64_t timestamp);

/**
 * @brief 获取WebSocket连接状态
 * @return websocket_state_t 当前状态
 */
websocket_state_t websocket_get_state(void);

/**
 * @brief 检查WebSocket是否已连接
 * @return true 已连接, false 未连接
 */
bool websocket_is_connected(void);

#endif
