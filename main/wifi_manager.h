#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_event.h"

typedef enum {
    WIFI_DISCONNECTED,
    WIFI_CONNECTING,
    WIFI_CONNECTED,
    WIFI_CONNECT_FAILED
} wifi_status_t;

/**
 * @brief 初始化WiFi管理器
 * @param ssid WiFi名称
 * @param password WiFi密码
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t wifi_manager_init(const char *ssid, const char *password);

/**
 * @brief 连接到WiFi
 * @return ESP_OK 成功, ESP_FAIL 失败
 */
esp_err_t wifi_manager_connect(void);

/**
 * @brief 断开WiFi连接
 * @return ESP_OK 成功, 其他值失败
 */
esp_err_t wifi_manager_disconnect(void);

/**
 * @brief 获取WiFi状态
 * @return wifi_status_t 当前状态
 */
wifi_status_t wifi_manager_get_status(void);

/**
 * @brief 检查WiFi是否已连接
 * @return true 已连接, false 未连接
 */
bool wifi_manager_is_connected(void);

#endif
