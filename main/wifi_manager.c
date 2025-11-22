/**
 * @file wifi_manager.c
 * @brief WiFi连接管理器实现
 *
 * 本文件实现了WiFi连接的完整管理功能，包括：
 * - WiFi初始化和配置
 * - 自动连接和重连机制
 * - 连接状态监控
 * - IP获取事件处理
 * - 错误处理和状态管理
 *
 * 技术特点：
 * - 基于FreeRTOS事件组实现同步
 * - 支持最多5次自动重试
 * - 完整的事件驱动架构
 * - 状态机管理连接流程
 */

#include "wifi_manager.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include <string.h>

// WiFi事件组标志位定义
#define WIFI_CONNECTED_BIT    BIT0    /**< WiFi连接成功标志 */
#define WIFI_FAIL_BIT         BIT1    /**< WiFi连接失败标志 */

// 配置参数
#define WIFI_MAXIMUM_RETRY    5       /**< 最大重试次数 */
#define WIFI_TIMEOUT_MS       30000   /**< 连接超时时间（毫秒） */

// 标签用于日志输出
static const char *TAG = "WIFI_MANAGER";

// 全局变量
static EventGroupHandle_t s_wifi_event_group;   /**< WiFi事件组句柄 */
static int s_retry_num = 0;                     /**< 当前重试次数 */
static wifi_status_t s_wifi_status = WIFI_DISCONNECTED;  /**< WiFi连接状态 */

/**
 * @brief WiFi事件处理函数
 *
 * 处理所有WiFi相关事件，实现状态机管理：
 * - STA启动：开始连接WiFi
 * - 断开连接：自动重试连接（最多5次）
 * - 获取IP：连接成功，设置事件标志
 *
 * @param arg 用户参数（未使用）
 * @param event_base 事件基础类型
 * @param event_id 事件ID
 * @param event_data 事件相关数据
 */
static void event_handler(void* arg, esp_event_base_t event_base,
                         int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT) {
        switch (event_id) {
            case WIFI_EVENT_STA_START:
                // WiFi站点模式启动，开始连接
                esp_wifi_connect();
                s_wifi_status = WIFI_CONNECTING;
                ESP_LOGI(TAG, "开始连接WiFi...");
                break;

            case WIFI_EVENT_STA_DISCONNECTED:
                // WiFi断开连接
                if (s_retry_num < WIFI_MAXIMUM_RETRY) {
                    // 在最大重试次数内，自动重连
                    esp_wifi_connect();
                    s_retry_num++;
                    ESP_LOGI(TAG, "WiFi断开，重试连接 (%d/%d)", s_retry_num, WIFI_MAXIMUM_RETRY);
                    s_wifi_status = WIFI_CONNECTING;
                } else {
                    // 超过最大重试次数，标记连接失败
                    xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
                    s_wifi_status = WIFI_CONNECT_FAILED;
                    ESP_LOGE(TAG, "WiFi连接失败，已达到最大重试次数");
                }
                break;

            default:
                break;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        // 成功获取IP地址，连接完成
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "WiFi连接成功，获取到IP地址: " IPSTR, IP2STR(&event->ip_info.ip));

        // 重置重试计数器
        s_retry_num = 0;
        s_wifi_status = WIFI_CONNECTED;

        // 设置连接成功事件标志
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/**
 * @brief 初始化WiFi管理器
 *
 * 完成WiFi系统的完整初始化：
 * - 创建事件组用于同步
 * - 初始化网络接口和WiFi驱动
 * - 注册事件处理函数
 * - 配置WiFi连接参数
 *
 * @param ssid WiFi网络名称
 * @param password WiFi密码
 * @return ESP_OK 初始化成功
 * @return ESP_ERR_INVALID_ARG 无效参数
 */
esp_err_t wifi_manager_init(const char *ssid, const char *password) {
    // 参数验证
    if (!ssid || !password) {
        ESP_LOGE(TAG, "SSID或密码为空");
        return ESP_ERR_INVALID_ARG;
    }

    if (strlen(ssid) == 0 || strlen(ssid) > 31) {
        ESP_LOGE(TAG, "SSID长度无效");
        return ESP_ERR_INVALID_ARG;
    }

    // 创建事件组用于连接状态同步
    s_wifi_event_group = xEventGroupCreate();
    if (s_wifi_event_group == NULL) {
        ESP_LOGE(TAG, "创建WiFi事件组失败");
        return ESP_ERR_NO_MEM;
    }

    // 初始化网络接口
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 创建默认WiFi站点接口
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    assert(sta_netif);

    // 初始化WiFi驱动
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 注册WiFi事件处理函数
    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    // 配置WiFi连接参数
    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,  // 支持WPA2-PSK加密
            .pmf_cfg = {
                .capable = true,       // 支持PMF（保护性管理帧）
                .required = false      // 但不强制要求
            },
        },
    };

    // 安全复制SSID和密码
    strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, password, sizeof(wifi_config.sta.password) - 1);

    // 应用WiFi配置
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));        // 设置为站点模式
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));  // 设置连接参数
    ESP_ERROR_CHECK(esp_wifi_start());                        // 启动WiFi

    ESP_LOGI(TAG, "WiFi管理器初始化完成，SSID: %s", ssid);
    return ESP_OK;
}

esp_err_t wifi_manager_connect(void) {
    ESP_LOGI(TAG, "等待WiFi连接...");

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
            WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
            pdFALSE,
            pdFALSE,
            portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi连接成功");
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "WiFi连接失败");
        return ESP_FAIL;
    }
}

esp_err_t wifi_manager_disconnect(void) {
    esp_err_t ret = esp_wifi_disconnect();
    if (ret == ESP_OK) {
        s_wifi_status = WIFI_DISCONNECTED;
        ESP_LOGI(TAG, "WiFi已断开");
    }
    return ret;
}

wifi_status_t wifi_manager_get_status(void) {
    return s_wifi_status;
}

bool wifi_manager_is_connected(void) {
    return s_wifi_status == WIFI_CONNECTED;
}
