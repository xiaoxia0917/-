/*
 * ESP32-S3 WebSocket双向通信系统
 *
 * 功能：
 * - 读取DHT11温湿度传感器
 * - 读取MPU6050姿态传感器（高频摔倒检测）
 * - 读取MAX30102心率血氧传感器
 * - 读取MQ-2烟雾传感器（烟雾报警检测）
 * - 通过WebSocket连接到服务器（支持双向通信）
 * - 定期上传传感器数据
 * - 接收并处理服务器命令
 * - 自动重连和心跳机制
 */

#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "cJSON.h"
#include "dht11.h"
#include "mpu6050.h"
#include "euler_angles.h"
#include "wifi_manager.h"
#include "websocket_client.h"
#include "network_config.h"
#include "max30102.h"
#include "fall_detection.h"
#include "mq2_smoke_sensor.h"
#include "esp_sntp.h"
#include <time.h>
#include <sys/time.h>

static const char *TAG = "SENSOR_WS";

// 硬件配置
#define DHT11_GPIO_PIN    GPIO_NUM_2  // 从GPIO4改为GPIO2（解决GPIO4无法拉低问题）

// MPU6050 I2C配置
#define MPU_I2C_SDA_PIN   8
#define MPU_I2C_SCL_PIN   9
#define MPU_I2C_PORT      I2C_NUM_0

// MAX30102 I2C配置（独立I2C总线）
#define MAX_I2C_SDA_PIN   6
#define MAX_I2C_SCL_PIN   7
#define MAX_I2C_PORT      I2C_NUM_1
#define MAX_INT_PIN       GPIO_NUM_10  // 中断引脚

// MQ-2烟雾传感器ADC配置
#define MQ2_ADC_CHANNEL   ADC_CHANNEL_3   // GPIO3 (ADC1_CH3)
#define MQ2_ALARM_THRESHOLD  300.0f        // 烟雾报警阈值

// 传感器读取间隔（DHT11建议至少2秒，这里设置为5秒确保稳定性）
#define SENSOR_READ_INTERVAL_MS  5000
#define DHT11_MAX_RETRIES        3  // DHT11最大重试次数
#define MPU_SAMPLE_INTERVAL_MS   100  // MPU6050采样间隔（100ms = 10Hz）
#define MQ2_SAMPLE_INTERVAL_MS   500  // MQ-2采样间隔（500ms = 2Hz）

// 全局变量
static bool g_data_upload_enabled = true;  // 控制是否上传数据

// MPU6050任务共享数据（线程安全）
static SemaphoreHandle_t g_mpu_mutex = NULL;
static mpu6050_data_t g_mpu_data = {0};
static euler_angles_t g_euler_angles = {0};
static bool g_mpu_data_valid = false;
static int g_mpu_error_count = 0;

// 烟雾传感器全局变量
static mq2_data_t g_mq2_data = {0};
static bool g_mq2_alarm_active = false;
static int64_t g_last_smoke_alarm_time = 0;
static bool g_mq2_initialized = false;

// 简化运动检测全局变量
#define MOTION_BUFFER_SIZE   64      // 运动检测缓冲区大小
#define SAMPLE_RATE_HZ       10      // MPU6050采样率
static float g_accel_buffer[MOTION_BUFFER_SIZE] = {0};
static int g_accel_buffer_index = 0;
static int64_t g_last_motion_time = 0;
static bool g_motion_detection_initialized = false;


// 函数声明
void mpu6050_task(void *arg);
void mq2_smoke_task(void *arg);
void mq2_background_calibrate_task(void *arg);
void sntp_sync_time_callback(struct timeval *tv);
void initialize_sntp(void);
int64_t get_current_timestamp_ms(void);
void time_display_task(void *arg);

/**
 * @brief 处理从服务器接收到的消息
 */
void handle_websocket_message(const char *data, size_t len)
{
    // 立即返回如果数据为空或过大
    if (!data || len == 0 || len > 1024) {
        return;
    }

    // 创建栈缓冲区确保字符串以null结尾
    char temp_buf[1025];
    memcpy(temp_buf, data, len);
    temp_buf[len] = '\0';

    // 解析JSON消息
    cJSON *root = cJSON_Parse(temp_buf);
    if (!root) {
        return;
    }

    // 获取消息类型
    cJSON *type = cJSON_GetObjectItem(root, "type");
    if (!type || !cJSON_IsString(type)) {
        return;
    }

    // 处理不同类型的消息
    if (strcmp(type->valuestring, "command") == 0) {
        // 处理命令
        cJSON *command = cJSON_GetObjectItem(root, "command");
        if (command && cJSON_IsString(command)) {
            if (strcmp(command->valuestring, "restart") == 0) {
                vTaskDelay(3000 / portTICK_PERIOD_MS);
                esp_restart();
            }
            else if (strcmp(command->valuestring, "start_upload") == 0) {
                g_data_upload_enabled = true;
            }
            else if (strcmp(command->valuestring, "stop_upload") == 0) {
                g_data_upload_enabled = false;
            }
        }
    }
    else if (strcmp(type->valuestring, "config") == 0) {
        // 处理配置更新
        cJSON *interval = cJSON_GetObjectItem(root, "upload_interval");
        if (interval && cJSON_IsNumber(interval)) {
            // 可以在这里更新配置
        }
    }
    else if (strcmp(type->valuestring, "ping") == 0) {
        // 响应ping
        static const char pong_msg[] = "{\"type\":\"data\",\"data\":\"pong\"}";
        websocket_send_text(pong_msg);
    }
    else if (strcmp(type->valuestring, "alert") == 0) {
        // 处理摔倒警报，但只记录，不处理
    }

    // 清理JSON对象
    cJSON_Delete(root);
}

/**
 * @brief SNTP时间同步回调函数
 */
void sntp_sync_time_callback(struct timeval *tv)
{
    time_t now = tv->tv_sec;
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);

    printf("\n========================================\n");
    printf("⏰ 时间同步成功！\n");
    printf("当前北京时间: %04d-%02d-%02d %02d:%02d:%02d\n",
           timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
           timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    printf("========================================\n\n");
}

/**
 * @brief 初始化SNTP时间同步
 */
void initialize_sntp(void)
{
    printf("初始化SNTP时间同步...\n");

    // 设置时区为中国标准时间 (UTC+8)
    setenv("TZ", "CST-8", 1);
    tzset();

    // 配置SNTP
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);

    // 使用中国NTP服务器
    esp_sntp_setservername(0, "ntp.aliyun.com");      // 阿里云NTP
    esp_sntp_setservername(1, "ntp.tencent.com");     // 腾讯NTP
    esp_sntp_setservername(2, "cn.ntp.org.cn");       // 中国NTP

    // 设置时间同步回调
    sntp_set_time_sync_notification_cb(sntp_sync_time_callback);

    // 启动SNTP
    esp_sntp_init();

    printf("等待SNTP时间同步...\n");

    // 等待时间同步（最多等待15秒）
    int retry = 0;
    const int retry_count = 30;
    printf("等待SNTP时间同步（最长15秒）...");

    while (sntp_get_sync_status() == SNTP_SYNC_STATUS_RESET && ++retry < retry_count) {
        if (retry % 2 == 0) {  // 每秒显示一个点
            printf(".");
            fflush(stdout);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    printf("\n");

    if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
        printf("✅ 时间同步状态检查成功\n");
    } else {
        printf("⚠️  时间同步状态检查超时（但回调可能已成功）\n");
        printf("ℹ️  将在后续使用真实时间（如果SNTP回调已执行）\n");
    }
}

/**
 * @brief 获取当前 Unix 时间戳（毫秒）
 * @return Unix 时间戳，如果时间未同步则返回系统运行时间
 */
int64_t get_current_timestamp_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);

    // 检查时间是否已经同步（2020年之后的合理时间）
    if (tv.tv_sec < 1577836800) {  // 2020-01-01 00:00:00 UTC
        return esp_timer_get_time() / 1000;  // 降级到系统时间
    }

    return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/**
 * @brief 实时时间显示任务（用于调试）
 * 等待SNTP同步后，每5秒显示一次北京时间
 */
void time_display_task(void *arg)
{
    printf("🕐 时间显示任务启动，等待SNTP同步...\n");

    // 等待SNTP同步（最多等待30秒）
    int sync_wait_retry = 0;
    const int max_sync_retries = 60;  // 30秒，每0.5秒检查一次

    while (sync_wait_retry < max_sync_retries) {
        int64_t test_timestamp = get_current_timestamp_ms();
        time_t test_time = test_timestamp / 1000;

        if (test_time >= 1577836800) {  // 2020年之后，说明时间已同步
            printf("✅ 检测到时间同步成功！开始显示实时时间\n");
            printf("========================================\n");
            break;
        }

        if (sync_wait_retry % 2 == 0) {  // 每秒显示一次等待信息
            printf("⏳ 等待时间同步中... (%d/30秒)\n", (sync_wait_retry / 2) + 1);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
        sync_wait_retry++;
    }

    if (sync_wait_retry >= max_sync_retries) {
        printf("⚠️ 等待时间同步超时，将显示系统时间\n");
        printf("========================================\n");
    }

    // 开始显示时间
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t display_interval = pdMS_TO_TICKS(5000);  // 5秒间隔

    while (1) {
        // 获取当前时间��
        int64_t timestamp = get_current_timestamp_ms();
        time_t current_time = timestamp / 1000;
        struct tm timeinfo;
        localtime_r(&current_time, &timeinfo);

        // 获取毫秒部分
        int milliseconds = timestamp % 1000;

        // 检查时间是否同步成功
        if (current_time < 1577836800) {  // 2020年之前
            printf("🕐 [系统时间]  %04d-%02d-%02d %02d:%02d:%02d.%03d (未同步)\n",
                   timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                   timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec, milliseconds);
        } else {
            printf("🕐 [北京时间]  %04d-%02d-%02d %02d:%02d:%02d.%03d (Unix:%lldms)\n",
                   timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                   timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec, milliseconds, timestamp);
        }

        // 显示Unix时间戳（方便调试）
        printf("📊 Unix Timestamp: %lld ms\n", timestamp);
        printf("----------------------------------------\n");

        // 精确控制显示间隔
        vTaskDelayUntil(&last_wake_time, display_interval);
    }
}

void app_main(void)
{
    // 增加定时器任务栈配置（通过菜单项配置）
    // 注意：这需要在 sdkconfig 中设置 CONFIG_TIMER_TASK_STACK_SIZE=4096

    printf("========================================\n");
    printf("ESP32-S3 WebSocket双向通信系统启动\n");
    printf("========================================\n");

    // 打印芯片信息
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);
    printf("芯片型号: %s\n", CONFIG_IDF_TARGET);
    printf("CPU核心数: %d\n", chip_info.cores);
    printf("最小空闲堆内存: %" PRIu32 " 字节\n", esp_get_minimum_free_heap_size());

    // 初始化NVS (WiFi需要)
    printf("\n初始化NVS...\n");
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 初始化DHT11
    printf("\n初始化DHT11传感器 (GPIO %d)...\n", DHT11_GPIO_PIN);
    ret = dht11_init(DHT11_GPIO_PIN);
    if (ret != ESP_OK) {
        printf("⚠ DHT11初始化失败: %s\n", esp_err_to_name(ret));
    } else {
        printf("DHT11初始化成功\n");
    }

    // 创建MPU6050互斥锁
    g_mpu_mutex = xSemaphoreCreateMutex();
    if (g_mpu_mutex == NULL) {
        printf("❌ 创建MPU互斥锁失败\n");
        return;
    }

    // 初始化MPU6050
    printf("\n初始化MPU6050传感器 (I2C0: SDA=%d, SCL=%d)...\n", MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN);
    ret = mpu6050_init(MPU_I2C_PORT, MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN);
    bool mpu_initialized = false;
    static mpu6050_calibration_t calibration = {0};  // 改为static，让任务能访问

    if (ret != ESP_OK) {
        printf("⚠ MPU6050初始化失败（将继续运行，稍后发送错误消息）\n");
    } else {
        printf("MPU6050初始化成功\n");
        mpu_initialized = true;

        // 校准MPU6050（非常重要！）
        printf("\n⚠️  请保持设备静止，正在校准MPU6050...\n");
        vTaskDelay(pdMS_TO_TICKS(1000)); // 等待1秒让设备稳定

        ret = mpu6050_calibrate(&calibration);
        if (ret == ESP_OK) {
            printf("✅ MPU6050校准完成\n\n");
        } else {
            printf("⚠️  MPU6050校准失败，将使用默认值\n\n");
        }
    }

    // 初始化MAX30102（使用独立I2C总线）
    printf("\n初始化MAX30102传感器 (I2C1: SDA=%d, SCL=%d, INT=%d)...\n",
           MAX_I2C_SDA_PIN, MAX_I2C_SCL_PIN, MAX_INT_PIN);
    ret = max30102_init(MAX_I2C_PORT, MAX_I2C_SDA_PIN, MAX_I2C_SCL_PIN, MAX_INT_PIN);
    bool max_initialized = false;

    if (ret != ESP_OK) {
        printf("⚠ MAX30102初始化失败（将继续运行）\n");
    } else {
        printf("MAX30102初始化成功\n");
        max_initialized = true;
    }

    // 初始化MQ-2烟雾传感器（快速模式，不等待预热）
    printf("\n初始化MQ-2烟雾传感器 (ADC1_CH%d)...\n", MQ2_ADC_CHANNEL);
    mq2_config_t mq2_config = {
        .adc_channel = MQ2_ADC_CHANNEL,
        .smoke_threshold = MQ2_ALARM_THRESHOLD,
        .enable_debounce = true,
        .debounce_time_ms = 3000  // 3秒防抖
    };
    ret = mq2_init(&mq2_config);

    if (ret != ESP_OK) {
        printf("⚠ MQ-2烟雾传感器初始化失败（将继续运行）\n");
        g_mq2_initialized = false;
    } else {
        printf("✅ MQ-2烟雾传感器硬件初始化成功\n");
        printf("   报警阈值: %.1f\n", MQ2_ALARM_THRESHOLD);
        printf("   防抖时间: %d ms\n", mq2_config.debounce_time_ms);
        printf("   ℹ️ 校准将在后台进行...\n");
        g_mq2_initialized = true;
    }

    // 初始化WiFi
    printf("\n========================================\n");
    printf("开始连接WiFi...\n");
    printf("SSID: %s\n", WIFI_SSID);
    printf("========================================\n");
    ret = wifi_manager_init(WIFI_SSID, WIFI_PASSWORD);
    if (ret != ESP_OK) {
        printf("WiFi初始化失败\n");
        return;
    }

    // 等待WiFi连接
    ret = wifi_manager_connect();
    if (ret != ESP_OK) {
        printf("WiFi连接失败，请检查配置\n");
        return;
    }
    printf("WiFi连接成功！\n");

    // 初始化SNTP时间同步（获取北京时间）
    printf("\n========================================\n");
    printf("同步网络时间...\n");
    printf("========================================\n");
    initialize_sntp();

    // 验证时间戳
    int64_t test_timestamp = get_current_timestamp_ms();
    time_t test_time = test_timestamp / 1000;
    struct tm test_tm;
    localtime_r(&test_time, &test_tm);
    printf("📅 验证时间戳: %04d-%02d-%02d %02d:%02d:%02d\n",
           test_tm.tm_year + 1900, test_tm.tm_mon + 1, test_tm.tm_mday,
           test_tm.tm_hour, test_tm.tm_min, test_tm.tm_sec);

    // 初始化WebSocket客户端
    printf("\n========================================\n");
    printf("初始化WebSocket客户端...\n");
    printf("服务器URI: %s\n", WEBSOCKET_SERVER_URI);
    printf("设备ID: %s\n", WEBSOCKET_DEVICE_ID);
    printf("========================================\n");

    websocket_config_t ws_config = {
        .uri = WEBSOCKET_SERVER_URI,
        .device_id = WEBSOCKET_DEVICE_ID,
        .on_message = handle_websocket_message,
        .reconnect_timeout_ms = RECONNECT_TIMEOUT_MS,
        .heartbeat_interval_ms = HEARTBEAT_INTERVAL_MS,
    };

    ret = websocket_client_init(&ws_config);
    if (ret != ESP_OK) {
        printf("WebSocket客户端初始化失败\n");
        return;
    }

    // 启动WebSocket连接
    ret = websocket_client_start();
    if (ret != ESP_OK) {
        printf("WebSocket连接启动失败\n");
        return;
    }

    printf("\n========================================\n");
    printf("系统启动完成，开始监测传感器数据\n");
    printf("上传间隔: %d 秒\n", UPLOAD_INTERVAL_MS / 1000);
    printf("心跳间隔: %d 秒\n", HEARTBEAT_INTERVAL_MS / 1000);
    printf("========================================\n\n");

    // 等待系统稳定（避免看门狗复位）
    vTaskDelay(pdMS_TO_TICKS(100));

    // 初始化摔倒检测
    printf("\n初始化摔倒检测系统...\n");
    fall_detection_config_t fall_config = {
        .angle_threshold = 60.0f,           // Roll或Pitch超过60度视为异常
        .accel_threshold = 3.0f,            // 冲击力超过3g视为摔倒冲击
        .accel_freefall_threshold = 0.5f,   // 加速度低于0.5g视为自由落体
        .stable_time_ms = 500,              // 异常姿态持续500ms才确认摔倒
        .cooldown_time_ms = 10000           // 摔倒后10秒内不再检测
    };
    fall_detection_init(&fall_config);
    printf("✅ 摔倒检测系统初始化完成\n");

    // 初始化简化运动检测
    printf("\n初始化运动检测系统...\n");
    g_motion_detection_initialized = true;
    printf("✅ 运动检测系统初始化成功\n");
    printf("   缓冲区大小: %d\n", MOTION_BUFFER_SIZE);
    printf("   采样率: %d Hz\n", SAMPLE_RATE_HZ);
    printf("   分析间隔: 5秒\n");

    // 启动时间显示任务（用于调试）
    xTaskCreate(time_display_task, "time_display_task", 3072, NULL, 2, NULL);
    printf("✅ 时间显示任务已启动（优先级2，每5秒显示一次）\n");

    // 启动MPU6050高频采样任务（如果初始化成功）
    if (mpu_initialized) {
        xTaskCreate(mpu6050_task, "mpu6050_task", 4096, &calibration, 6, NULL);
        printf("✅ MPU6050任务已启动（优先级6，采样率10Hz）\n");

        // 等待MPU6050任务完成第一次采样，获取初始欧拉角
        printf("等待MPU6050初始化角度...\n");
        vTaskDelay(pdMS_TO_TICKS(300)); // 等待300ms让任务至少运行3次

        // 尝试读取初始角度，增加等待时间
        int retry_count = 0;
        while (!g_mpu_data_valid && retry_count < 20) {
            vTaskDelay(pdMS_TO_TICKS(100));
            retry_count++;
            if (retry_count % 5 == 0) {
                printf("  等待MPU6050数据... (%d/20)\n", retry_count);
            }
        }

        if (g_mpu_data_valid) {
            printf("✅ MPU6050初始角度: Roll=%.1f°, Pitch=%.1f°, Yaw=%.1f°\n",
                   g_euler_angles.roll, g_euler_angles.pitch, g_euler_angles.yaw);
            printf("  加速度: X=%.3fg, Y=%.3fg, Z=%.3fg\n",
                   g_mpu_data.accel_x, g_mpu_data.accel_y, g_mpu_data.accel_z);
        } else {
            printf("⚠ MPU6050数据未就绪，检查传感器连接\n");

            // 尝试直接读取一次用于调试
            mpu6050_data_t test_data;
            esp_err_t ret = mpu6050_read_data(&test_data);
            if (ret == ESP_OK) {
                printf("  直接读取测试: Accel(%.3f,%.3f,%.3f) Gyro(%.3f,%.3f,%.3f)\n",
                       test_data.accel_x, test_data.accel_y, test_data.accel_z,
                       test_data.gyro_x, test_data.gyro_y, test_data.gyro_z);
            } else {
                printf("  直接读取失败: %s\n", esp_err_to_name(ret));
            }
        }
    }

    // 启动烟雾传感器监测任务（如果初始化成功）
    if (g_mq2_initialized) {
        xTaskCreate(mq2_smoke_task, "mq2_smoke_task", 3072, NULL, 5, NULL);
        printf("✅ MQ-2烟雾传感器任务已启动（优先级5，采样率2Hz）\n");

        // 30秒后启动后台校准任务（等系统完全启动）
        xTaskCreate(mq2_background_calibrate_task, "mq2_calibrate", 4096, NULL, 1, NULL);
    }

    int64_t last_upload_time = 0;

    // MAX30102采样计数器（每次循环都采样，但不显示）
    max30102_data_t max_data = {0};
    bool max_success = false;
    int max_sample_count = 0;

      while (1) {
        // 读取DHT11（使用重试机制，最多重试3次）
        dht11_data_t dht_data;
        bool dht_success = (dht11_read_data_with_retry(&dht_data, DHT11_MAX_RETRIES) == ESP_OK);

        // 从MPU6050任务读取共享数据（线程安全）
        mpu6050_data_t mpu_data;
        euler_angles_t angles;
        bool mpu_success = false;
        int mpu_error_count = 0;

        if (xSemaphoreTake(g_mpu_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            mpu_success = g_mpu_data_valid;
            mpu_data = g_mpu_data;
            angles = g_euler_angles;
            mpu_error_count = g_mpu_error_count;
            xSemaphoreGive(g_mpu_mutex);
        }

        // 监控内存使用
        // 快速采样MAX30102（每次循环都采样，100Hz采样率需要每10ms一次）
        if (max_initialized) {
            max30102_data_t temp_max_data;
            for (int i = 0; i < 50; i++) {  // 每5秒循环，采样50次 = 100ms一次
                esp_err_t ret = max30102_read_data(&temp_max_data);
                if (ret == ESP_OK) {
                    max_sample_count++;
                    // 只有当数据有效时才更新保存的数据
                    if (temp_max_data.valid) {
                        max_data = temp_max_data;
                        max_success = true;
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(100));  // 100ms间隔
            }
        }

        // 显示传感器数据
        if (dht_success) {
            float temperature = dht_data.temperature_int + (dht_data.temperature_dec / 10.0f);
            float humidity = dht_data.humidity_int + (dht_data.humidity_dec / 10.0f);
            printf("环境: %.1f°C  湿度: %.1f%%  |  ", temperature, humidity);
        } else {
            printf("环境: DHT11读取失败  |  ");
        }

        if (mpu_success) {
            // 检查摔倒检测状态
            fall_detection_state_t fall_state = fall_detection_get_state();
            if (fall_state == FALL_STATE_FALLEN) {
                printf("🚨 姿态异常: Roll:%.1f° Pitch:%.1f° Yaw:%.1f° [已摔倒！]",
                       angles.roll, angles.pitch, angles.yaw);
            } else if (fall_state == FALL_STATE_FALLING) {
                printf("⚠️ 姿态异常: Roll:%.1f° Pitch:%.1f° Yaw:%.1f° [自由落体]",
                       angles.roll, angles.pitch, angles.yaw);
            } else if (fall_state == FALL_STATE_SUSPECTED) {
                printf("⚠️ 姿态异常: Roll:%.1f° Pitch:%.1f° Yaw:%.1f° [疑似摔倒]",
                       angles.roll, angles.pitch, angles.yaw);
            } else {
                printf("姿态: Roll:%.1f° Pitch:%.1f° Yaw:%.1f°",
                       angles.roll, angles.pitch, angles.yaw);
            }

            // 调试：显示原始加速度计数据（每10次显示一次）
            static int debug_counter = 0;
            if (++debug_counter >= 10) {
                debug_counter = 0;
                printf("\n[调试] 加速度: X=%.2f Y=%.2f Z=%.2f g",
                       mpu_data.accel_x, mpu_data.accel_y, mpu_data.accel_z);
                printf(" | 陀螺仪: X=%.1f Y=%.1f Z=%.1f °/s",
                       mpu_data.gyro_x, mpu_data.gyro_y, mpu_data.gyro_z);
            }
        } else {
            if (mpu_error_count <= 1) {
                printf("姿态: MPU6050数据等待中...");
            } else {
                printf("姿态: MPU6050读取失败[%d]", mpu_error_count);
            }
        }

        // 显示MAX30102数据
        if (max_success && max_data.valid) {
            printf("  |  心率:%ldBPM 血氧:%.1f%%", (long)max_data.heart_rate, max_data.spo2);
        } else if (max_initialized) {
            printf("  |  MAX30102:采样中(%d/100)", max_sample_count);
        }

        // 显示烟雾传感器数据
        if (g_mq2_initialized) {
            const char *smoke_status = g_mq2_alarm_active ? "🚨" : "✅";
            printf("  |  烟雾:%s %.1f", smoke_status, g_mq2_data.smoke_ratio);
        }

        // 显示WebSocket连接状态
        if (websocket_is_connected()) {
            printf("  [WebSocket: ✓]\n");
        } else {
            printf("  [WebSocket: ✗]\n");
        }

        // 注意：摔倒检测和报警已在MPU6050任务中实时处理

        // 检查是否需要上传数据
        int64_t current_time = esp_timer_get_time();
        if (g_data_upload_enabled &&
            websocket_is_connected() &&
            (current_time - last_upload_time) >= (UPLOAD_INTERVAL_MS * 1000)) {

            last_upload_time = current_time;

            if (dht_success && mpu_success) {
                // 只发送温湿度数据（欧拉角只在摔倒时发送）
                printf("\n📤 上传数据到服务器...\n");
                esp_err_t upload_ret = websocket_send_dht11_data(&dht_data);

                if (upload_ret == ESP_OK) {
                    printf("✓ 数据上传成功\n");
                } else {
                    printf("✗ 数据上传失败\n");
                }

                // 发送MAX30102数据（如果有效）
                if (max_success && max_data.valid) {
                    esp_err_t max_ret = websocket_send_max30102_data(&max_data);
                    if (max_ret == ESP_OK) {
                        printf("✓ MAX30102数据上传成功\n\n");
                    } else {
                        printf("✗ MAX30102数据上传失败\n\n");
                    }
                } else {
                    printf("\n");
                }
            } else {
                // 传感器有故障，发送错误消息
                printf("\n⚠ 传感器故障，发送错误消息到服务器...\n");
                esp_err_t error_ret = websocket_send_sensor_error(!dht_success, !mpu_success);

                if (error_ret == ESP_OK) {
                    printf("✓ 错误消息发送成功\n\n");
                } else {
                    printf("✗ 错误消息发送失败\n\n");
                }
            }
        }

        // 不需要额外延时，因为MAX30102采样循环已经包含了5秒延时（50次×100ms）
        // vTaskDelay(SENSOR_READ_INTERVAL_MS / portTICK_PERIOD_MS);
    }

    // 清理（实际不会到达这里）
    printf("程序结束\n");
    dht11_deinit();
    mpu6050_deinit();
    max30102_deinit();
    websocket_client_stop();
    wifi_manager_disconnect();
    fflush(stdout);
    esp_restart();
}

/**
 * @brief MPU6050高频采样任务（用于摔倒检测）
 * 以100ms间隔持续采样，提供实时姿态数据
 */
void mpu6050_task(void *arg)
{
    mpu6050_calibration_t *calibration = (mpu6050_calibration_t *)arg;

    printf("🎯 MPU6050任务启动，采样频率: %d Hz\n", 1000 / MPU_SAMPLE_INTERVAL_MS);

    int64_t last_time = esp_timer_get_time();
    fall_event_t fall_event;

    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t sample_interval = pdMS_TO_TICKS(MPU_SAMPLE_INTERVAL_MS);

    while (1) {
        // 读取MPU6050数据
        mpu6050_data_t mpu_data_local;
        esp_err_t ret = mpu6050_read_data(&mpu_data_local);

        if (ret == ESP_OK) {
            // 应用校准
            if (calibration) {
                mpu6050_apply_calibration(&mpu_data_local, calibration);
            }

            // 调试：打印原始数据（仅前10次）
            static int debug_count = 0;
            if (debug_count < 10) {
                ESP_LOGI(TAG, "MPU6050原始数据[%d]: Accel(%.3f,%.3f,%.3f) Gyro(%.3f,%.3f,%.3f)",
                         debug_count,
                         mpu_data_local.accel_x, mpu_data_local.accel_y, mpu_data_local.accel_z,
                         mpu_data_local.gyro_x, mpu_data_local.gyro_y, mpu_data_local.gyro_z);
                debug_count++;
            }

            // 计算欧拉角
            int64_t current_time = esp_timer_get_time();
            float dt = (current_time - last_time) / 1000000.0f;
            last_time = current_time;

            euler_angles_t angles_local;

            // 使用互斥锁保护共享数据
            if (xSemaphoreTake(g_mpu_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                // 第一次运行时，先使用加速度计计算初始角度
                if (!g_mpu_data_valid) {
                    // 仅使用加速度计计算初始角度，不使用互补滤波
                    calculate_euler_angles(&mpu_data_local, &angles_local);
                    ESP_LOGI(TAG, "初始欧拉角: Roll=%.1f°, Pitch=%.1f°, Yaw=%.1f°",
                             angles_local.roll, angles_local.pitch, angles_local.yaw);
                } else {
                    // 使用上次的角度作为输入进行互补滤波
                    angles_local = g_euler_angles;
                    // 使用互补滤波更新角度
                    complementary_filter_update(&mpu_data_local, &angles_local, dt);
                }

                // 调试：打印计算出的角度（仅前10次）
                static int angle_debug_count = 0;
                if (angle_debug_count < 10) {
                    ESP_LOGI(TAG, "计算欧拉角[%d]: Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f° (dt=%.3f)",
                             angle_debug_count, angles_local.roll, angles_local.pitch, angles_local.yaw, dt);
                    angle_debug_count++;
                }

                // 保存到全局变量
                g_mpu_data = mpu_data_local;
                g_euler_angles = angles_local;
                g_mpu_data_valid = true;
                g_mpu_error_count = 0;

                // 简化运动检测分析
                if (g_motion_detection_initialized) {
                    // 保存加速度数据到缓冲区
                    g_accel_buffer[g_accel_buffer_index] = mpu_data_local.accel_x;
                    g_accel_buffer_index++;

                    // 计算缓冲区填充进度
                    static int last_progress = -1;
                    int progress = (g_accel_buffer_index * 100) / MOTION_BUFFER_SIZE;
                    if (progress != last_progress && progress < 100) {
                        last_progress = progress;
                        if (progress % 20 == 0) {
                            printf("[运动检测缓冲区] 收集进度: %d%% (%d/%d)\n", progress, g_accel_buffer_index, MOTION_BUFFER_SIZE);
                        }
                    }

                    // 检查是否收集到足够的数据
                    if (g_accel_buffer_index >= MOTION_BUFFER_SIZE) {
                        int64_t current_time = esp_timer_get_time();

                        // 每5秒进行一次简单的运动检测
                        if (current_time - g_last_motion_time > 5000000) {  // 5秒
                            g_last_motion_time = current_time;

                            // 简单计算加速度变化量
                            float avg_accel = 0;
                            for (int i = 0; i < MOTION_BUFFER_SIZE; i++) {
                                avg_accel += g_accel_buffer[i];
                            }
                            avg_accel /= MOTION_BUFFER_SIZE;

                            // 检测是否有明显运动
                            bool is_moving = false;
                            for (int i = 0; i < MOTION_BUFFER_SIZE; i++) {
                                if (fabs(g_accel_buffer[i] - avg_accel) > 0.02f) {
                                    is_moving = true;
                                    break;
                                }
                            }

                            printf("\n\n[运动检测完成]\n");
                            printf("┌─────────────────┐\n");
                            printf("│ 状态: %-13s│\n", is_moving ? "运动中" : "静止");
                            printf("└─────────────────┘\n");

                            // 重置缓冲区索引，开始下一轮采集
                            g_accel_buffer_index = 0;
                            last_progress = -1;
                        }
                    }
                }

                xSemaphoreGive(g_mpu_mutex);
            }

            // 摔倒检测（使用本地数据，不需要锁）
            bool fall_detected = fall_detection_update(&mpu_data_local, &angles_local);

            // 如果检测到摔倒，立即发送报警
            if (fall_detected && fall_detection_get_event(&fall_event)) {
                printf("\n🚨 [MPU任务] 检测到摔倒！立即发送报警...\n");
                printf("   姿态: Roll=%.1f° Pitch=%.1f° Yaw=%.1f°\n",
                       fall_event.roll, fall_event.pitch, fall_event.yaw);
                printf("   冲击: %.2f g\n", fall_event.accel_magnitude);

                esp_err_t fall_ret = websocket_send_fall_alert(
                    fall_event.roll, fall_event.pitch, fall_event.yaw,
                    fall_event.accel_magnitude, fall_event.timestamp
                );

                if (fall_ret == ESP_OK) {
                    printf("✓ 摔倒报警发送成功\n\n");
                } else {
                    printf("✗ 摔倒报警发送失败\n\n");
                }

                fall_detection_clear_event();
            }

            // 检查是否有恢复事件需要发送
            fall_recovery_event_t recovery_event;
            if (fall_detection_get_recovery_event(&recovery_event)) {
                printf("\n✅ [MPU任务] 检测到姿态恢复！发送恢复消息...\n");
                printf("   恢复姿态: Roll=%.1f° Pitch=%.1f° Yaw=%.1f°\n",
                       recovery_event.roll, recovery_event.pitch, recovery_event.yaw);

                esp_err_t recovery_ret = websocket_send_fall_recovered(
                    recovery_event.roll, recovery_event.pitch, recovery_event.yaw,
                    recovery_event.timestamp
                );

                if (recovery_ret == ESP_OK) {
                    printf("✓ 姿态恢复消息发送成功\n\n");
                } else {
                    printf("✗ 姿态恢复消息发送失败\n\n");
                }

                fall_detection_clear_recovery_event();
            }
        } else {
            // 读取失败
            if (xSemaphoreTake(g_mpu_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_mpu_data_valid = false;
                g_mpu_error_count++;
                xSemaphoreGive(g_mpu_mutex);
            }
        }

        // 精确控制采样率
        vTaskDelayUntil(&last_wake_time, sample_interval);
    }
}

/**
 * @brief MQ-2烟雾传感器监测任务
 * 以500ms间隔持续采样，检测烟雾浓度，在报警时立即发送消息
 */
void mq2_smoke_task(void *arg)
{
    printf("🔥 MQ-2烟雾传感器任务启动，采样频率: %d Hz\n", 1000 / MQ2_SAMPLE_INTERVAL_MS);

    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t sample_interval = pdMS_TO_TICKS(MQ2_SAMPLE_INTERVAL_MS);

    while (1) {
        if (g_mq2_initialized) {
            // 读取烟雾传感器数据
            esp_err_t ret = mq2_read_data(&g_mq2_data);

            if (ret == ESP_OK) {
                int64_t current_time = esp_timer_get_time() / 1000;

                // 检查是否触发报警
                bool alarm_triggered = mq2_is_alarm_triggered(current_time);

                if (alarm_triggered && (current_time - g_last_smoke_alarm_time > 5000)) { // 5秒冷却时间
                    printf("\n🚨 [烟雾任务] 检测到烟雾报警！立即发送报警...\n");
                    printf("   烟雾浓度: %.1f (阈值: %.1f)\n",
                           g_mq2_data.smoke_ratio, mq2_get_alarm_threshold());
                    printf("   烟雾等级: %s\n", mq2_get_level_description(g_mq2_data.level));
                    printf("   电压: %.3fV, ADC: %lu\n",
                           g_mq2_data.voltage, g_mq2_data.raw_adc);

                    // 发送烟雾报警消息到服务器
                    esp_err_t smoke_ret = websocket_send_smoke_alert(
                        g_mq2_data.smoke_ratio, g_mq2_data.level,
                        g_mq2_data.voltage, current_time);

                    if (smoke_ret == ESP_OK) {
                        printf("✓ 烟雾报警发送成功\n\n");
                    } else {
                        printf("✗ 烟雾报警发送失败\n\n");
                    }

                    g_last_smoke_alarm_time = current_time;
                    g_mq2_alarm_active = true;
                } else if (!alarm_triggered) {
                    // 报警状态复位
                    if (g_mq2_alarm_active) {
                        printf("🔥 [烟雾任务] 烟雾报警已解除\n");
                    }
                    g_mq2_alarm_active = false;
                }
            } else {
                printf("⚠ [烟雾任务] 烟雾传感器读取失败\n");
                g_mq2_alarm_active = false;
            }
        }

        // 精确控制采样率
        vTaskDelayUntil(&last_wake_time, sample_interval);
    }
}



/**
 * @brief MQ-2后台校准任务
 * 在系统启动后异步进行校准，不阻塞主启动流程
 */
void mq2_background_calibrate_task(void *arg)
{
    // 等待30秒让系统完全启动
    ESP_LOGI(TAG, "[MQ-2校准] 后台校准任务启动，30秒后开始校准...");
    vTaskDelay(pdMS_TO_TICKS(30000));

    // 预热5秒
    printf("\n========================================\n");
    printf("🔥 MQ-2烟雾传感器后台校准开始\n");
    printf("========================================\n");
    printf("预热中...\n");
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 执行校准
    esp_err_t ret = mq2_calibrate();
    if (ret == ESP_OK) {
        printf("✅ MQ-2后台校准完成\n");
    } else {
        printf("⚠ MQ-2后台校准失败，继续使用默认值\n");
    }

    // 任务完成后自动删除
    vTaskDelete(NULL);
}


