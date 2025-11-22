[根目录](../../CLAUDE.md) > [main](../) > **main**

# Main 模块 - 核心应用与传感器集成

## 模块职责

Main 模块是整个 ESP32-S3 多传感器监测系统的核心，负责：
- 系统初始化和配置管理
- 多传感器数据的协调采集
- WebSocket 双向通信的实现
- 摔倒检测和健康监测算法
- 实时数据处理和上传管理

## 入口与启动

### 主程序入口
- **文件**: `sensor_websocket_main.c`
- **函数**: `app_main()`
- **启动流程**:
  1. 系统硬件初始化
  2. NVS 和 WiFi 初始化
  3. 传感器初始化序列
  4. WebSocket 连接建立
  5. 任务调度和事件循环

### 启动配置
- **配置文件**: `startup_config.h`
- **快速启动**: 跳过部分初始化以加快启动速度
- **后台校准**: 传感器校准延迟到后台执行
- **错误恢复**: 启动失败时的自动重试机制

## 对外接口

### 传感器接口
```c
// DHT11 温湿度传感器
esp_err_t dht11_read_data(dht11_data_t *data);

// MPU6050 姿态传感器
esp_err_t mpu6050_read_raw_data(mpu6050_raw_data_t *raw_data);

// MAX30102 心率血氧传感器
esp_err_t max30102_read_heart_rate(uint32_t *heart_rate, uint32_t *spo2);

// MQ-2 烟雾传感器
esp_err_t mq2_read_smoke_level(float *smoke_level);
```

### 通信接口
```c
// WebSocket 客户端
esp_err_t websocket_client_start(const char *uri, const char *device_id);
esp_err_t websocket_send_sensor_data(const char *json_data);

// WiFi 管理
esp_err_t wifi_manager_init(const char *ssid, const char *password);
wifi_status_t wifi_manager_get_status(void);
```

### 算法接口
```c
// 摔倒检测
fall_detection_state_t fall_detection_update(mpu6050_data_t *sensor_data);

// 欧拉角计算
esp_err_t euler_angles_compute(mpu6050_raw_data_t *raw, euler_angles_t *angles);
```

## 关键依赖与配置

### 硬件依赖
- **ESP-IDF**: v5.3.2
- **FreeRTOS**: 任务调度和内存管理
- **WiFi 驱动**: 无线网络连接
- **I2C 驱动**: MPU6050 和 MAX30102 通信
- **GPIO 驱动**: DHT11 和数字传感器
- **ADC 驱动**: MQ-2 模拟传感器

### 软件组件
- **cJSON**: JSON 数据格式化
- **esp_websocket_client**: WebSocket 通信
- **esp_timer**: 高精度定时器
- **nvs_flash**: 非易失性存储

### 配置文件
- **`network_config.h`**: WiFi 和 WebSocket 服务器配置
- **`startup_config.h`**: 系统启动行为配置
- **`idf_component.yml`**: 第三方组件依赖

## 数据模型

### 传感器数据结构
```c
// 综合传感器数据包
typedef struct {
    dht11_data_t temperature_humidity;    // 温湿度数据
    mpu6050_data_t motion;                // 运动数据
    max30102_data_t vital_signs;          // 生命体征数据
    mq2_data_t environment;               // 环境数据
    uint64_t timestamp;                   // 时间戳
} sensor_data_packet_t;
```

### WebSocket 消息格式
```json
{
    "device_id": "xiaozhi-esp32",
    "timestamp": 1730842128000,
    "data": {
        "temperature": 25.5,
        "humidity": 60.2,
        "heart_rate": 72,
        "spo2": 98,
        "acceleration": {"x": 0.1, "y": 0.2, "z": 9.8},
        "orientation": {"roll": 0.5, "pitch": 1.2, "yaw": 180.0},
        "smoke_level": 0.05
    },
    "events": ["fall_detected"]
}
```

## 测试与质量

### 测试策略
- **单元测试**: 每个传感器驱动的独立测试
- **集成测试**: 多传感器协同工作测试
- **系统测试**: 完整的端到端功能测试
- **性能测试**: 内存、CPU、功耗监测

### 错误处理
- **传感器故障**: 自动重试和降级处理
- **网络中断**: 自动重连和数据缓存
- **内存不足**: 任务监控和资源清理
- **硬件异常**: 看门狗和系统重启

### 日志系统
```c
// 日志级别配置
ESP_LOGI(TAG, "系统启动完成");
ESP_LOGW(TAG, "传感器读取失败，正在重试");
ESP_LOGE(TAG, "WebSocket 连接断开");
```

## 常见问题 (FAQ)

### Q: 传感器初始化失败怎么办？
A: 检查硬件连接，确认 I2C 地址和 GPIO 配置，查看启动日志中的错误信息。

### Q: WiFi 连接不稳定如何解决？
A: 检查 WiFi 信号强度，确认 SSID 和密码正确，启用自动重连机制。

### Q: 数据上传频率如何调整？
A: 修改 `network_config.h` 中的 `UPLOAD_INTERVAL_MS` 宏定义。

### Q: 如何添加新的传感器？
A: 参考现有传感器驱动结构，实现标准化的初始化、读取、错误处理接口。

## 相关文件清单

### 核心文件
- `sensor_websocket_main.c` - 主程序入口和任务调度
- `wifi_manager.h/c` - WiFi 连接管理
- `websocket_client.h/c` - WebSocket 通信实现

### 传感器驱动
- `dht11.h/c` - DHT11 温湿度传感器驱动
- `mpu6050.h/c` - MPU6050 姿态传感器驱动
- `max30102.h/c` - MAX30102 心率血氧传感器驱动
- `mq2_smoke_sensor.h/c` - MQ-2 烟雾传感器驱动

### 算法处理
- `fall_detection.h/c` - 摔倒检测算法
- `euler_angles.h/c` - 欧拉角计算
- `dsp_algorithms.h/c` - 数字信号处理算法
- `esp_dsp_lib.h/c` - ESP-DSP 库封装

### 配置管理
- `network_config.h` - 网络配置
- `startup_config.h` - 启动配置
- `mpu6050_calibration.h/c` - 传感器校准

### 构建配置
- `CMakeLists.txt` - 组件构建配置
- `idf_component.yml` - 第三方依赖管理

## 变更记录 (Changelog)

### 2025-11-05 21:28:48
- 创建 main 模块 CLAUDE.md 文档
- 完成核心功能和接口的详细描述
- 建立数据模型和错误处理框架
- 配置测试策略和常见问题解答

---

*本文档由 AI 自动生成和维护，最后更新: 2025-11-05 21:28:48*