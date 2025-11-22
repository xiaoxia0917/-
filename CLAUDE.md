# ESP32-S3 多传感器 IoT 监测系统

## 项目愿景

本项目是一个基于 ESP32-S3 的多传感器物联网监测系统，集成了温湿度、姿态、心率血氧、烟雾等多种传感器，通过 WebSocket 实现与服务器的实时双向通信。系统专注于健康监测和环境安全，可应用于老人看护、智能家居、工业安全等场景。

## 架构总览

### 技术栈
- **平台**: ESP32-S3 (双核 Xtensa LX7)
- **框架**: ESP-IDF v5.3.2
- **通信**: WiFi + WebSocket 双向通信
- **传感器**: DHT11, MPU6050, MAX30102, MQ-2
- **语言**: C (嵌入式) + Python (测试)

### 系统架构
```
┌─────────────────────────────────────────────────────────────┐
│                    ESP32-S3 主控单元                          │
├─────────────────────────────────────────────────────────────┤
│  传感器层    │  处理层   │  通信层    │  应用层                │
│  ┌─────────┐ │ ┌────────┐ │ ┌────────┐ │ ┌─────────────────┐  │
│  │ DHT11   │ │ │ 温度    │ │ │ WiFi   │ │ │ 传感器数据采集   │  │
│  │ MPU6050 │ │ │ 姿态    │ │ │ WebSocket│ │ │ 摔倒检测算法    │  │
│  │ MAX30102│ │ │ 心率    │ │ │ HTTP   │ │ │ 数据上传管理     │  │
│  │ MQ-2    │ │ │ 烟雾    │ │ │ 心跳   │ │ │ 命令处理        │  │
│  └─────────┘ │ └────────┘ │ └────────┘ │ └─────────────────┘  │
└─────────────────────────────────────────────────────────────┘
                              │
                              ▼
                    ┌─────────────────────┐
                    │    WebSocket 服务器   │
                    │  (tbhwyx.xyz:80)    │
                    └─────────────────────┘
```

## ✨ 模块结构图

```mermaid
graph TD
    A["(根) ESP32-S3 多传感器监测系统"] --> B["main"];

    B --> C["传感器驱动模块"];
    B --> D["通信模块"];
    B --> E["算法处理模块"];
    B --> F["系统配置模块"];

    C --> C1["dht11 - 温湿度传感器"];
    C --> C2["mpu6050 - 姿态传感器"];
    C --> C3["max30102 - 心率血氧传感器"];
    C --> C4["mq2_smoke_sensor - 烟雾传感器"];

    D --> D1["wifi_manager - WiFi管理"];
    D --> D2["websocket_client - WebSocket通信"];

    E --> E1["euler_angles - 欧拉角计算"];
    E --> E2["fall_detection - 摔倒检测"];
    E --> E3["dsp_algorithms - 数字信号处理"];
    E --> E4["esp_dsp_lib - ESP-DSP库封装"];

    F --> F1["network_config - 网络配置"];
    F --> F2["startup_config - 启动配置"];
    F --> F3["mpu6050_calibration - 传感器校准"];

    click C1 "./main/dht11/CLAUDE.md" "查看 DHT11 传感器文档"
    click C2 "./main/mpu6050/CLAUDE.md" "查看 MPU6050 传感器文档"
    click C3 "./main/max30102/CLAUDE.md" "查看 MAX30102 传感器文档"
    click C4 "./main/mq2_smoke_sensor/CLAUDE.md" "查看 MQ-2 传感器文档"
    click D1 "./main/wifi_manager/CLAUDE.md" "查看 WiFi 管理文档"
    click D2 "./main/websocket_client/CLAUDE.md" "查看 WebSocket 客户端文档"
    click E1 "./main/euler_angles/CLAUDE.md" "查看欧拉角计算文档"
    click E2 "./main/fall_detection/CLAUDE.md" "查看摔倒检测文档"
    click E3 "./main/dsp_algorithms/CLAUDE.md" "查看 DSP 算法文档"
    click F1 "./main/network_config/CLAUDE.md" "查看网络配置文档"
```

## 模块索引

| 模块路径 | 主要功能 | 关键文件 | 语言 |
|---------|----------|----------|------|
| `main/` | 核心应用和传感器集成 | `sensor_websocket_main.c` | C |
| `main/sensors/` | 传感器驱动层 | `dht11.c`, `mpu6050.c`, `max30102.c` | C |
| `main/communication/` | 网络通信层 | `wifi_manager.c`, `websocket_client.c` | C |
| `main/algorithms/` | 数据处理算法 | `fall_detection.c`, `dsp_algorithms.c` | C |
| `main/config/` | 系统配置管理 | `network_config.h`, `startup_config.h` | C |
| `managed_components/` | 第三方组件 | ESP-DSP, WebSocket客户端 | C |
| `test/` | 测试代码 | `pytest_hello_world.py` | Python |

## 运行与开发

### 硬件要求
- ESP32-S3 开发板
- DHT11 温湿度传感器 (GPIO2)
- MPU6050 姿态传感器 (I2C: SDA-GPIO8, SCL-GPIO9)
- MAX30102 心率血氧传感器 (I2C)
- MQ-2 烟雾传感器 (ADC)
- 3.3V 电源供应

### 编译和烧录
```bash
# 配置目标芯片
idf.py set-target esp32s3

# 清理构建
idf.py clean

# 编译项目
idf.py build

# 烧录到开发板
idf.py -p <COM_PORT> flash

# 监控输出
idf.py -p <COM_PORT> monitor
```

### 网络配置
编辑 `main/network_config.h`:
```c
#define WIFI_SSID               "your_wifi_ssid"
#define WIFI_PASSWORD           "your_wifi_password"
#define WEBSOCKET_SERVER_URI    "ws://your-server.com:80"
#define WEBSOCKET_DEVICE_ID     "your-device-id"
```

## 测试策略

### 单元测试
- **Python 测试**: 使用 `pytest_hello_world.py` 进行集成测试
- **传感器测试**: 每个传感器驱动都有对应的测试用例
- **通信测试**: WebSocket 连接和数据传输测试

### 系统测试
- **硬件在环测试**: 真实传感器环境下的功能验证
- **网络连通性测试**: WiFi 连接稳定性和重连机制
- **性能测试**: 内存使用、CPU 占用、功耗监测

## 编码规范

### C 代码规范
- 遵循 ESP-IDF 编码风格
- 使用 Doxygen 格式注释
- 错误处理统一使用 `esp_err_t` 类型
- 内存管理严格遵循 FreeRTOS 规范

### 文件命名规范
- 头文件使用 `.h` 后缀
- 源文件使用 `.c` 后缀
- 配置文件使用 `_config.h` 后缀
- 测试文件使用 `test_` 前缀

## AI 使用指引

### 代码生成建议
- 优先使用现有的传感器驱动接口
- 遵循 ESP-IDF 组件化架构
- 新增传感器需实现标准化的初始化、读取、错误处理接口
- 算法实现应考虑实时性和内存限制

### 调试和分析
- 使用 `ESP_LOG*` 宏进行日志输出
- 关注 FreeRTOS 堆内存使用情况
- 监控 I2C 通信稳定性
- 检查 WebSocket 连接状态和心跳机制

### 性能优化
- 传感器读取频率应根据实际需求调整
- 使用 DMA 和中断减少 CPU 占用
- 算法实现考虑使用 ESP-DSP 硬件加速
- 合理设置任务优先级和栈大小

## 变更记录 (Changelog)

### 2025-11-05 21:28:48
- 初始化项目 AI 上下文文档
- 完成项目架构分析和模块识别
- 生成根级 CLAUDE.md 和模块结构图
- 建立传感器驱动、通信协议、算法处理的文档框架

---

*本文档由 AI 自动生成和维护，项目版本: ESP-IDF v5.3.2*