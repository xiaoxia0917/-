| Supported Targets | ESP32 | ESP32-C2 | ESP32-C3 | ESP32-C6 | ESP32-H2 | ESP32-P4 | ESP32-S2 | ESP32-S3 | Linux |
| ----------------- | ----- | -------- | -------- | -------- | -------- | -------- | -------- | -------- | ----- |

# ESP32-S3 DHT11 ThingSpeak 温湿度监测项目

使用 ESP32-S3 和 DHT11 传感器实现环境温湿度监测，并通过 ThingSpeak 平台实时上传数据。

## 功能特性

- 实时温湿度监测
- 自动重试机制（最多3次）
- WiFi 自动连接和重连
- ThingSpeak 云端数据上传
- 传感器通信状态监控
- 系统资源状态显示
- 中文界面输出

## 硬件连接

### DHT11 引脚连接
- **DHT11 VCC** → ESP32-S3 **3.3V**
- **DHT11 GND** → ESP32-S3 **GND**
- **DHT11 DATA** → ESP32-S3 **GPIO4**

> **注意**：DHT11 的数据引脚需要连接一个 4.7kΩ-10kΩ 的上拉电阻到 3.3V

## 软件要求

- ESP-IDF v5.3.2
- ESP32-S3 开发板
- DHT11 温湿度传感器模块
- WiFi 网络连接

## 编译和烧录

1. **配置WiFi设置**：
   编辑 `main/cloud_config.h` 文件，修改以下参数：
   ```c
   #define WIFI_SSID               "your_wifi_ssid"        // 您的WiFi名称
   #define WIFI_PASSWORD           "your_wifi_password"    // 您的WiFi密码
   ```
   > **注意**：ThingSpeak API密钥已配置为 `B1VK9VBB9KH0UYRA`

2. 清理构建目录：
```bash
idf.py clean
```

3. 配置目标芯片：
```bash
idf.py set-target esp32s3
```

4. 编译项目：
```bash
idf.py build
```

5. 烧录到开发板（替换 COM9 为实际串口号）：
```bash
idf.py -p COM9 flash
```

6. 监控串口输出：
```bash
idf.py -p COM9 monitor
```

## 项目结构

```
hello_world/
├── CMakeLists.txt              # 项目构建配置
├── README.md                   # 项目说明文档
├── sdkconfig                   # 芯片配置文件
├── main/                       # 源代码目录
│   ├── CMakeLists.txt          # 组件构建配置
│   ├── hello_world_main.c      # 主程序
│   ├── dht11.h                 # DHT11 驱动头文件
│   ├── dht11.c                 # DHT11 驱动实现
│   ├── cloud_config.h          # ThingSpeak配置文件
│   ├── wifi_manager.h          # WiFi管理头文件
│   ├── wifi_manager.c          # WiFi管理实现
│   ├── cloud_client.h          # ThingSpeak客户端头文件
│   └── cloud_client.c          # ThingSpeak客户端实现
├── .vscode/                    # VS Code 配置
└── build/                      # 构建输出目录
```

## 核心文件说明

### dht11.h / dht11.c
- DHT11 传感器驱动程序
- 实现单总线通信协议
- 包含错误检测和校验机制
- 支持温度、湿度数据读取

### wifi_manager.h / wifi_manager.c
- WiFi 连接管理
- 自动重连机制
- 连接状态监控
- 事件处理

### cloud_client.h / cloud_client.c
- ThingSpeak 客户端
- HTTP POST 数据上传
- 错误处理和重试机制
- 数据格式化

### cloud_config.h
- ThingSpeak 配置
- WiFi 设置
- 上传间隔配置
- API 密钥管理

### hello_world_main.c
- 主程序入口
- 系统初始化
- 温湿度监测循环
- ThingSpeak 数据上传
- 数据显示和错误处理

## 配置参数

- **传感器引脚**：GPIO4（可在代码中修改 `DHT11_GPIO_PIN`）
- **读取间隔**：2秒（可在代码中修改 `READ_INTERVAL_MS`）
- **最大重试次数**：3次（可在代码中修改 `MAX_RETRIES`）
- **云端上传间隔**：30秒（可在代码中修改 `CLOUD_UPLOAD_INTERVAL`）
- **ThingSpeak API密钥**：B1VK9VBB9KH0UYRA

## ThingSpeak 配置

您的 ThingSpeak Channel 配置：
- **Field 1**：温度数据
- **Field 2**：湿度数据
- **API密钥**：B1VK9VBB9KH0UYRA

您可以在 [ThingSpeak](https://thingspeak.com/) 查看实时数据和图表。

## 输出示例

```
ESP32-S3 DHT11 温湿度传感器启动
芯片型号: esp32s3, CPU核心数: 2, 特性: WiFi/BLE, 硅片版本: v1.0
最小空闲堆内存: 271232 字节
初始化 WiFi...
连接到 WiFi: YourWiFiName
初始化 ThingSpeak 客户端...
初始化 DHT11 传感器 (GPIO 4)...
开始温湿度监测...
----------------------------------------
温度: 25.0°C, 湿度: 60.0% | 堆内存: 271232 字节
下次上传: 28 秒后
----------------------------------------
温度: 25.1°C, 湿度: 60.2% | 堆内存: 271232 字节
下次上传: 26 秒后
----------------------------------------
上传数据到 ThingSpeak...
数据上传成功
温度: 25.2°C, 湿度: 60.1% | 堆内存: 271232 字节
下次上传: 30 秒后
----------------------------------------
```

## 故障排除

### 常见问题

1. **传感器读取失败**
   - 检查硬件连接是否正确
   - 确认上拉电阻已连接
   - 验证传感器供电是否正常

2. **WiFi 连接失败**
   - 检查 WiFi 名称和密码是否正确
   - 确认 WiFi 信号强度
   - 验证路由器正常工作

3. **云端上传失败**
   - 检查网络连接是否正常
   - 验证 API 密钥是否正确
   - 确认 ThingSpeak 服务器状态

4. **通信超时**
   - 减少读取间隔时间
   - 检查传感器连接线长度（建议小于20cm）
   - 确认GPIO引脚配置正确

### 调试技巧

- 使用 `idf.py monitor` 查看详细日志
- 检查 `sdkconfig` 中的日志级别设置
- 验证GPIO引脚功能是否正常
- 在 ThingSpeak 网站查看数据接收状态

## 技术支持

* ESP32 技术论坛：[esp32.com](https://esp32.com/)
* ESP-IDF 文档：[官方文档](https://docs.espressif.com/projects/esp-idf/en/latest/)
* ThingSpeak 文档：[ThingSpeak 支持](https://www.mathworks.com/help/thingspeak/)
* 问题反馈：[GitHub Issues](https://github.com/espressif/esp-idf/issues)

## 开发者信息

本项目基于 ESP-IDF v5.3.2 开发，适用于 ESP32-S3 系列开发板，集成了 ThingSpeak IoT 平台。