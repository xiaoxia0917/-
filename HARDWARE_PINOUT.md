# ESP32-S3 多传感器 IoT 监测系统 - 硬件引脚连接总结

## 📌 核心引脚配置

| 传感器 | 引脚类型 | ESP32-S3引脚 | I2C地址 | 电源 |
|--------|----------|--------------|---------|------|
| **DHT11温湿度** | 数字GPIO | GPIO2 | - | 3.3V |
| **MPU6050姿态** | I2C总线0 | GPIO8(SDA), GPIO9(SCL) | 0x68 | 3.3V |
| **MAX30102心率血氧** | I2C总线1+INT | GPIO6(SDA), GPIO7(SCL), GPIO10(INT) | 0x57 | 3.3V |
| **MQ-2烟雾** | ADC模拟 | GPIO3(ADC1_CH3) | - | 5V |
| **状态指示** | 数字GPIO | GPIO48(内置RGB LED) | - | 3.3V |

## 🔧 具体连接说明

### DHT11温湿度传感器
```
ESP32-S3 ←→ DHT11
GPIO2 ←→ 数据引脚(2)
3V3 ←→ VCC(1)
GND ←→ GND(3)
```

### MPU6050姿态传感器 (I2C总线0)
```
ESP32-S3 ←→ MPU6050
GPIO8 ←→ SDA
GPIO9 ←→ SCL
3V3 ←→ VCC
GND ←→ GND
```

### MAX30102心率血氧传感器 (I2C总线1)
```
ESP32-S3 ←→ MAX30102
GPIO6 ←→ SDA
GPIO7 ←→ SCL
GPIO10 ←→ INT (中断)
3V3 ←→ VIN
GND ←→ GND
```

### MQ-2烟雾传感器
```
ESP32-S3 ←→ MQ-2
GPIO3(ADC1_CH3) ←→ A0 (模拟输出)
5V ←→ VCC (必须5V供电)
GND ←→ GND
```

## ⚡ 电源配置要点

- **5V供电**: 仅MQ-2需要，使用外部5V电源适配器(建议1A)
- **3.3V供电**: DHT11、MPU6050、MAX30102使用ESP32-S3内部3.3V
- **总功耗**: 约340mA，建议使用5V/1A电源
- **滤波电容**: 每个传感器VCC-GND间并联0.1μF电容

## 📡 I2C总线配置

- **总线0**: 100kHz, GPIO8(SDA)/GPIO9(SCL), 连接MPU6050
- **总线1**: 400kHz, GPIO6(SDA)/GPIO7(SCL), 连接MAX30102
- **上拉电阻**: ESP32-S3内置，必要时外接4.7kΩ到3.3V

## ⚠️ 关键注意事项

1. **电平兼容**: 所有数字信号为3.3V，MQ-2需要5V供电
2. **引脚安全**: 避免使用STRAPPING引脚(GPIO0, GPIO46等)
3. **预热时间**: MQ-2传感器需要2-3分钟预热
4. **中断配置**: MAX30102的GPIO10配置为下降沿触发
5. **ADC配置**: MQ-2使用ADC1_CH3(GPIO3)，12位分辨率

## 🔍 代码对应关系

[main/sensor_websocket_main.c:45-60](main/sensor_websocket_main.c#L45-L60)

```c
#define DHT11_GPIO_PIN    GPIO_NUM_2   // 温湿度传感器
#define MPU_I2C_SDA_PIN   8           // 姿态传感器SDA
#define MPU_I2C_SCL_PIN   9           // 姿态传感器SCL
#define MAX_I2C_SDA_PIN   6           // 心率传感器SDA
#define MAX_I2C_SCL_PIN   7           // 心率传感器SCL
#define MAX_INT_PIN       GPIO_NUM_10 // 心率传感器中断
#define MQ2_ADC_CHANNEL   ADC_CHANNEL_3 // 烟雾传感器ADC
```

---
*基于代码分析的硬件连接总结*
*ESP-IDF v5.3.2*