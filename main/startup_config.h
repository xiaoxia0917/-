/**
 * @file startup_config.h
 * @brief 系统启动配置选项
 *
 * 用于控制系统启动行为，平衡启动速度和功能完整性
 */

#ifndef STARTUP_CONFIG_H
#define STARTUP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

// 启动优化配置宏
#define ENABLE_FAST_STARTUP          1    // 启用快速启动模式
#define SKIP_MPU6050_RESET          1    // 跳过MPU6050复位以加快启动
#define REDUCE_LOG_LEVEL           1    // 减少启动日志输出
#define SKIP_INTERACTIVE_CALIBRATION 1  // 跳过交互式校准

// 快速启动模式下的延时配置（毫秒）
#define FAST_STARTUP_I2C_DELAY       5   // I2C稳定延时
#define FAST_STARTUP_WAKE_DELAY      5   // MPU6050唤醒延时
#define FAST_STARTUP_RESET_DELAY     0   // 复位延时（0=跳过复位）

// 后台校准配置
#define ENABLE_BACKGROUND_CALIBRATION 1  // 启用后台自动校准
#define CALIBRATION_DELAY_MS        3000 // 校准延迟时间（启动后3秒开始）
#define CALIBRATION_SAMPLES         100  // 后台校准样本数
#define SAVE_CALIBRATION_TO_NVS     1    // 保存校准值到NVS

// 快速校准配置
#define QUICK_CALIBRATION_SAMPLES   20   // 快速校准样本数
#define FORCE_RECALIBRATION_ON_ERROR 1   // 数据异常时强制重新校准

#ifdef __cplusplus
}
#endif

#endif // STARTUP_CONFIG_H