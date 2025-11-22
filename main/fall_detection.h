#ifndef FALL_DETECTION_H
#define FALL_DETECTION_H

#include "mpu6050.h"
#include "euler_angles.h"
#include <stdbool.h>

/**
 * @brief 摔倒检测配置参数
 */
typedef struct {
    float angle_threshold;          // 角度阈值（度）- 姿态偏离超过此角度视为摔倒
    float accel_threshold;          // 加速度阈值（g）- 冲击力超过此值视为摔倒
    float accel_freefall_threshold; // 自由落体阈值（g）- 加速度低于此值视为自由落体
    uint32_t stable_time_ms;        // 稳定时间（毫秒）- 异常姿态持续超过此时间才判定为摔倒
    uint32_t cooldown_time_ms;      // 冷却时间（毫秒）- 摔倒报警后的冷却期，避免重复报警
} fall_detection_config_t;

/**
 * @brief 摔倒检测状态
 */
typedef enum {
    FALL_STATE_NORMAL = 0,      // 正常状态
    FALL_STATE_SUSPECTED,       // 疑似摔倒（检测到异常但未确认）
    FALL_STATE_FALLING,         // 正在摔倒（自由落体）
    FALL_STATE_FALLEN           // 已摔倒（确认摔倒）
} fall_detection_state_t;

/**
 * @brief 摔倒事件数据
 */
typedef struct {
    fall_detection_state_t state;   // 当前状态
    float roll;                     // 摔倒时的Roll角度
    float pitch;                    // 摔倒时的Pitch角度
    float yaw;                      // 摔倒时的Yaw角度
    float accel_magnitude;          // 摔倒时的加速度幅值
    int64_t timestamp;              // 摔倒时间戳（微秒）
} fall_event_t;

/**
 * @brief 初始化摔倒检测
 * @param config 配置参数，NULL则使用默认配置
 */
void fall_detection_init(const fall_detection_config_t *config);

/**
 * @brief 更新摔倒检测（每次读取传感器后调用）
 * @param mpu_data MPU6050数据
 * @param angles 欧拉角数据
 * @return true 检测到摔倒, false 正常
 */
bool fall_detection_update(const mpu6050_data_t *mpu_data, const euler_angles_t *angles);

/**
 * @brief 获取最近的摔倒事件
 * @param event 摔倒事件数据
 * @return true 有摔倒事件, false 无
 */
bool fall_detection_get_event(fall_event_t *event);

/**
 * @brief 清除摔倒事件（已处理后调用）
 */
void fall_detection_clear_event(void);

/**
 * @brief 获取当前检测状态
 * @return 当前状态
 */
fall_detection_state_t fall_detection_get_state(void);

/**
 * @brief 摔倒恢复事件数据
 */
typedef struct {
    float roll;                    // Roll角度
    float pitch;                   // Pitch角度
    float yaw;                     // Yaw角度
    int64_t timestamp;             // 恢复时间戳
} fall_recovery_event_t;

/**
 * @brief 重置摔倒检测
 */
void fall_detection_reset(void);

/**
 * @brief 获取恢复事件
 * @param event 输出参数，存储恢复事件数据
 * @return true 有恢复事件，false 无恢复事件
 */
bool fall_detection_get_recovery_event(fall_recovery_event_t *event);

/**
 * @brief 清除恢复事件（已处理后调用）
 */
void fall_detection_clear_recovery_event(void);

#endif // FALL_DETECTION_H
