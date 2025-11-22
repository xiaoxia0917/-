#include "fall_detection.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>
#include <string.h>
#include <sys/time.h>

// 外部函数声明
extern int64_t get_current_timestamp_ms(void);

static const char *TAG = "FALL_DETECT";

// 默认配置
static const fall_detection_config_t default_config = {
    .angle_threshold = 60.0f,           // Roll或Pitch超过60度视为异常
    .accel_threshold = 3.0f,            // 冲击力超过3g视为摔倒冲击
    .accel_freefall_threshold = 0.5f,   // 加速度低于0.5g视为自由落体
    .stable_time_ms = 500,              // 异常姿态持续500ms才确认摔倒
    .cooldown_time_ms = 10000           // 摔倒后10秒内不再检测，避免重复报警
};

// 全局状态
static fall_detection_config_t g_config;
static fall_detection_state_t g_state = FALL_STATE_NORMAL;
static fall_event_t g_event = {0};
static bool g_event_pending = false;
static fall_recovery_event_t g_recovery_event = {0};
static bool g_recovery_event_pending = false;
static int64_t g_abnormal_start_time = 0;
static int64_t g_last_fall_time = 0;

void fall_detection_init(const fall_detection_config_t *config)
{
    if (config) {
        g_config = *config;
    } else {
        g_config = default_config;
    }

    g_state = FALL_STATE_NORMAL;
    g_event_pending = false;
    g_recovery_event_pending = false;
    g_abnormal_start_time = 0;
    g_last_fall_time = 0;

    ESP_LOGI(TAG, "摔倒检测已初始化");
    ESP_LOGI(TAG, "角度阈值: %.1f°, 加速度阈值: %.1fg, 自由落体阈值: %.1fg",
             g_config.angle_threshold, g_config.accel_threshold, g_config.accel_freefall_threshold);
    ESP_LOGI(TAG, "稳定时间: %ldms, 冷却时间: %ldms",
             (long)g_config.stable_time_ms, (long)g_config.cooldown_time_ms);
}

bool fall_detection_update(const mpu6050_data_t *mpu_data, const euler_angles_t *angles)
{
    if (!mpu_data || !angles) {
        return false;
    }

    int64_t current_time = esp_timer_get_time();

    // 冷却期内不检测
    if ((current_time - g_last_fall_time) < (g_config.cooldown_time_ms * 1000)) {
        return false;
    }

    // 计算加速度幅值（总加速度）
    float accel_magnitude = sqrtf(
        mpu_data->accel_x * mpu_data->accel_x +
        mpu_data->accel_y * mpu_data->accel_y +
        mpu_data->accel_z * mpu_data->accel_z
    );

    // 计算姿态偏离程度（以直立为基准）
    float roll_abs = fabsf(angles->roll);
    float pitch_abs = fabsf(angles->pitch);

    bool angle_abnormal = (roll_abs > g_config.angle_threshold) ||
                         (pitch_abs > g_config.angle_threshold);
    bool high_impact = (accel_magnitude > g_config.accel_threshold);
    bool freefall = (accel_magnitude < g_config.accel_freefall_threshold);

    switch (g_state) {
        case FALL_STATE_NORMAL:
            // 检测自由落体或大冲击
            if (freefall) {
                ESP_LOGW(TAG, "⚠️ 检测到自由落体 (%.2fg)", accel_magnitude);
                g_state = FALL_STATE_FALLING;
                g_abnormal_start_time = current_time;
            } else if (high_impact) {
                ESP_LOGW(TAG, "⚠️ 检测到强烈冲击 (%.2fg)", accel_magnitude);
                g_state = FALL_STATE_SUSPECTED;
                g_abnormal_start_time = current_time;
            } else if (angle_abnormal) {
                ESP_LOGW(TAG, "⚠️ 检测到异常姿态 (Roll:%.1f° Pitch:%.1f°)",
                         angles->roll, angles->pitch);
                g_state = FALL_STATE_SUSPECTED;
                g_abnormal_start_time = current_time;
            }
            break;

        case FALL_STATE_SUSPECTED:
            // 疑似摔倒状态
            if (!angle_abnormal && !high_impact) {
                // 恢复正常
                ESP_LOGI(TAG, "✓ 姿态已恢复正常");
                g_state = FALL_STATE_NORMAL;
                g_abnormal_start_time = 0;
            } else {
                // 检查是否持续异常
                int64_t duration = (current_time - g_abnormal_start_time) / 1000; // 转换为ms
                if (duration >= g_config.stable_time_ms) {
                    // 确认摔倒
                    ESP_LOGE(TAG, "🚨 摔倒确认！ Roll:%.1f° Pitch:%.1f° Accel:%.2fg",
                             angles->roll, angles->pitch, accel_magnitude);
                    g_state = FALL_STATE_FALLEN;

                    // 记录摔倒事件
                    g_event.state = FALL_STATE_FALLEN;
                    g_event.roll = angles->roll;
                    g_event.pitch = angles->pitch;
                    g_event.yaw = angles->yaw;
                    g_event.accel_magnitude = accel_magnitude;
                    g_event.timestamp = get_current_timestamp_ms();  // 使用真实时间戳
                    g_event_pending = true;
                    g_last_fall_time = current_time;

                    return true; // 返回true表示检测到摔倒
                }
            }
            break;

        case FALL_STATE_FALLING:
            // 自由落体后检测着地冲击
            if (high_impact || angle_abnormal) {
                ESP_LOGE(TAG, "🚨 摔倒确认！(自由落体后着地) Accel:%.2fg", accel_magnitude);
                g_state = FALL_STATE_FALLEN;

                // 记录摔倒事件
                g_event.state = FALL_STATE_FALLEN;
                g_event.roll = angles->roll;
                g_event.pitch = angles->pitch;
                g_event.yaw = angles->yaw;
                g_event.accel_magnitude = accel_magnitude;
                g_event.timestamp = get_current_timestamp_ms();  // 使用真实时间戳
                g_event_pending = true;
                g_last_fall_time = current_time;

                return true;
            }

            // 自由落体超过1秒未着地，恢复正常（可能是误判）
            int64_t freefall_duration = (current_time - g_abnormal_start_time) / 1000;
            if (freefall_duration > 1000) {
                ESP_LOGW(TAG, "自由落体超时，恢复正常检测");
                g_state = FALL_STATE_NORMAL;
                g_abnormal_start_time = 0;
            }
            break;

        case FALL_STATE_FALLEN:
            // 已摔倒状态，但仍需要检测是否恢复正常姿态
            if (!angle_abnormal && !high_impact) {
                // 姿态恢复正常，生成恢复事件并切换回正常状态
                ESP_LOGI(TAG, "✓ 姿态已恢复正常（等待冷却期结束）");

                // 生成恢复事件
                g_recovery_event.roll = angles->roll;
                g_recovery_event.pitch = angles->pitch;
                g_recovery_event.yaw = angles->yaw;
                g_recovery_event.timestamp = esp_timer_get_time();
                g_recovery_event_pending = true;

                g_state = FALL_STATE_NORMAL;
                g_abnormal_start_time = 0;
            }
            // 否则保持在已摔倒状态
            break;
    }

    return false;
}

bool fall_detection_get_event(fall_event_t *event)
{
    if (!event || !g_event_pending) {
        return false;
    }

    *event = g_event;
    return true;
}

void fall_detection_clear_event(void)
{
    g_event_pending = false;
    memset(&g_event, 0, sizeof(fall_event_t));
}

fall_detection_state_t fall_detection_get_state(void)
{
    return g_state;
}

void fall_detection_reset(void)
{
    ESP_LOGI(TAG, "重置摔倒检测");
    g_state = FALL_STATE_NORMAL;
    g_event_pending = false;
    g_recovery_event_pending = false;
    g_abnormal_start_time = 0;
    // 注意：不重置 g_last_fall_time，保持冷却期
}

bool fall_detection_get_recovery_event(fall_recovery_event_t *event)
{
    if (!event || !g_recovery_event_pending) {
        return false;
    }

    *event = g_recovery_event;
    return true;
}

void fall_detection_clear_recovery_event(void)
{
    g_recovery_event_pending = false;
    memset(&g_recovery_event, 0, sizeof(g_recovery_event));
}
