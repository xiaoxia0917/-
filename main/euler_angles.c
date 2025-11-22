#include "euler_angles.h"
#include <math.h>

#define DT 0.01f
#define ALPHA 0.98f

void calculate_euler_angles(const mpu6050_data_t *sensor_data, euler_angles_t *angles) {
    float accel_x = sensor_data->accel_x;
    float accel_y = sensor_data->accel_y;
    float accel_z = sensor_data->accel_z;

    angles->pitch = atan2f(accel_y, sqrtf(accel_x * accel_x + accel_z * accel_z)) * 180.0f / M_PI;
    angles->roll = atan2f(-accel_x, accel_z) * 180.0f / M_PI;
    angles->yaw = 0.0f;
}

void complementary_filter_update(const mpu6050_data_t *sensor_data, euler_angles_t *angles, float dt) {
    float accel_x = sensor_data->accel_x;
    float accel_y = sensor_data->accel_y;
    float accel_z = sensor_data->accel_z;

    float gyro_x = sensor_data->gyro_x;
    float gyro_y = sensor_data->gyro_y;
    float gyro_z = sensor_data->gyro_z;

    float accel_pitch = atan2f(accel_y, sqrtf(accel_x * accel_x + accel_z * accel_z)) * 180.0f / M_PI;
    float accel_roll = atan2f(-accel_x, accel_z) * 180.0f / M_PI;

    angles->roll = ALPHA * (angles->roll + gyro_x * dt) + (1.0f - ALPHA) * accel_roll;
    angles->pitch = ALPHA * (angles->pitch + gyro_y * dt) + (1.0f - ALPHA) * accel_pitch;
    angles->yaw += gyro_z * dt;

    if (angles->roll > 180.0f) angles->roll -= 360.0f;
    if (angles->roll < -180.0f) angles->roll += 360.0f;
    if (angles->pitch > 180.0f) angles->pitch -= 360.0f;
    if (angles->pitch < -180.0f) angles->pitch += 360.0f;
    if (angles->yaw > 180.0f) angles->yaw -= 360.0f;
    if (angles->yaw < -180.0f) angles->yaw += 360.0f;
}