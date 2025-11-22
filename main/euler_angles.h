#ifndef EULER_ANGLES_H
#define EULER_ANGLES_H

#include "mpu6050.h"
#include <math.h>

typedef struct {
    float roll;
    float pitch;
    float yaw;
} euler_angles_t;

void calculate_euler_angles(const mpu6050_data_t *sensor_data, euler_angles_t *angles);
void complementary_filter_update(const mpu6050_data_t *sensor_data, euler_angles_t *angles, float dt);

#endif