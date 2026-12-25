#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include<math.h>

#define MPU6050_ADDR (0x68 << 1)
#define M_PI 3.14159265358979323846


typedef struct
{
    float raw_accel_x;
    float raw_accel_y;
    float raw_accel_z;

    float raw_gyro_x;
    float raw_gyro_y;
    float raw_gyro_z;

} MPU6050_raw_data;

typedef struct
{
    float roll;
    float pitch;
    float yaw;

} MPU6050_angle_data;


HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);

void MPU6050_Read(
    I2C_HandleTypeDef *hi2c,
    MPU6050_raw_data *data
);

void MPU6050_read_angle(I2C_HandleTypeDef *hi2c,MPU6050_angle_data *data,MPU6050_raw_data *raw_data );

#endif