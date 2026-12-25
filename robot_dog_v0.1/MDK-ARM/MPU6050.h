#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define MPU6050_ADDR        (0x68 << 1)

#define MPU6050_ACCEL_XOUT  0x3B
#define MPU6050_PWR_MGMT_1  0x6B
#define MPU6050_CONFIG      0x1A
#define MPU6050_GYRO_CONFIG 0x1B
#define MPU6050_ACCEL_CONFIG 0x1C

#define MPU6050_GYRO_SCALE  131.0f
#define MPU6050_ACCEL_SCALE 16384.0f

#define MPU6050_FILTER_ALPHA 0.98f

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;

    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;

    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

} MPU6050_raw_data;

typedef struct
{
    float roll;
    float pitch;
    float yaw;

    float roll_0_180;
    float pitch_0_180;

} MPU6050_angle_data;

typedef struct
{
    float gyro_x_offset;
    float gyro_y_offset;
    float gyro_z_offset;

    float roll;
    float pitch;
    float yaw;

} MPU6050_calibration;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef MPU6050_Read(
    I2C_HandleTypeDef *hi2c,
    MPU6050_raw_data *data
);

HAL_StatusTypeDef MPU6050_Calibrate(
    I2C_HandleTypeDef *hi2c,
    MPU6050_calibration *cal
);

void MPU6050_Read_Angle(
    MPU6050_raw_data *raw,
    MPU6050_calibration *cal,
    MPU6050_angle_data *angle,
    float dt
);

#endif