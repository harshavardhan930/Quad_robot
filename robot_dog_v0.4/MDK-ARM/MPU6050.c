#include "mpu6050.h"
#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795f

static uint8_t buffer[14];


// MPU6050 Initialization
HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t value;

    // Wake up MPU6050
    value = 0x00;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          MPU6050_PWR_MGMT_1,
                          I2C_MEMADD_SIZE_8BIT,
                          &value, 1, 100) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(100);

    // Digital low pass filter
    value = 0x03;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          MPU6050_CONFIG,
                          I2C_MEMADD_SIZE_8BIT,
                          &value, 1, 100) != HAL_OK)
        return HAL_ERROR;

    // Gyroscope range = ±250 degrees/sec
    value = 0x00;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          MPU6050_GYRO_CONFIG,
                          I2C_MEMADD_SIZE_8BIT,
                          &value, 1, 100) != HAL_OK)
        return HAL_ERROR;

    // Accelerometer range = ±2g
    value = 0x00;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          MPU6050_ACCEL_CONFIG,
                          I2C_MEMADD_SIZE_8BIT,
                          &value, 1, 100) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}


// Read accelerometer and gyroscope
HAL_StatusTypeDef MPU6050_Read(
    I2C_HandleTypeDef *hi2c,
    MPU6050_raw_data *data)
{
    if (data == NULL)
        return HAL_ERROR;

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        hi2c,
        MPU6050_ADDR,
        MPU6050_ACCEL_XOUT,
        I2C_MEMADD_SIZE_8BIT,
        buffer,
        14,
        100
    );

    if (status != HAL_OK)
        return status;

    // Accelerometer raw values
    data->accel_x = (int16_t)((buffer[0] << 8) | buffer[1]);
    data->accel_y = (int16_t)((buffer[2] << 8) | buffer[3]);
    data->accel_z = (int16_t)((buffer[4] << 8) | buffer[5]);

    // Skip temperature bytes 6 and 7

    // Gyroscope raw values
    data->gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]);
    data->gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]);
    data->gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]);

    // Convert accelerometer to g
    data->ax = data->accel_x / MPU6050_ACCEL_SCALE;
    data->ay = data->accel_y / MPU6050_ACCEL_SCALE;
    data->az = data->accel_z / MPU6050_ACCEL_SCALE;

    // Convert gyroscope to degrees per second
    data->gx = data->gyro_x / MPU6050_GYRO_SCALE;
    data->gy = data->gyro_y / MPU6050_GYRO_SCALE;
    data->gz = data->gyro_z / MPU6050_GYRO_SCALE;

    return HAL_OK;
}


// Gyroscope calibration
HAL_StatusTypeDef MPU6050_Calibrate(
    I2C_HandleTypeDef *hi2c,
    MPU6050_calibration *cal)
{
    MPU6050_raw_data raw;

    float gx_sum = 0;
    float gy_sum = 0;
    float gz_sum = 0;

    const uint16_t samples = 500;

    if (cal == NULL)
        return HAL_ERROR;

    for (uint16_t i = 0; i < samples; i++)
    {
        if (MPU6050_Read(hi2c, &raw) != HAL_OK)
            return HAL_ERROR;

        gx_sum += raw.gx;
        gy_sum += raw.gy;
        gz_sum += raw.gz;

        HAL_Delay(2);
    }

    cal->gyro_x_offset = gx_sum / samples;
    cal->gyro_y_offset = gy_sum / samples;
    cal->gyro_z_offset = gz_sum / samples;

    cal->roll = 0;
    cal->pitch = 0;
    cal->yaw = 0;

    return HAL_OK;
}


// Complementary filter
void MPU6050_Read_Angle(
    MPU6050_raw_data *raw,
    MPU6050_calibration *cal,
    MPU6050_angle_data *angle,
    float dt)
{
    if (raw == NULL || cal == NULL || angle == NULL || dt <= 0)
        return;

    // Accelerometer angles
    float accel_roll =
        atan2f(raw->ay, raw->az) * RAD_TO_DEG;

    float accel_pitch =
        atan2f(-raw->ax,
               sqrtf(raw->ay * raw->ay +
                     raw->az * raw->az)) * RAD_TO_DEG;

    // Correct gyroscope offsets
    float gx = raw->gx - cal->gyro_x_offset;
    float gy = raw->gy - cal->gyro_y_offset;
    float gz = raw->gz - cal->gyro_z_offset;

    // Integrate gyroscope
    cal->roll += gx * dt;
    cal->pitch += gy * dt;
    cal->yaw += gz * dt;

    // Complementary filter
    cal->roll =
        MPU6050_FILTER_ALPHA * cal->roll +
        (1.0f - MPU6050_FILTER_ALPHA) * accel_roll;

    cal->pitch =
        MPU6050_FILTER_ALPHA * cal->pitch +
        (1.0f - MPU6050_FILTER_ALPHA) * accel_pitch;

    // Output angles
    angle->roll = cal->roll;
    angle->pitch = cal->pitch;
    angle->yaw = cal->yaw;

    // Convert roll and pitch from -90 to +90 into 0 to 180
    angle->roll_0_180 = cal->roll + 90.0f;
    angle->pitch_0_180 = cal->pitch + 90.0f;

    // Limit output
    if (angle->roll_0_180 < 0)
        angle->roll_0_180 = 0;

    if (angle->roll_0_180 > 180)
        angle->roll_0_180 = 180;

    if (angle->pitch_0_180 < 0)
        angle->pitch_0_180 = 0;

    if (angle->pitch_0_180 > 180)
        angle->pitch_0_180 = 180;
}