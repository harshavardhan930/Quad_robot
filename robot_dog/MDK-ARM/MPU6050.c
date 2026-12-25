#include "mpu6050.h"
static uint8_t buffer[12];
static HAL_StatusTypeDef status;


HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t value = 0x00;

    return HAL_I2C_Mem_Write(
        hi2c,
        MPU6050_ADDR,
        0x6B,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        100
    );
}

void MPU6050_Read(I2C_HandleTypeDef *hi2c,MPU6050_raw_data *data){
	status=HAL_I2C_Mem_Read(hi2c,MPU6050_ADDR,0x3B,I2C_MEMADD_SIZE_8BIT,buffer,6,100);
		
		if(status==HAL_OK){
		(*data).raw_accel_x=(float)((buffer[0]<<8)|buffer[1]);
		(*data).raw_accel_y=(float)((buffer[2]<<8)|buffer[3]);
		(*data).raw_accel_z=(float)((buffer[4]<<8)|buffer[5]);
		(*data).raw_gyro_x=(float)((buffer[6]<<8)|buffer[7]);
		(*data).raw_gyro_y=(float)((buffer[8]<<8)|buffer[9]);
		(*data).raw_gyro_z=(float)((buffer[10]<<8)|buffer[11]);
		
		}
		
		uint8_t wakeup = 0x00;

	status = HAL_I2C_Mem_Write(
    hi2c,
    MPU6050_ADDR,
    0x6B,
    I2C_MEMADD_SIZE_8BIT,
    &wakeup,
    1,
    100
		);
}

void MPU6050_read_angle(I2C_HandleTypeDef *hi2c, MPU6050_angle_data *data, MPU6050_raw_data* raw_data) {
    // Cast raw int16_t variables to float to prevent integer overflow during multiplication
    float ax = (float)raw_data->raw_accel_x;
    float ay = (float)raw_data->raw_accel_y;
    float az = (float)raw_data->raw_accel_z;
	  float gx = (float)raw_data->raw_gyro_x;
    float gy = (float)raw_data->raw_gyro_y;
    float gz = (float)raw_data->raw_gyro_z;

    // 1. Calculate Pitch - Fixed the typo (changed first parameter from ax to ay)
    float pitch_rad = atan2f(ay, sqrtf(ax * ax + az * az));
    data->pitch = pitch_rad * (180.0f / M_PI);
    
    // 2. Calculate Roll
    float roll_rad = atan2f(ax, sqrtf(ay * ay + az * az));
    data->roll = roll_rad * (180.0f / M_PI);
}