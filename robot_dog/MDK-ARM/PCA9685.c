#include "PCA9685.h"

HAL_StatusTypeDef PCA9685_init(I2C_HandleTypeDef *hi2c)
{
    uint8_t value;
    HAL_StatusTypeDef status;

    // Enter sleep mode
    value = 0x10;
    status = HAL_I2C_Mem_Write(hi2c, PCA9685_ADDR, 0x00,
                               I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
    if (status != HAL_OK) return status;

    // Configure output driver
    value = 0x04;
    status = HAL_I2C_Mem_Write(hi2c, PCA9685_ADDR, 0x01,
                               I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
    if (status != HAL_OK) return status;

    // Set PWM frequency to approximately 50 Hz
    value = 121;
    status = HAL_I2C_Mem_Write(hi2c, PCA9685_ADDR, 0xFE,
                               I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
    if (status != HAL_OK) return status;

    // Wake up and enable auto-increment
    value = 0x20;
    status = HAL_I2C_Mem_Write(hi2c, PCA9685_ADDR, 0x00,
                               I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
    if (status != HAL_OK) return status;

    HAL_Delay(5);

    return HAL_OK;
}


void PCA9685_set_servo(I2C_HandleTypeDef *hi2c,uint8_t channel,uint8_t angle){
		uint16_t count;
		count = (102 + ((uint16_t)angle *410)/180);
		uint8_t data[4];

    data[0] = 0x00;                  // ON_L
    data[1] = 0x00;                  // ON_H

    data[2] = count & 0xFF;          // OFF_L
    data[3] = (count >> 8) & 0x0F;   // OFF_H
	
	
		uint8_t reg = 0x06 + (4 * channel);
		
	 HAL_I2C_Mem_Write(hi2c,
                      0x80,
                      reg,
                      I2C_MEMADD_SIZE_8BIT,
                      data,
                      4,
                      100);
}