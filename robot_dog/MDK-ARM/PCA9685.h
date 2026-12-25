#include "stm32f1xx_hal.h"
#include <stdint.h>

#define PCA9685_ADDR 0x40<<1

HAL_StatusTypeDef PCA9685_init(I2C_HandleTypeDef *hi2c);

void PCA9685_set_servo(I2C_HandleTypeDef *hi2c,uint8_t channel,uint8_t angle);