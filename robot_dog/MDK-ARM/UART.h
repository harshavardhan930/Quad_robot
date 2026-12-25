#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"


int32_t Receive_uart_int_data(UART_HandleTypeDef*huart,uint16_t buffer_size);