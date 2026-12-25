#ifndef UART_H
#define UART_H

#include "main.h"
#include <stdint.h>
#include <stm32f1xx_hal.h>

extern volatile uint8_t result;

#define UART_RX_BUFFER_SIZE 2

void UART_StartReceive_IT(UART_HandleTypeDef *huart);

int32_t UART_ParseInt(const char *buffer, int32_t *result);

#endif