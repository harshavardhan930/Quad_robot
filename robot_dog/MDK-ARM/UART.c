#include "UART.h"

int32_t Receive_uart_int_data(UART_HandleTypeDef *huart,
                               uint16_t buffer_size)
{
    char *buffer = malloc(buffer_size);

    if(buffer == NULL)
    {
        return -1;
    }

    uint32_t result = 0;
    int value;

    if(HAL_UART_Receive(huart,
                        (uint8_t *)buffer,
                        buffer_size,
                        1000) != HAL_OK)
    {
        free(buffer);
        return -1;
    }

    for(int i = 0; i < buffer_size; i++)
    {
        if(buffer[i] == '\n' ||
           buffer[i] == '\r' ||
           buffer[i] == ' ')
        {
            break;
        }

        if(buffer[i] < '0' || buffer[i] > '9')
        {
            free(buffer);
            return -1;
        }

        value = buffer[i] - '0';

        if(result > (UINT32_MAX - value) / 10)
        {
            free(buffer);
            return -1;
        }

        result = (result * 10) + value;
    }

    free(buffer);

    return result;
}
