#include "UART.h"
#include <string.h>

//uint8_t rx_data;
//char rx_buffer[UART_RX_BUFFER_SIZE];
//uint8_t rx_index = 0;

//volatile uint8_t result = 0;

//void UART_StartReceive_IT(UART_HandleTypeDef *huart)
//{
//    HAL_UART_Receive_IT(huart, &rx_data, 1);
//}

//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//    if (huart->Instance == USART1)
//    {
//        if (rx_data == '\n' || rx_data == ' ')
//        {
//            if (rx_index > 0)
//            {
//                rx_buffer[rx_index] = '\0';

//                if (strcmp(rx_buffer, "1") == 0)
//                    result = 1;

//                else if (strcmp(rx_buffer, "2") == 0)
//                    result = 2;

//                else if (strcmp(rx_buffer, "3") == 0)
//                    result = 3;

//                else if (strcmp(rx_buffer, "4") == 0)
//                    result = 4;

//                else if (strcmp(rx_buffer, "5") == 0)
//                    result = 5;

//                else if (strcmp(rx_buffer, "6") == 0)
//                    result = 6;

//                else if (strcmp(rx_buffer, "7") == 0)
//                    result = 7;

//                else if (strcmp(rx_buffer, "8") == 0)
//                    result = 8;

//                else if (strcmp(rx_buffer, "9") == 0)
//                    result = 9;

//                rx_index = 0;
//            }
//        }
//        else if (rx_data != '\r')
//        {
//            if (rx_index < UART_RX_BUFFER_SIZE - 1)
//            {
//                rx_buffer[rx_index++] = rx_data;
//            }
//            else
//            {
//                rx_index = 0;
//            }
//        }

//        HAL_UART_Receive_IT(huart, &rx_data, 1);
//    }
//}

//// Convert received ASCII string to signed integer
//int32_t UART_ParseInt(const char *buffer, int32_t *result)
//{
//    if (buffer == NULL || result == NULL || buffer[0] == '\0')
//    {
//        return -1;
//    }

//    int sign = 1;
//    uint32_t value = 0;
//    uint32_t limit;

//    int i = 0;

//    if (buffer[i] == '-')
//    {
//        sign = -1;
//        i++;
//    }
//    else if (buffer[i] == '+')
//    {
//        i++;
//    }

//    if (buffer[i] == '\0')
//    {
//        return -1;
//    }

//    limit = (sign == -1) ? 2147483648U : 2147483647U;

//    for (; buffer[i] != '\0'; i++)
//    {
//        if (buffer[i] < '0' || buffer[i] > '9')
//        {
//            return -1;
//        }

//        uint8_t digit = buffer[i] - '0';

//        if (value > (limit - digit) / 10)
//        {
//            return -1;
//        }

//        value = value * 10 + digit;
//    }

//    if (sign == -1)
//    {
//        if (value == 2147483648U)
//            *result = INT32_MIN;
//        else
//            *result = -(int32_t)value;
//    }
//    else
//    {
//        *result = (int32_t)value;
//    }
//    return 0;
//}