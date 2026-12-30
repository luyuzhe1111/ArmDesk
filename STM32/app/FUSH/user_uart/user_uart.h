#ifndef __USER_UART_H__
#define __USER_UART_H__

#include "ring_buffer.h"
#include "usart.h"

typedef struct
{
    UART_HandleTypeDef *huartX;
    RingBufferTypeDef *sendBuf;
    RingBufferTypeDef *recvBuf;
} Usart_DataTypeDef;

extern Usart_DataTypeDef FSUS_Usart;

void User_Uart_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef User_Uart_Transmit(UART_HandleTypeDef *huart, const uint8_t *frame,
                                   uint16_t length);
HAL_StatusTypeDef Usart_SendAll(Usart_DataTypeDef *usart);

#endif
