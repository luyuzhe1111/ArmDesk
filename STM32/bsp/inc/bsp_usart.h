#ifndef __BSP_USART_H__
#define __BSP_USART_H__

#include  <stdio.h>
#include "stm32f4xx_hal.h"
#include "usart.h"
//#include "ring_buffer.h"
//#include "user_uart.h"
//#include "chassic.h"
//#include "string.h"
//#include "hwt101.h"
//#include "FSUS.h"
//#include "QR_code.h"
//#include "maixcam.h"

void uart_init_User(void);
void UART_SendbyteOne(UART_HandleTypeDef *huart,uint8_t *txbuf,uint16_t size);
void Usart_SendString(UART_HandleTypeDef *huart,uint8_t *str);
extern uint8_t RXbuf1, RXbuf2;
#endif
