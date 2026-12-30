#include "user_uart.h"

#define FSUS_UART_TX_CAPACITY 512U
#define FSUS_UART_RX_CAPACITY 512U
#define FSUS_UART_TX_MARGIN_MS 10U

static uint8_t s_send_storage[FSUS_UART_TX_CAPACITY + 1U];
static uint8_t s_recv_storage[FSUS_UART_RX_CAPACITY + 1U];
static uint8_t s_tx_frame[FSUS_UART_TX_CAPACITY];
static RingBufferTypeDef s_send_buffer;
static RingBufferTypeDef s_recv_buffer;
Usart_DataTypeDef FSUS_Usart;
uint8_t rc1;

/*
 * 让 UART4 进入接收方向。PC10 是开漏的单线 DATA 引脚，
 * STM32 释放总线后，空闲高电平需靠总线上的上拉电路维持。
 * 每次挂 1 字节接收。bsp_usart.c 的 UART4 接收回调把 rc1 放进
 * 接收环形缓冲区，然后继续挂下一个字节。
 */
static HAL_StatusTypeDef User_Uart_StartReceive(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status = HAL_HalfDuplex_EnableReceiver(huart);
    if (status != HAL_OK) {
        return status;
    }
    return HAL_UART_Receive_IT(huart, &rc1, 1U);
}

void User_Uart_Init(UART_HandleTypeDef *huart)
{
    RingBuffer_Init(&s_send_buffer, FSUS_UART_TX_CAPACITY, s_send_storage);
    RingBuffer_Init(&s_recv_buffer, FSUS_UART_RX_CAPACITY, s_recv_storage);
    FSUS_Usart.huartX = huart;
    FSUS_Usart.sendBuf = &s_send_buffer;
    FSUS_Usart.recvBuf = &s_recv_buffer;

    // main() 在 MX_UART4_Init() 之后绑定 UART4。绑定完就挂接收，等待总线数据。
    if (User_Uart_StartReceive(huart) != HAL_OK) {
        Error_Handler();
    }
}

/*
 * 通过 PC10 整帧发送上层已组好的字节。length 为实际发送字节数。
 * 发送前暂停接收，发送调用返回后恢复接收。
 * 传输失败时保留发送阶段的错误码。发送成功时返回恢复接收的结果。
 */
HAL_StatusTypeDef User_Uart_Transmit(UART_HandleTypeDef *huart, const uint8_t *frame,
                                   uint16_t length)
{
    uint32_t timeout_ms;
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef receive_status;

    if (huart == NULL || huart != FSUS_Usart.huartX || frame == NULL ||
        length == 0U || huart->Init.BaudRate == 0U) {
        return HAL_ERROR;
    }

    // 8N1 的每个字节用 1 位起始、8 位数据、1 位停止。
    // 发送时间按毫秒向上取整，再加 10 ms 余量。
    // 115200 下发送 10 字节在线上约需 0.87 ms，传给 HAL 的超时是 11 ms。
    timeout_ms = ((uint32_t)length * 10000U + huart->Init.BaudRate - 1U) /
                 huart->Init.BaudRate + FSUS_UART_TX_MARGIN_MS;

    // 先结束挂起的单字节接收，避免切换方向时接收中断仍在处理旧数据。
    status = HAL_UART_AbortReceive(huart);
    if (status != HAL_OK) {
        return status;
    }
    // 进入发送方向后，HAL 置 TE 并清 RE，当前由 STM32 驱动 DATA。
    status = HAL_HalfDuplex_EnableTransmitter(huart);
    if (status == HAL_OK) {
        // 此时接收已关，可以清 UART 残留状态，并丢弃上一次接收缓冲中的旧字节。
        __HAL_UART_CLEAR_OREFLAG(huart);
        RingBuffer_Reset(FSUS_Usart.recvBuf);

        // 成功返回前 HAL 会等 TC，表示最后一个停止位已离开移位寄存器。
        // 等到这个时刻再交还 DATA，可避免切换方向时截掉末字节。
        status = HAL_UART_Transmit(huart, frame, length, timeout_ms);
    }

    // 即使发送返回超时，也尝试切回接收，释放 DATA 并重新挂单字节中断。
    receive_status = User_Uart_StartReceive(huart);
    return status == HAL_OK ? receive_status : status;
}

// 旧 Fashion Star 库从发送环形缓冲区取数据，再复用同一套半双工收发。
HAL_StatusTypeDef Usart_SendAll(Usart_DataTypeDef *usart)
{
    uint16_t length = RingBuffer_GetByteUsed(usart->sendBuf);

    if (length == 0U) {
        return HAL_OK;
    }
    if (length > sizeof(s_tx_frame)) {
        RingBuffer_Reset(usart->sendBuf);
        return HAL_ERROR;
    }
    RingBuffer_ReadByteArray(usart->sendBuf, s_tx_frame, length);
    return User_Uart_Transmit(usart->huartX, s_tx_frame, length);
}
