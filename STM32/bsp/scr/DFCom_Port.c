#include "DFCom.h"
#include "cmsis_os.h"
#include "tim.h"
#include "usart.h"
#include <string.h>

#define DFCOM_RX_DMA_SIZE 1024U
#define DFCOM_TX_DMA_SIZE 100U
#define DFCOM_TX_TIMEOUT_MS 20U

/* DMA 持续写入 RX 缓冲。中断只更新状态，DFCom_Poll 在主任务解包。
 * TX 缓冲必须一直有效到 USART 发完最后一个停止位。发送者只使用主任务。
 */
static volatile uint8_t s_rx_dma[DFCOM_RX_DMA_SIZE];
static uint8_t s_tx_dma[DFCOM_TX_DMA_SIZE];
static volatile uint32_t s_rx_wraps;
static volatile bool s_rx_error;
static volatile bool s_tx_complete;
static uint32_t s_rx_consumed;
static bool s_rx_started;

static bool StartReceive(void)
{
    s_rx_wraps = 0U;
    s_rx_consumed = 0U;
    DFCom_RxReset();
    if (HAL_UART_Receive_DMA(&huart2, (uint8_t *)s_rx_dma, sizeof(s_rx_dma)) != HAL_OK) {
        return false;
    }
    /* 只需整圈完成中断。尚未填满的部分通过 DMA 剩余计数读取。 */
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    return true;
}

bool DFCom_Init(void)
{
    s_rx_started = StartReceive();
    return s_rx_started;
}

void DFCom_OnRxComplete(void)
{
    ++s_rx_wraps;
}

void DFCom_OnTxComplete(void)
{
    s_tx_complete = true;
}

void DFCom_OnUartError(void)
{
    s_rx_error = true;
}

/* 暂停中断来读取一致的圈数、剩余计数和待处理的整圈标志。
 * DMA 本身仍在写入。若整圈刚完成、HAL 中断还未执行，要把这一圈算进去。
 */
static uint32_t ReceiveProduced(void)
{
    DMA_HandleTypeDef *dma = huart2.hdmarx;
    uint32_t primask = __get_PRIMASK();
    uint32_t wraps;
    uint32_t remaining;
    __disable_irq();
    wraps = s_rx_wraps;
    remaining = __HAL_DMA_GET_COUNTER(dma);
    if (__HAL_DMA_GET_FLAG(dma, __HAL_DMA_GET_TC_FLAG_INDEX(dma)) != RESET) {
        ++wraps;
        remaining = __HAL_DMA_GET_COUNTER(dma);
        if (remaining == 0U) remaining = DFCOM_RX_DMA_SIZE;
    }
    __set_PRIMASK(primask);
    return wraps * DFCOM_RX_DMA_SIZE + DFCOM_RX_DMA_SIZE - remaining;
}

void DFCom_Poll(void)
{
    uint8_t chunk[64];
    uint32_t available;
    uint32_t target;
    uint32_t count;
    uint32_t i;

    if (s_rx_error) {
        /* HAL 遇到线错误会中止 DMA。丢弃残帧，在主任务重新开启循环接收。 */
        s_rx_error = false;
        (void)HAL_UART_AbortReceive(&huart2);
        s_rx_started = false;
    }
    if (!s_rx_started) {
        s_rx_started = StartReceive();
        if (!s_rx_started) return;
    }

    target = ReceiveProduced();
    available = target - s_rx_consumed;
    if (available > DFCOM_RX_DMA_SIZE) {
        s_rx_consumed = target - DFCOM_RX_DMA_SIZE;
        available = DFCOM_RX_DMA_SIZE;
        DFCom_RxReset();
    }
    while (available != 0U && !s_rx_error) {
        count = available > sizeof(chunk) ? sizeof(chunk) : available;
        for (i = 0U; i < count; ++i) {
            chunk[i] = s_rx_dma[(s_rx_consumed + i) % DFCOM_RX_DMA_SIZE];
        }
        target = ReceiveProduced();
        if (target - s_rx_consumed > DFCOM_RX_DMA_SIZE) {
            /* 拷贝期间被覆盖，不能把跨圈断裂的数据提交给协议解析。 */
            s_rx_consumed = target;
            DFCom_RxReset();
            return;
        }
        if (s_rx_error) return;
        s_rx_consumed += count;
        available -= count;
        DFCom_RxParse(chunk, (uint16_t)count);
    }
}

bool DFCom_Send(const uint8_t *data, uint8_t size)
{
    uint32_t started_ms;
    if (data == NULL || size == 0U || size > sizeof(s_tx_dma) ||
        huart2.gState != HAL_UART_STATE_READY) return false;

    memcpy(s_tx_dma, data, size);
    s_tx_complete = false;
    if (HAL_UART_Transmit_DMA(&huart2, s_tx_dma, size) != HAL_OK) return false;

    /* NORMAL 模式下由 USART 的 TC 回调确认发完。超时时仅中止 TX，RX 继续。 */
    started_ms = DCarTimer_NowMs();
    while (!s_tx_complete) {
        if (DCarTimer_NowMs() - started_ms >= DFCOM_TX_TIMEOUT_MS) {
            (void)HAL_UART_AbortTransmit(&huart2);
            return false;
        }
        osDelay(1U);
    }
    return true;
}
