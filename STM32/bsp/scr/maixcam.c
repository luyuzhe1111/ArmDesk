#include "maixcam.h"
#include <string.h>

volatile uint16_t YuanData[2];
volatile uint32_t maixcam_frame_count = 0U;
volatile uint32_t maixcam_last_update_ms = 0U;
volatile uint8_t WuLiaoData=0,move_maix=3;

uint8_t mode1[3]={0xFF,0x01,0xFE},mode2[3]={0xFF,0x02,0xFE},mode3[3]={0xFF,0x03,0xFE},mode4[3]={0xFF,0x04,0xFE},\
mode5[3]={0xFF,0x05,0xFE},mode6[3]={0xFF,0x06,0xFE},mode7[3]={0xFF,0x07,0xFE},mode8[3]={0xFF,0x08,0xFE};

uint16_t yuanhuanx_last=0,yuanhuany_last=0;
void Maixcam_setmode(uint8_t mode)
{
	if(mode==1)              //物料模式
	{
		UART_SendbyteOne(&huart1,mode1,3);
		HAL_Delay(3);		
	}
	else if(mode==2)         //地面圆环定位
	{
		UART_SendbyteOne(&huart1,mode2,3);
		HAL_Delay(3);	
	}
	else if(mode==3)         //只识别红色物料
	{
		UART_SendbyteOne(&huart1,mode3,3);
		HAL_Delay(3);	
	}
	else if(mode==4)        //只识别绿色物料
	{
		UART_SendbyteOne(&huart1,mode4,3);
		HAL_Delay(3);		
	}
	else if(mode==5)        
	{
		UART_SendbyteOne(&huart1,mode5,3);
		HAL_Delay(3);		
	}
	else if(mode==6)        
	{
		UART_SendbyteOne(&huart1,mode6,3);
		HAL_Delay(3);		
	}
	else if(mode==7)        
	{
		UART_SendbyteOne(&huart1,mode7,3);
		HAL_Delay(3);		
	}
	else if(mode==8)        
	{
		UART_SendbyteOne(&huart1,mode8,3); /* FF 08 FE，禁止越界读第4个字节。 */
		HAL_Delay(3);		
	}
}
/* USART1 RX，DMA2 Stream2 Channel4。DMA 半满、全满和空闲事件共用游标。 */
#define CAMERA_DMA_SIZE 128U
static uint8_t dma_bytes[CAMERA_DMA_SIZE];
static uint16_t dma_read;
static volatile uint8_t restart_rx, dma_ready;
static volatile MaixFrame latest;
volatile MaixRxStats g_maix_rx;
static uint8_t packet[MAIX_CAMERA_FRAME_BYTES], used, last_seq, seq_valid;
static uint32_t last_checked_ms, last_byte_ms;

static uint16_t Be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* CRC-16/CCITT-FALSE，初值 FFFF，覆盖帧头到高度共 14 字节。 */
static uint16_t CameraCrc(const uint8_t *p)
{
    uint16_t crc = 0xFFFFU;
    uint8_t i, j;
    for (i = 0U; i < 14U; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (j = 0U; j < 8U; ++j)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

void Maixcam_GetFrame(MaixFrame *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = latest;
    __set_PRIMASK(mask);
}

static uint8_t PublishPacket(uint32_t now)
{
    uint8_t cmd = packet[2], color = packet[8], seq = packet[9];
    uint8_t checked = cmd == 0xC1U || cmd == 0xC2U;
    uint16_t x = Be16(packet + 3), y = Be16(packet + 5);
    uint16_t w = 0U, h = 0U;
    uint8_t detected = 1U;
    if (checked) {
        uint8_t delta = (uint8_t)(seq - last_seq);
        if (packet[16] != 0x5BU || CameraCrc(packet) != Be16(packet + 14)) return 0U;
        w = Be16(packet + 10);
        h = Be16(packet + 12);
        if (w < 16U || w > 4096U || h < 16U || h > 4096U) return 0U;
        if (x == 0xFFFFU && y == 0xFFFFU && color == 0U && packet[7] == 0U) detected = 0U;
        else if (x >= w || y >= h || (cmd == 0xC1U && (color == 0U || color > 6U)))
            return 0U;

        if (seq_valid && now - last_checked_ms < 500U) {
            if (delta == 0U || delta >= 128U) {
                if (!delta) ++g_maix_rx.duplicate;
                else ++g_maix_rx.reordered;
                ++latest.breaks;
                return 1U; /* 消费整帧，绝不刷新接收时间。 */
            }
            if (delta != 1U) {
                g_maix_rx.missing += delta - 1U;
                ++latest.breaks;
            }
        } else ++latest.breaks;
        seq_valid = 1U;
        last_seq = seq;
        last_checked_ms = now;
    } else {
        if (packet[9] != 0x5BU) return 0U;
        ++g_maix_rx.legacy;
        ++latest.breaks;
    }

    latest.x = x;
    latest.y = y;
    latest.width = w;
    latest.height = h;
    latest.command = cmd;
    latest.checked = checked;
    latest.detected = detected;
    latest.seq = checked ? seq : 0U;
    latest.color = color;
    latest.received_ms = now;
    latest.count = ++maixcam_frame_count;
    /* 兼容现有工位读取接口。未识别时不要发布为可抓物料。 */
    YuanData[0] = yuanhuanx_last = x;
    YuanData[1] = yuanhuany_last = y;
    WuLiaoData = color;
    move_maix = detected ? (checked ? (uint8_t)(cmd - 0x10U) : cmd) : 0U;
    maixcam_last_update_ms = now;
    return 1U;
}

void Maixcam_Feed(uint8_t byte)
{
    uint32_t now = HAL_GetTick();
    if (used && now - last_byte_ms > 40U) {
        ++g_maix_rx.bad_frame;
        used = 0U;
        ++latest.breaks;
    }
    last_byte_ms = now;
    packet[used++] = byte;
    while (used) {
        if (packet[0] == 0xB3U) {
            uint8_t cmd, size;
            if (used < 2U) return;
            if (packet[1] == 0xB3U) {
                if (used < 3U) return;
                cmd = packet[2];
                size = (cmd == 0xB1U || cmd == 0xB2U) ? 10U :
                       (cmd == 0xC1U || cmd == 0xC2U) ? MAIX_CAMERA_FRAME_BYTES : 0U;
                if (size && used < size) return;
                if (size && PublishPacket(now)) {
                    used -= size;
                    if (used) memmove(packet, packet + size, used);
                    continue;
                }
                ++g_maix_rx.bad_frame;
                ++latest.breaks;
            }
        }
        /* 坏帧或粘包时逐字节重新找头，保留最后一个 B3。 */
        --used;
        if (used) memmove(packet, packet + 1U, used);
    }
}

void USART1_IRQHandler_uaer(void)
{
    Maixcam_Feed(RXbuf1);
}

uint8_t Maixcam_Ready(void)
{
    return dma_ready && !restart_rx;
}

uint8_t Maixcam_StartDma(void)
{
    dma_ready = 0U;
    dma_read = 0U;
    used = 0U;
    restart_rx = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_bytes, CAMERA_DMA_SIZE) != HAL_OK) {
        restart_rx = 1U;
        return 0U;
    }
    dma_ready = 1U;
    return Maixcam_Ready();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t end;
    (void)size;
    if (huart != &huart1 || restart_rx || !huart->hdmarx) return;
    /* 两个中断同抢占优先级。读取实时写指针，避免延迟的半满事件重复投递。 */
    end = (uint16_t)((CAMERA_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx)) % CAMERA_DMA_SIZE);
    while (dma_read != end) {
        Maixcam_Feed(dma_bytes[dma_read]);
        dma_read = (uint16_t)((dma_read + 1U) % CAMERA_DMA_SIZE);
    }
}

void Maixcam_OnError(void)
{
    ++g_maix_rx.uart_errors;
    ++latest.breaks;
    latest.detected = 0U;
    latest.checked = 0U;
    dma_ready = 0U;
    restart_rx = 1U;
}

void Maixcam_Service(void)
{
    if (!restart_rx) return;
    (void)HAL_UART_AbortReceive(&huart1);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    (void)Maixcam_StartDma();
}
