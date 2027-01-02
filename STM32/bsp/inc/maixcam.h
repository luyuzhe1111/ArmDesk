#ifndef __MAIXCAM_H__
#define __MAIXCAM_H__

#include "stm32f4xx_hal.h"

#include "usart.h"
#include "bsp_usart.h"
#include "AIHMI.h"


#define 	maixcam_DATA_SIZE  10
/* 由串口接收中断更新，主任务读取时必须保留volatile。 */
extern volatile uint16_t YuanData[2];
extern volatile uint32_t maixcam_frame_count;
extern volatile uint32_t maixcam_last_update_ms;
extern volatile uint8_t WuLiaoData,move_maix;
extern uint16_t yuanhuanx_last,yuanhuany_last;
/* 新协议 C1=物料、C2=圆环。旧 B1/B2 帧仅用于观察和兼容原有任务。 */
#define MAIX_CAMERA_FRAME_BYTES 17U
typedef struct {
    uint32_t count, received_ms, breaks;
    uint16_t x, y, width, height;
    uint8_t seq, color, command, checked, detected;
} MaixFrame;

typedef struct {
    uint32_t bad_frame, duplicate, reordered, missing, uart_errors, legacy;
} MaixRxStats;
extern volatile MaixRxStats g_maix_rx;
void Maixcam_GetFrame(MaixFrame *out);
uint8_t Maixcam_StartDma(void);
uint8_t Maixcam_Ready(void);
void Maixcam_OnError(void);
void Maixcam_Service(void);
void Maixcam_Feed(uint8_t byte);

void Maixcam_setmode(uint8_t mode);
void USART1_IRQHandler_uaer(void);
extern uint8_t mode1[3],mode2[3],mode3[3],mode4[3],mode5[3],mode6[3],mode7[3];
#endif
