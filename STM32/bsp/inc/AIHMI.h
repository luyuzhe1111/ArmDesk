#ifndef __AIHMI_H__
#define __AIHMI_H__

#include "stm32f4xx_hal.h"

#include "usart.h"
#include "bsp_usart.h"

/* 原始屏幕指令发送接口。调用方在格式串末尾提供三个 FF 作为结束符。 */
void AIHMI_printf(const char *format, ...);

/* 主任务交付雷达实际结果；显示任务通过原页面控件刷新。 */
void AIHMI_SetObstacleGrids(uint8_t count, const uint8_t *grid_ids);

/* 跑图调试提示使用静态字符串；传 NULL 恢复底部原有标题。 */
void AIHMI_SetRouteMessage(const char *message);

/* FreeRTOS 扫码与串口屏联调入口。收到新的有效任务码时刷新四组数字。 */
void AIHMI_RunQrTest(void);

#endif

