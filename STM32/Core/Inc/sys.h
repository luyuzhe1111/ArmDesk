#ifndef __SYS_H
#define __SYS_H

#include "main.h"

/* 系统时钟主频 (168MHz) 由 SystemClock_Config 设定 */
#define SYSTEM_CLOCK_HZ  168000000UL

/* 基础类型重定义（与原工程兼容） */
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t   s8;
typedef int16_t  s16;
typedef int32_t  s32;

/* 位带操作（F407 支持，保留以兼容原宏；实际本项目未使用 GPIO 位带） */
#define BITBAND(addr, bitnum)   ((addr & 0xF0000000) + 0x2000000 + ((addr & 0xFFFFF) << 5) + (bitnum << 2))
#define MEM_ADDR(addr)          (*((volatile unsigned long *)(addr)))
#define BIT_ADDR(addr, bitnum)  MEM_ADDR(BITBAND(addr, bitnum))

void WFI_SET(void);
void INTX_DISABLE(void);
void INTX_ENABLE(void);

#endif
