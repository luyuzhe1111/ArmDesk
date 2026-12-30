#ifndef __FSUS_H__
#define __FSUS_H__

#include "stm32f4xx_hal.h"

#define HTS_MAX_ANGLE_DEG 240U
#define HTS_MAX_POSITION 1000U

/* 原始位置接口用于在回读值上做整单位偏移，避免反复换算角度造成截断。 */
HAL_StatusTypeDef HTS_Servo_ReadPosition(uint8_t id, int16_t *position);
HAL_StatusTypeDef HTS_Servo_SetPosition(uint8_t id, uint16_t position, uint16_t time_ms);

/* 下发 HTS 绝对角度和动作时间。时间单位为毫秒，角度由驱动限制在 0~240 度。 */
HAL_StatusTypeDef HTS_Servo_SetAngle(uint8_t id, float angle_deg, uint16_t time_ms);

/* 读取指定 ID 的当前位置并换算为角度。返回 HAL_OK 后，angle_deg 才有有效值。 */
HAL_StatusTypeDef HTS_Servo_ReadAngle(uint8_t id, float *angle_deg);

#endif
