#ifndef ARM_MOTION_H
#define ARM_MOTION_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

typedef struct {
    uint8_t id;
    float degrees;
    uint16_t rpm;
    uint8_t acc;
} ArmMotor;

typedef struct {
    float degrees;
    uint16_t time_ms;
} ArmServo;

/* 上电抓放流程。动作入口分别在 arm_grab.c、arm_place.c。 */
#define ARM_BLOCK_COUNT 3U
bool Arm_Grab(void);
bool Arm_GrabNext(void);
bool Arm_Place(void);
bool Arm_ReturnForNext(uint8_t placed);
typedef struct {
    uint8_t mode;
    uint16_t target_x, target_y;
    float distance_mm, right_dx, right_dy, front_dx, front_dy;
} ArmVisionSetup;
extern ArmVisionSetup g_arm_vision;
bool Arm_CameraAlign(void);

/* 公共动作实现位于 actionInit.c。每步返回 true 才能进入下一步。 */
bool Arm_Prepare(const ArmServo *initial, const ArmServo *servo4_initial);
bool Arm_Move(uint8_t step, const ArmMotor *motor, const ArmServo *sync_servo1);
bool Arm_Close(uint8_t step, const ArmServo *servo1, const ArmServo *servo4_sync,
               uint32_t wait_before_ms);
bool Arm_Release(uint8_t step, const ArmServo *servo1);
bool Arm_Servo4(uint8_t step, const ArmServo *slot);

/* PC9 独立计时。先定位到 home，再转到 target，最后回到 home 并保持。 */
void ArmPwmServo_StartCycle(const ArmServo *home, const ArmServo *target);

#endif
