#include "arm_motion.h"

#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED && !ARM_BOOT_AXES_13_ONLY

/* ① 放置参数。电机每行依次为 ID、相对角度（度）、转速（rpm）、加速度参数。 */
ArmMotor place_raise   = {2U,  400.0f, 100U, 200U};  /* 电机 2 升高 */
ArmMotor place_retract = {1U, -250.0f, 100U, 200U};  /* 电机 1 收回 */
ArmMotor place_rotate  = {3U, -350.0f, 100U, 200U};  /* 电机 3 旋转 */
ArmMotor place_lower   = {2U, -100.0f, 100U, 200U};  /* 电机 2 降低 */

/* 舵机 1 松爪。绝对角度（度）、动作时间（毫秒）。 */
ArmServo place_open = {120.0f, 500U};

/* 舵机 4 的第二、第三个盘位（绝对角度、毫秒）。第一盘位在 arm_grab.c。
 * 松爪并抬高后才换位。第三个物块放完后保持 240°。 */
ArmServo next_slot[ARM_BLOCK_COUNT - 1U] = {
    {150.0f, 1000U},  /* 第 1 个放完，80° → 150° */
    {240.0f, 1000U}   /* 第 2 个放完，150° → 240° */
};

/* ② 放置顺序。电机每段重新读起点，任一步失败立即返回。 */
bool Arm_Place(void)
{
    if (!Arm_Move(6U, &place_raise, NULL)) return false;     /* 6  抓稳后升高 */
    if (!Arm_Move(7U, &place_retract, NULL)) return false;   /* 7  收回 */
    if (!Arm_Move(8U, &place_rotate, NULL)) return false;    /* 8  转到放置区 */
    if (!Arm_Move(9U, &place_lower, NULL)) return false;     /* 9  降低 */
    return Arm_Release(10U, &place_open);                    /* 10 松爪并等待设定时间 */
}

/* 回程和去程共用角度、转速、加速度。角度只取反一次，脉冲数相同。 */
static bool ReverseMove(uint8_t step, const ArmMotor *forward)
{
    ArmMotor back = *forward;
    back.degrees = -forward->degrees;
    return Arm_Move(step, &back, NULL);
}

/* ③ 前两次放完后，开爪倒放。步进电机确认到位，舵机按设定时间等待。 */
bool Arm_ReturnForNext(uint8_t placed)
{
    const ArmServo *slot;
    if (placed == 0U || placed >= ARM_BLOCK_COUNT) return false;
    slot = &next_slot[placed - 1U];

    if (!ReverseMove(9U, &place_lower)) return false;       /* 电机 2 抬高，先离开物块 */
    if (!Arm_Servo4(11U, slot)) return false;
    if (!ReverseMove(8U, &place_rotate)) return false;      /* 电机 3 转回抓取区 */
    if (!ReverseMove(7U, &place_retract)) return false;     /* 电机 1 伸出 */
    return ReverseMove(6U, &place_raise);                   /* 电机 2 降到抓取点 */
}
#endif
