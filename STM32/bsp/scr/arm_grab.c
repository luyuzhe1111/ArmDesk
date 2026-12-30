/* 抓取。修改本文件即可调整抓取动作，放置动作见 arm_place.c。 */
#include "arm_motion.h"

#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED

/* ① 抓取参数。电机每行依次为 ID、相对角度（度）、转速（rpm）、加速度参数。
 * 正数正转，负数反转。例如反转 562.4° 就填 -562.4f。 */
ArmMotor grab_rotate = {3U, -425.0f, 100U, 200U};  /* 电机 3 旋转 */
ArmMotor grab_reach  = {1U,  125.0f, 100U, 200U};  /* 电机 1 伸出 */
#if !ARM_BOOT_AXES_13_ONLY
ArmMotor grab_lower  = {2U, -500.0f, 100U, 200U};  /* 电机 2 下降 */
#endif

/* 舵机 1 每行依次为绝对角度（度）、动作时间（毫秒）。三个位置可分别改。 */
ArmServo grab_initial = { 75.0f, 500U};  /* 上电初始 */
ArmServo grab_open    = {120.0f, 500U};  /* 同步张开 */
#if !ARM_BOOT_AXES_13_ONLY
ArmServo grab_close   = { 50.0f, 500U};  /* 抓紧物块 */
#endif

/* 舵机 4 的上电初始位置。放置位置在 arm_place.c 中设置。 */
ArmServo grab_servo4_initial = {140.0f, 500U};
/* 舵机 1 第一次合爪时，舵机 4 同步转到 80°。 */
ArmServo grab_servo4_on_close = {80.0f, 500U};

/* PC9 上电只执行一轮。每行填绝对角度和发令后等待的毫秒数。 */
ArmServo pwm_home   = {230.0f,  500U};  /* 初始位置，也是最后保持的位置 */
ArmServo pwm_target = {120.0f, 5000U};  /* 等 5 秒后回到 pwm_home */

#if !ARM_BOOT_AXES_13_ONLY
/* 第 2、3 次回到抓取点后，保持开爪等待物块到位。 */
uint32_t regrab_wait_ms = 1000U;

bool Arm_GrabNext(void)
{
    /* 只合爪，保留转盘新位置。上电定位、PC9 和第一次进给不重复。 */
    return Arm_Close(5U, &grab_close, NULL, regrab_wait_ms);
}
#endif

/* 联调版上电锁定。由上位机写入 RAM，只有明确发来的指令才能启动。 */
ArmVisionSetup g_arm_vision = {
    0U,              /* 由联调指令选择 */
    80U, 80U,        /* 物料图 160×160 的抓取点 X、Y */
    20.0f,           /* 两次移动物块的距离，毫米 */
    0.0f, 0.0f,      /* 物块向车右移：X、Y 变化 */
    0.0f, 0.0f       /* 物块向车前移：X、Y 变化 */
};

/* ② 抓取顺序。Arm_Move 的第三项填 NULL 表示只动电机，传舵机参数则同步发令。
 * 第一个数字是日志和 Keil Watch 中的步骤号。失败时不再执行后面的动作。 */
bool Arm_Grab(void)
{
    ArmPwmServo_StartCycle(&pwm_home, &pwm_target);
    if (!Arm_Prepare(&grab_initial, &grab_servo4_initial)) return false; /* 1 初始位置 */
    if (!Arm_Move(2U, &grab_rotate, NULL)) return false;      /* 2  旋转 */
    if (!Arm_Move(3U, &grab_reach, &grab_open)) return false;  /* 3  伸出并开爪 */
#if !ARM_BOOT_AXES_13_ONLY
#if ARM_USE_DCAR_VISION
    /* 仅第一次伸臂、开爪完成后对准。未确认停稳绝不下降。 */
    if (!Arm_CameraAlign()) return false;
#endif
    if (!Arm_Move(4U, &grab_lower, NULL)) return false;         /* 4  下降到位 */
    if (!Arm_Close(5U, &grab_close, &grab_servo4_on_close, 0U)) return false; /* 5 合爪并转舵机4 */
#endif
    return true;
}
#endif

