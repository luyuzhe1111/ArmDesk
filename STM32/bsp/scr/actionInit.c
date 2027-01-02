#include "actionInit.h"
#include "arm_motion.h"
#include <string.h>
#include "usart.h"
#include "tim.h"
#include "FSUS.h"
#include "Emm_V5.h"
#include "cmsis_os.h"
#include "maixcam.h"
#include "app_config.h"
#include "AIHMI.h"
#if ARM_USE_DCAR_VISION
#include "action.h"
#include "tuner.h"
#endif

#define MATERIAL_PLATE_SERVO_ID 1U
#define RADAR_PLATE_SERVO_ID 2U
#define PLATE_MOVE_TIME_MS 500U
#define RADAR_PLATE_INITIAL_ANGLE_DEG 0.0f

/* 仅用于旧版 action_Init / servo_set。独立抓放使用下方的 PWM_SERVO 参数。 */
#define GRIPPER_CLOSE_PULSE_US 1500U
#define GRIPPER_OPEN_PULSE_US  2500U
#define GRIPPER_MOVE_TIME_MS    500U

#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED
/* PC9 定位舵机的全行程为 500～2500 us 对应 0～270°。 */
#define PWM_SERVO_MIN_US     500U
#define PWM_SERVO_MAX_US    2500U
#define PWM_SERVO_SPAN_DEG  270.0f

/* 剩余时间为 0 时中断不改 PWM。启动前完成两次换算，中断内只用整数。 */
static volatile struct {
    uint32_t home_us;
    uint32_t target_us;
    uint32_t hold_ms;
    uint32_t remaining_ms;
} s_pwm;

static uint32_t PwmServo_PulseUs(float degrees)
{
    return PWM_SERVO_MIN_US + (uint32_t)(degrees * (PWM_SERVO_MAX_US - PWM_SERVO_MIN_US)
                                         / PWM_SERVO_SPAN_DEG + 0.5f);
}

static void PwmServo_SetPulse(uint32_t pulse_us)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse_us);
    g_arm_boot_test.pwm_target_us = pulse_us;
}

void ArmPwmServo_StartCycle(const ArmServo *home, const ArmServo *target)
{
    if (!home || !target || !home->time_ms || !target->time_ms ||
        !(home->degrees >= 0.0f && home->degrees <= PWM_SERVO_SPAN_DEG) ||
        !(target->degrees >= 0.0f && target->degrees <= PWM_SERVO_SPAN_DEG)) {
        Error_Handler();
        return;
    }
    s_pwm.remaining_ms = 0U;
    s_pwm.home_us = PwmServo_PulseUs(home->degrees);
    s_pwm.target_us = PwmServo_PulseUs(target->degrees);
    s_pwm.hold_ms = target->time_ms;
    /* 先装载初始位置，使 PC9 第一帧就输出正确的脉宽。 */
    PwmServo_SetPulse(s_pwm.home_us);
    if (HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE) != HAL_OK ||
        (!(htim3.Instance->CCER & TIM_CCER_CC4E) && HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)) {
        Error_Handler();
        return;
    }
    s_pwm.remaining_ms = home->time_ms;
}

void ArmPwmServo_Tick1ms(void)
{
    if (s_pwm.remaining_ms == 0U) return;
    if (--s_pwm.remaining_ms != 0U) return;

    /* 第一次到时切换到目标，并开始计算保持时间。第二次到时回位并结束计时。 */
    if (s_pwm.hold_ms != 0U) {
        PwmServo_SetPulse(s_pwm.target_us);
        s_pwm.remaining_ms = s_pwm.hold_ms;
        s_pwm.hold_ms = 0U;
    } else {
        PwmServo_SetPulse(s_pwm.home_us);
    }
}
#endif

/* ======================== 软件模拟串口驱动 HTS 舵机 ========================

 */
#define SOFT_SERVO_PORT        GPIOC
#define SOFT_SERVO_PIN         GPIO_PIN_10
#define SOFT_SERVO_BIT_US      8U

/* DWT 周期计数器做微秒延时，不依赖 SysTick，关中断期间也能用。 */
static void SoftServo_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);

    while ((DWT->CYCCNT - start) < ticks) {
        __NOP();
    }
}

static void SoftServo_Init(void)
{
    GPIO_InitTypeDef init;

    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* 使能 DWT 周期计数器，用于 SoftServo_DelayUs。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* PC10 从 UART4_TX 复用的引脚改回普通推挽输出。 */
    init.Pin = SOFT_SERVO_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_PULLUP;
    init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(SOFT_SERVO_PORT, &init);

    /* 总线空闲电平为高。 */
    SOFT_SERVO_PORT->BSRR = SOFT_SERVO_PIN;
}

static void SoftServo_SendByte(uint8_t data)
{
    uint8_t i;

    __disable_irq();

    /* 起始位：拉低一位时间。BSRR 低 16 位置位=输出高，高 16 位置位=输出低。 */
    SOFT_SERVO_PORT->BSRR = (uint32_t)SOFT_SERVO_PIN << 16;
    SoftServo_DelayUs(SOFT_SERVO_BIT_US);

    for (i = 0U; i < 8U; ++i) {
        if ((data & 0x01U) != 0U) {
            SOFT_SERVO_PORT->BSRR = SOFT_SERVO_PIN;
        } else {
            SOFT_SERVO_PORT->BSRR = (uint32_t)SOFT_SERVO_PIN << 16;
        }
        SoftServo_DelayUs(SOFT_SERVO_BIT_US);
        data >>= 1;
    }

    /* 停止位：拉高。 */
    SOFT_SERVO_PORT->BSRR = SOFT_SERVO_PIN;
    SoftServo_DelayUs(SOFT_SERVO_BIT_US);

    __enable_irq();
}

/* 按 HTS 协议下发一帧：55 55 id 07 01 posL posH timeL timeH 校验。 */
static uint16_t SoftServo_SetAngle(uint8_t id, float angle_deg, uint16_t time_ms)
{
    uint8_t frame[10];
    uint16_t position;
    uint8_t checksum = 0U;
    uint8_t i;

    if (angle_deg < 0.0f) {
        angle_deg = 0.0f;
    } else if (angle_deg > HTS_MAX_ANGLE_DEG) {
        angle_deg = HTS_MAX_ANGLE_DEG;
    }
    position = (uint16_t)(angle_deg * HTS_MAX_POSITION / HTS_MAX_ANGLE_DEG);

    frame[0] = 0x55U;
    frame[1] = 0x55U;
    frame[2] = id;
    frame[3] = 7U;
    frame[4] = 1U;
    frame[5] = (uint8_t)(position & 0xFFU);
    frame[6] = (uint8_t)(position >> 8);
    frame[7] = (uint8_t)(time_ms & 0xFFU);
    frame[8] = (uint8_t)(time_ms >> 8);
    for (i = 2U; i < 9U; ++i) {
        checksum += frame[i];
    }
    frame[9] = (uint8_t)(~checksum);

    for (i = 0U; i < 10U; ++i) {
        SoftServo_SendByte(frame[i]);
    }
    return position;
}

// 三个物料槽先用 0° 联调通信，实测定位后分别填写绝对角度。
static const float s_material_slot_angle_deg[3] = {0.0f, 0.0f, 0.0f};

HAL_StatusTypeDef MaterialPlate_SetAngle(float angle_deg, uint16_t time_ms)
{
    return HTS_Servo_SetAngle(MATERIAL_PLATE_SERVO_ID, angle_deg, time_ms);
}

HAL_StatusTypeDef RadarPlate_SetAngle(float angle_deg, uint16_t time_ms)
{
    return HTS_Servo_SetAngle(RADAR_PLATE_SERVO_ID, angle_deg, time_ms);
}

void action_Init(void)
{
    /* 上电先让夹爪松开。CH4 启用了比较值预装载，先触发更新事件，
     * 再开启 PWM，让 PC9 从第一帧就输出设定的脉宽。 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, GRIPPER_OPEN_PULSE_US);
    if (HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE) != HAL_OK ||
        (!(htim3.Instance->CCER & TIM_CCER_CC4E) && HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)) {
        Error_Handler();
    }

    // 两个转盘共用 UART4 的 PC10 单线总线。
    Plate(1U);
    (void)RadarPlate_SetAngle(RADAR_PLATE_INITIAL_ANGLE_DEG, PLATE_MOVE_TIME_MS);
    // 伸缩轴新地址为 2，启动时仍使用原先的收回位置 1300。
    ZDT_set(ARM_EXTEND_STEPPER_ID, 1300U);
    HAL_Delay(PLATE_MOVE_TIME_MS);
    ZDT_set(ARM_LIFT_STEPPER_ID, 0U);
    Maixcam_setmode(1U);
    HAL_Delay(300U);
}

void ser_set(float angle_set, uint16_t time)
{
    // 旧动作在这里传入原机械臂舵机的角度。新旋转步进轴的零点和位置待标定。
    (void)angle_set;
    (void)time;
}

void ZDT_set(uint8_t id, uint16_t num)
{
    // 原来的升降、伸缩位置标定仍以脉冲数计。两个轴的运动方向沿用原配置。
    if (id == ARM_LIFT_STEPPER_ID) {
        Emm_V5_Pos_Control(id, 1U, 230U, 240U, num, true, false);
    } else if (id == ARM_EXTEND_STEPPER_ID) {
        Emm_V5_Pos_Control(id, 0U, 230U, 240U, num, true, false);
    }
}

void ZDT_set2(uint8_t id, uint16_t num)
{
    // 加工区取回物料时沿用较快的步进速度，地址和目标含义与 ZDT_set 相同。
    if (id == ARM_LIFT_STEPPER_ID) {
        Emm_V5_Pos_Control(id, 1U, 550U, 240U, num, true, false);
    } else if (id == ARM_EXTEND_STEPPER_ID) {
        Emm_V5_Pos_Control(id, 0U, 550U, 240U, num, true, false);
    }
}

/*
 * 旋转轴单独调试入口。只对 USART3 上的 ID 3 发绝对位置命令。
 * direction 为驱动器方向位（0 或 1），target_pulses 从驱动器零点算起，
 * rpm 是电机转速，不是原舵机接口的动作时间。零点和方向由实物标定。
 */
void ArmRotate_SetPulse(uint8_t direction, uint32_t target_pulses, uint16_t rpm)
{
    if (direction <= 1U && rpm != 0U) {
        Emm_V5_Pos_Control(ARM_ROTATE_STEPPER_ID, direction, rpm, 240U,
                           target_pulses, true, false);
    }
}

void servo_set(uint16_t num)
{
    uint16_t pulse_us;

    // 沿用抓放流程的参数约定。1 夹紧，2 松开，其他值保持当前位置。
    switch (num) {
    case 1U:
        pulse_us = GRIPPER_CLOSE_PULSE_US;
        break;
    case 2U:
        pulse_us = GRIPPER_OPEN_PULSE_US;
        break;
    default:
        return;
    }

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse_us);
    // 给舵机留出原来的动作时间，随后才继续机械臂抓放。
    osDelay(GRIPPER_MOVE_TIME_MS);
}
 
void Plate(uint16_t num)
{
    // 动作层以 1～3 表示车载槽号，这里转换为物料转盘舵机的绝对角度。
    if (num >= 1U && num <= 3U) {
        (void)MaterialPlate_SetAngle(s_material_slot_angle_deg[num - 1U], PLATE_MOVE_TIME_MS);
    }
}

/* ==========================================================================
 * 上电机械臂三轴自检
 * 独立视觉抓放从 FreeRTOS 主任务进入。固定抓放和原自检仍在调度器启动前调用。
 * 电机不动时先看 g_arm_boot_test：found_mask 判断通信，step 判断卡在哪一步。
 * ========================================================================== */
#if APP_ARM_BOOT_TEST_ENABLED

volatile ArmBootTest_Debug_t g_arm_boot_test;

/* USART3 由上电动作独占，921600 8N1 每字节约 10.85 us。
 * 直接轮询 SR/DR，避免每字节重复进入 HAL 收包流程。出错后从下一字节找帧头。
 * 0x36 应答为地址、命令、符号、大端 4 字节幅值和 0x6B 结束字节。 */
static uint8_t ArmBootTest_ReadPos(uint8_t addr, int64_t *count)
{
    USART_TypeDef *uart = huart3.Instance;
    uint8_t query[3] = {addr, 0x36U, 0x6BU};
    uint8_t frame[8], used = 0U;
    uint32_t started, flags, magnitude;
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;

    /* F407 先读 SR 后读 DR，清掉之前的命令应答及其溢出标志。 */
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    if (HAL_UART_Transmit(&huart3, query, sizeof(query), 2U) != HAL_OK) return 0U;

    started = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - started) < ARM_BOOT_TEST_PROBE_TIMEOUT_MS) {
        flags = uart->SR;
        if ((flags & errors) != 0U) {
            (void)uart->DR;
            ++g_arm_boot_test.uart_errors;
            used = 0U;
            continue;
        }
        if (!(flags & USART_SR_RXNE)) continue;
        frame[used++] = (uint8_t)uart->DR;
        if (used < sizeof(frame)) continue;
        if (frame[0] == addr && frame[1] == 0x36U && frame[2] <= 1U && frame[7] == 0x6BU) {
            magnitude = ((uint32_t)frame[3] << 24) | ((uint32_t)frame[4] << 16) |
                        ((uint32_t)frame[5] << 8)  | (uint32_t)frame[6];
            *count = frame[2] ? -(int64_t)magnitude : (int64_t)magnitude;
            return 1U;
        }
        /* 回显、残帧、错误地址都只滑过一字节，保留后面可能已有的帧头。 */
        memmove(frame, frame + 1U, sizeof(frame) - 1U);
        --used;
    }
    return 0U;
}

#if ARM_BOOT_GRAB_ENABLED
#define GRIPPER_ID ARM_SERVO1_COMMAND_ID
#define TRAY_ID    ARM_SERVO4_COMMAND_ID

static uint32_t step_started;
static uint8_t moved_mask;

static void BeginStep(uint8_t step)
{
    step_started = HAL_GetTick();
    g_arm_boot_test.step = step;
}

static bool EndStep(void)
{
    if (g_arm_boot_test.step < 13U) {
        g_arm_boot_test.step_ms[g_arm_boot_test.step] = HAL_GetTick() - step_started;
    }
    return true;
}

static void MissedRead(void)
{
    if (g_arm_boot_test.step < 13U) ++g_arm_boot_test.read_misses[g_arm_boot_test.step];
}

static bool StopAxes(void)
{
#if ARM_BOOT_AXES_13_ONLY
    HAL_StatusTypeDef first = Emm_V5_Stop_Now(ARM_ROTATE_STEPPER_ID, false);
    HAL_Delay(5U);
    return Emm_V5_Stop_Now(ARM_LIFT_STEPPER_ID, false) == HAL_OK && first == HAL_OK;
#else
    return Emm_V5_Stop_Now(0U, false) == HAL_OK;
#endif
}

static bool FailStep(uint8_t axis, uint8_t servo, ArmFault reason)
{
    static const char *const why[] = {
        "OK", "START_RX", "MOTOR_TX", "MOVE_RX", "NOT_SETTLED",
        "FEEDBACK", "RANGE", "TX", "BAD_PARAM", "VISION"
    };
    const char *phase;
    g_arm_boot_test.fault_axis = axis;
    g_arm_boot_test.fault_servo = servo;
    g_arm_boot_test.fault_reason = reason;
    EndStep();
    if (servo == 0U) (void)StopAxes();
#if ARM_BOOT_AXES_13_ONLY
    phase = "AXES13";
#else
    phase = reason == ARM_VISION_FAILED ? "ALIGN" : g_arm_boot_test.returning ? "RETURN" :
            (g_arm_boot_test.step < 6U ? "GRAB" : "PLACE");
#endif
    AIHMI_printf("%s STOP step=%u %s=%u %s placed=%u\r\n", phase, (unsigned)g_arm_boot_test.step,
                 servo ? "servo" : "axis", (unsigned)(servo ? servo : axis), why[reason],
                 (unsigned)g_arm_boot_test.placed_count);
    return false;
}

static bool ValidServo(const ArmServo *s)
{
    return s && s->degrees >= 0.0f && s->degrees <= HTS_MAX_ANGLE_DEG && s->time_ms > 0U;
}

/* 三轮抓放始终使用 PC10 软件发令，不切换 UART4。记录的是指令值。 */
static void SendArmServo(uint8_t id, const ArmServo *s)
{
    uint16_t position = SoftServo_SetAngle(id, s->degrees, s->time_ms);
    if (id == GRIPPER_ID) g_arm_boot_test.servo1_target_pos = position;
    if (id == TRAY_ID) g_arm_boot_test.servo4_target_pos = position;
}

#if ARM_USE_DCAR_VISION
/* 主任务中阻塞，期间只让底盘微调。失败保留第 13 步，机械臂保持开爪。 */
bool Arm_CameraAlign(void)
{
    VisualPosition_Result_t result;
    BeginStep(13U);
    g_arm_boot_test.camera_locked = 0U;
    result = VisualPosition_Run(g_arm_vision.target_x, g_arm_vision.target_y,
                                VISUAL_HOLD_HEADING, tune_v.tol,
                                ARM_CAMERA_LOCK_TIMEOUT_MS);
    g_arm_boot_test.vision_ms = HAL_GetTick() - step_started;
    g_arm_boot_test.vision_result = (uint8_t)result;
    if (result != VISUAL_POSITION_OK) return FailStep(0U, 0U, ARM_VISION_FAILED);
    g_arm_boot_test.camera_locked = 1U;
    return EndStep();
}
#endif

/* 只重试位置查询，绝不重发相对位移。正常收到起点就返回。 */
static bool ReadOrigin(uint8_t id, int64_t *pos, uint32_t window)
{
    uint32_t start = HAL_GetTick();
    for (;;) {
        if (ArmBootTest_ReadPos(id, pos)) return Tune_Service();
        MissedRead();
        if ((uint32_t)(HAL_GetTick() - start) + ARM_RETRY_GAP_MS >= window) return false;
        if (!Tune_Wait(ARM_RETRY_GAP_MS)) return false;
    }
}

bool Arm_Prepare(const ArmServo *initial, const ArmServo *servo4_initial)
{
    static const uint8_t axes[] = {
        ARM_ROTATE_STEPPER_ID, ARM_LIFT_STEPPER_ID,
#if !ARM_BOOT_AXES_13_ONLY
        ARM_EXTEND_STEPPER_ID,
#endif
    };
    uint8_t i, id = 0U;
    int64_t pos;
    uint32_t ready_started;
    BeginStep(1U);
    moved_mask = 0U;
    tune_axis = 0U;
    if (!ValidServo(initial) || !ValidServo(servo4_initial))
        return FailStep(0U, !ValidServo(servo4_initial) ? TRAY_ID : GRIPPER_ID,
                        ARM_BAD_PARAM);
    SoftServo_Init();
    if (!Tune_Wait(300U)) return false;
    if (!StopAxes()) return FailStep(0U, 0U, ARM_MOTOR_TX);
    /* 先给舵机 4 发初始位置，再给舵机 1 发令。各自的总线 ID 由 app_config.h 映射。 */
    SendArmServo(TRAY_ID, servo4_initial);
    if (!Tune_Wait(servo4_initial->time_ms)) return false;
    SendArmServo(GRIPPER_ID, initial);
    if (!Tune_Wait(initial->time_ms)) return false;
    for (i = 0U; i < sizeof(axes); ++i) {
        if (Emm_V5_En_Control(axes[i], true, false) != HAL_OK)
            return FailStep(axes[i], 0U, ARM_MOTOR_TX);
        if (!Tune_Wait(10U)) return false;
    }
    /* 允许驱动器延迟就绪，同一轮必须读到全部起点。 */
    ready_started = HAL_GetTick();
    for (;;) {
        g_arm_boot_test.found_mask = 0U;
        for (i = 0U; i < sizeof(axes); ++i) {
            id = axes[i];
            g_arm_boot_test.tried_mask |= (uint8_t)(1U << (id - 1U));
            if (!ReadOrigin(id, &pos, 65U)) break;
            g_arm_boot_test.count[id - 1U] = pos;
            g_arm_boot_test.found_mask |= (uint8_t)(1U << (id - 1U));
        }
        if (i == sizeof(axes)) return EndStep();
        if ((uint32_t)(HAL_GetTick() - ready_started) + ARM_BOOT_READY_RETRY_MS + 10U
            >= ARM_BOOT_READY_TIMEOUT_MS) return FailStep(id, 0U, ARM_START_RX);
        if (!Tune_Wait(ARM_BOOT_READY_RETRY_MS)) return false;
        if (Emm_V5_En_Control(id, true, false) != HAL_OK)
            return FailStep(id, 0U, ARM_MOTOR_TX);
        if (!Tune_Wait(10U)) return false;
    }
}

/* 保留短暂漏包前的到位记录。超差或有效回包间隔过长才清零。
 * 必须在本次读到有效且到位的位置后，才允许启动下一步。 */
static bool WaitMotor(uint8_t id, int64_t target, uint16_t servo_ms)
{
    uint32_t started = HAL_GetTick(), last_valid = started;
    uint8_t settled = 0U;
    uint32_t pause = ARM_POLL_MS;
    int64_t pos;
    while ((uint32_t)(HAL_GetTick() - started) < ARM_AXIS_TIMEOUT_MS) {
        uint32_t now;
        if (!Tune_Wait(pause)) return false;
        if (!ArmBootTest_ReadPos(id, &pos)) {
            MissedRead();
            pause = ARM_RETRY_GAP_MS;
            continue;
        }
        if (!Tune_Service()) return false;
        now = HAL_GetTick();
        pause = ARM_POLL_MS;
        ++g_arm_boot_test.valid_reads;
        g_arm_boot_test.last_count = pos;
        if ((uint32_t)(now - last_valid) > ARM_SAMPLE_GAP_MS) settled = 0U;
        last_valid = now;
        if (pos < target - ARM_TOLERANCE_COUNTS || pos > target + ARM_TOLERANCE_COUNTS) {
            settled = 0U;
            continue;
        }
        if (settled < ARM_SETTLED_SAMPLES) ++settled;
        if (settled >= ARM_SETTLED_SAMPLES && (uint32_t)(now - started) >= servo_ms)
            return EndStep();
    }
    return FailStep(id, 0U, (!g_arm_boot_test.valid_reads ||
                    (uint32_t)(HAL_GetTick() - last_valid) > ARM_SAMPLE_GAP_MS)
                    ? ARM_MOVE_RX : ARM_NOT_SETTLED);
}

bool Arm_Move(uint8_t step, const ArmMotor *motor, const ArmServo *sync_servo1)
{
    const uint8_t id = motor->id;
    const uint8_t dir = motor->degrees < 0.0f;
    const float degrees = dir ? -motor->degrees : motor->degrees;
    uint8_t mask;
    uint32_t pulses;
    int64_t start, delta, target;
    if (!Tune_Service()) return false;
    BeginStep(step);
    tune_axis = id;
    g_arm_boot_test.valid_reads = 0U;
    g_arm_boot_test.last_count = 0;
    g_arm_boot_test.target_count = 0;
    if (id < 1U || id > 3U || motor->rpm == 0U || motor->rpm > 5000U ||
        !(degrees * ARM_BOOT_TEST_PULSES_PER_REV / 360.0f < 4294967296.0f))
        return FailStep(id, 0U, ARM_BAD_PARAM);
    if (sync_servo1 && !ValidServo(sync_servo1)) return FailStep(0U, GRIPPER_ID, ARM_BAD_PARAM);
    mask = (uint8_t)(1U << (id - 1U));
    if (!(g_arm_boot_test.found_mask & mask)) return FailStep(id, 0U, ARM_BAD_PARAM);
    pulses = (uint32_t)(degrees * ARM_BOOT_TEST_PULSES_PER_REV / 360.0f + 0.5f);
    if (!pulses) return FailStep(id, 0U, ARM_BAD_PARAM);
    /* 首次运动以本轮上电起点为准。再动此轴或进入放置时重新取实际位置。 */
    if ((moved_mask & mask) || step >= 6U) {
        if (!ReadOrigin(id, &start, ARM_START_RETRY_MS)) return FailStep(id, 0U, ARM_START_RX);
    } else {
        start = g_arm_boot_test.count[id - 1U];
    }
    delta = ((int64_t)pulses * ARM_COUNTS_PER_REV + ARM_BOOT_TEST_PULSES_PER_REV / 2U)
            / ARM_BOOT_TEST_PULSES_PER_REV;
    target = start + (dir ? -delta : delta);
    g_arm_boot_test.last_count = start;
    g_arm_boot_test.target_count = target;
    if (!Tune_Wait(ARM_BUS_GAP_MS)) return false;
    if (Emm_V5_Pos_Control(id, dir, motor->rpm, motor->acc, pulses, false, false) != HAL_OK)
        return FailStep(id, 0U, ARM_MOTOR_TX);
    moved_mask |= mask;
    if (sync_servo1) SendArmServo(GRIPPER_ID, sync_servo1);
    if (!WaitMotor(id, target, sync_servo1 ? sync_servo1->time_ms : 0U)) return false;
    Tune_Position(id, g_arm_boot_test.last_count);
    tune_axis = 0U;
    return true;
}

#if !ARM_BOOT_AXES_13_ONLY
bool Arm_Close(uint8_t step, const ArmServo *servo1, const ArmServo *servo4_sync,
               uint32_t wait_before_ms)
{
    uint16_t move_ms;
    if (!Tune_Service()) return false;
    BeginStep(step);
    if (!ValidServo(servo1)) return FailStep(0U, GRIPPER_ID, ARM_BAD_PARAM);
    if (servo4_sync && !ValidServo(servo4_sync)) return FailStep(0U, TRAY_ID, ARM_BAD_PARAM);

    if (wait_before_ms && !Tune_Wait(wait_before_ms)) return false;
    SendArmServo(GRIPPER_ID, servo1);
    move_ms = servo1->time_ms;
    if (servo4_sync) {
        SendArmServo(TRAY_ID, servo4_sync);
        if (servo4_sync->time_ms > move_ms) move_ms = servo4_sync->time_ms;
    }
    if (!Tune_Wait(move_ms)) return false;
    return EndStep();
}

/* 第 10、11 步使用绝对角度。只等待配置的动作时间，不依赖 HTS 回包。 */
static bool TimedServoStep(uint8_t step, uint8_t id, const ArmServo *servo)
{
    if (!Tune_Service()) return false;
    BeginStep(step);
    if (!ValidServo(servo)) return FailStep(0U, id, ARM_BAD_PARAM);
    SendArmServo(id, servo);
    if (!Tune_Wait(servo->time_ms)) return false;
    return EndStep();
}

bool Arm_Release(uint8_t step, const ArmServo *servo1)
{
    return TimedServoStep(step, GRIPPER_ID, servo1);
}

bool Arm_Servo4(uint8_t step, const ArmServo *slot)
{
    return TimedServoStep(step, TRAY_ID, slot);
}
#endif

/* 只在第一轮执行上电初始化。回程结束时已在抓取点，后两轮直接等待、合爪。 */
void ArmBootGrab_Run(void)
{
#if !ARM_BOOT_AXES_13_ONLY
    uint8_t block;
#endif
    if (!Tune_Service() || !Arm_Grab()) return;
#if ARM_BOOT_AXES_13_ONLY
    g_arm_boot_test.step = 12U;
    AIHMI_printf("AXES13 DONE\r\n");
#else
    for (block = 1U; block <= tune_blocks; ++block) {
        AIHMI_printf("GRAB DONE block=%u\r\n", (unsigned)block);
        if (!Arm_Place()) return;
        g_arm_boot_test.placed_count = block;
        AIHMI_printf("PLACE DONE block=%u\r\n", (unsigned)block);
        if (block == tune_blocks) break;

        g_arm_boot_test.returning = 1U;
        if (!Arm_ReturnForNext(block)) return;
        g_arm_boot_test.returning = 0U;
        if (!Arm_GrabNext()) return;
    }
    g_arm_boot_test.step = 12U;
#endif
}

/* 单轴试车复用多圈位置与到位判据。只记录软件参考点，不写驱动器零位。 */
void Tune_CancelPWM(void)
{
    s_pwm.remaining_ms = 0U;
    s_pwm.hold_ms = 0U;
}

bool Tune_Axis(uint8_t id, char op, int32_t pulse, uint16_t rpm, uint8_t acc)
{
    static int64_t mark[3];
    static uint8_t valid;
    int64_t pos, diff, target;
    uint8_t mask = 1U << (id - 1U);
    tune_axis = id;
    if (!ReadOrigin(id, &pos, 200U)) return FailStep(id, 0U, ARM_START_RX);
    if (op == 'Z') {mark[id-1U] = pos; valid |= mask;}
    Tune_Position(id, pos);
    if (op == 'Z' || op == 'P') return true;
    if (op == 'H') {
        if (!(valid & mask)) return false;
        diff = mark[id-1U] - pos;
        pulse = (int32_t)((diff * ARM_BOOT_TEST_PULSES_PER_REV + (diff < 0 ? -32768 : 32768)) / 65536);
        if (!pulse) return true;
    }
    if (pulse < -6400 || pulse > 6400 || !pulse) return false;
    if (!Tune_Service() || Emm_V5_En_Control(id, true, false) != HAL_OK) return false;
    if (!Tune_Wait(15U)) return false;
    target = pos + ((int64_t)pulse * 65536 + (pulse < 0 ? -1600 : 1600)) / 3200;
    g_arm_boot_test.last_count = pos;
    g_arm_boot_test.target_count = target;
#if ARM_USE_DCAR_VISION
    /* VJOG 仅用于本轮在物料区确认后的第一次下降，普通 JOG 的协议保持不变。 */
    if (op == 'V' && (pulse >= 0 || !Tune_VerifyLower(id, pos))) {
        if (g_visual.result == VISUAL_CAMERA_LOST) return false; /* 再确认停稳后跳过 */
        return FailStep(id, 0U, ARM_VISION_FAILED);
    }
#endif
    BeginStep(14U);
    if (Emm_V5_Pos_Control(id, pulse < 0, rpm, acc, pulse < 0 ? -pulse : pulse, false, false) != HAL_OK)
        return FailStep(id, 0U, ARM_MOTOR_TX);
    if (!WaitMotor(id, target, 0U)) return false;
    Tune_Position(id, g_arm_boot_test.last_count);
    return true;
}

bool Tune_Servo(uint8_t id, int32_t deg10, uint16_t ms)
{
    ArmServo v;
    v.degrees = deg10 * 0.1f;
    v.time_ms = ms;
    if (!Tune_Service()) return false;
    BeginStep(15U);
    if (id == 9U) {
        Tune_CancelPWM();
        PwmServo_SetPulse(PwmServo_PulseUs(v.degrees));
        if (!(htim3.Instance->CCER & TIM_CCER_CC4E)) {
            if (HAL_TIM_GenerateEvent(&htim3,TIM_EVENTSOURCE_UPDATE)!=HAL_OK ||
                HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4)!=HAL_OK) return false;
        }
    } else {
        SoftServo_Init();
        SendArmServo(id == 1U ? GRIPPER_ID : TRAY_ID, &v);
    }
    return Tune_Wait(ms);
}
#endif /* ARM_BOOT_GRAB_ENABLED */


/* 下面这些诊断辅助函数只服务于"完整自检"模式。
 * 单轴模式只需要上面的 ReadPos，其余排除掉避免未引用告警。
 * 想恢复总线排查，把 ARM_BOOT_TEST_SIMPLE_SPIN 改成 0 即可。
 */
#if !ARM_BOOT_TEST_SIMPLE_SPIN

/* 改 USART3 波特率。Init 结构已经在 MX_USART3_UART_Init 里填好，只换波特率。 */
static void ArmBootTest_SetBaud(uint32_t baud)
{
    huart3.Init.BaudRate = baud;
    (void)HAL_UART_Init(&huart3);
}

/* USART3 内部单线回环自检：把 CR3 的 HDSEL 置 1，TX 与接收端在片内直连，
 * 发什么应该立刻收回什么，完全不依赖外部接线。
 * 通过说明 MCU 的 USART3 外设和固件通路正常，问题只能在外面；
 * 不通过说明是引脚配置或芯片侧问题。
 */
static uint8_t ArmBootTest_Loopback(void)
{
    static const uint8_t pattern[4] = {0xA5U, 0x5AU, 0x3CU, 0xC3U};
    uint32_t cr3_backup = huart3.Instance->CR3;
    uint8_t rx;
    uint8_t i;
    uint8_t ok = 1U;

    SET_BIT(huart3.Instance->CR3, USART_CR3_HDSEL);

    for (i = 0U; i < 4U; ++i) {
        uint8_t tx = pattern[i];
        rx = 0U;
        if (HAL_UART_Transmit(&huart3, &tx, 1U, 2U) != HAL_OK) { ok = 0U; break; }
        if (HAL_UART_Receive(&huart3, &rx, 1U, 2U) != HAL_OK) { ok = 0U; break; }
        if (rx != tx) { ok = 0U; break; }
    }

    huart3.Instance->CR3 = cr3_backup;
    return ok;
}

/* 在当前波特率下扫描 1~8 号地址，只读位置不动作。 */
static void ArmBootTest_ScanAtCurrentBaud(void)
{
    uint8_t addr;

    g_arm_boot_test.found_mask = 0U;
    g_arm_boot_test.tried_mask = 0U;
    for (addr = 1U; addr <= ARM_BOOT_TEST_SCAN_MAX; ++addr) {
        int64_t count = 0;
        g_arm_boot_test.tried_mask |= (uint8_t)(1U << (addr - 1U));
        if (ArmBootTest_ReadPos(addr, &count) != 0U) {
            g_arm_boot_test.found_mask |= (uint8_t)(1U << (addr - 1U));
            g_arm_boot_test.count[addr - 1U] = count;
        }
    }
}

/* 依次尝试几种波特率，第一个有应答的固定下来。
 * 全部无应答时回到默认波特率，保证后续流程不受影响。
 */
static uint8_t ArmBootTest_FindBaud(void)
{
    static const uint32_t bauds[ARM_BOOT_TEST_BAUD_COUNT] = {
        921600U, 115200U, 57600U, 38400U
    };
    uint8_t i;

    for (i = 0U; i < ARM_BOOT_TEST_BAUD_COUNT; ++i) {
        ArmBootTest_SetBaud(bauds[i]);
        g_arm_boot_test.baud_tried = (uint32_t)(i + 1U);
        ArmBootTest_ScanAtCurrentBaud();
        if (g_arm_boot_test.found_mask != 0U) {
            g_arm_boot_test.baud = bauds[i];
            return 1U;
        }
    }

    ArmBootTest_SetBaud(ARM_BOOT_TEST_BAUD_DEFAULT);
    g_arm_boot_test.baud = 0U;
    return 0U;
}

/* 发一条绝对位置指令，然后按估算时间等它走完。 */
static void ArmBootTest_Move(uint8_t id, uint8_t dir, uint32_t target_pulses,
                             uint32_t wait_ms)
{
    Emm_V5_Pos_Control(id, dir, ARM_BOOT_TEST_RPM, ARM_BOOT_TEST_ACC,
                       target_pulses, true, false);
    HAL_Delay(wait_ms);
    g_arm_boot_test.step++;
}

#endif /* !ARM_BOOT_TEST_SIMPLE_SPIN */

void ArmBootTest_Run(void)
{
    /* 舵机总线接 PC10，软件模拟串口发送（不是硬件 UART4）。
     * 上电先把 ID1、ID4 送到设定角度。
     */
    SoftServo_Init();
    SoftServo_SetAngle(ARM_SERVO1_COMMAND_ID, SERVO_ID1_BOOT_ANGLE_DEG, SERVO_BOOT_MOVE_TIME_MS);
    HAL_Delay(50U);

#if ARM_BOOT_TEST_SIMPLE_SPIN
    int64_t init_lift;
    int64_t init_extend;
#if ARM_BOOT_TEST_SPIN1_ENABLE || ARM_BOOT_TEST_SPIN2_ENABLE
    uint32_t target;
#endif

    /* 上电流程：
     *   1. 读两根轴的当前累计位置并记录（只读，不动电机）
     *   2. 两个动作开关都为 0 时不发任何运动指令
     * 动作开关置 1 时，才在记录位置的基础上按绝对位置模式走设定角度。
     */
    g_arm_boot_test.step = 1U;

    /* DCar 例程分支不初始化 USART3，这里按需补一次；
     * 工创流程分支已经初始化过，Instance 非空就跳过。
     */
    if (huart3.Instance == 0) {
        MX_USART3_UART_Init();
    }

    /* 先广播停止，清掉上电前可能残留的运动指令。 */
    Emm_V5_Stop_Now(0U, false);
    HAL_Delay(50U);

    /* 记录初始位置。0x36 只读累计位置，不会让电机动作。
     * 读不到时保持 0，此时等价于从驱动器零点算偏移。
     * found_mask 记录谁应答了：bit0=地址1(横轴)，bit1=地址2(竖轴)。
     */
    init_lift = 0;
    init_extend = 0;
    g_arm_boot_test.found_mask = 0U;
    if (ArmBootTest_ReadPos(ARM_LIFT_STEPPER_ID, &init_lift) != 0U) {
        g_arm_boot_test.found_mask |=
            (uint8_t)(1U << (ARM_LIFT_STEPPER_ID - 1U));
    }
    if (ArmBootTest_ReadPos(ARM_EXTEND_STEPPER_ID, &init_extend) != 0U) {
        g_arm_boot_test.found_mask |=
            (uint8_t)(1U << (ARM_EXTEND_STEPPER_ID - 1U));
    }
    g_arm_boot_test.count[0] = init_lift;
    g_arm_boot_test.count[1] = init_extend;
    g_arm_boot_test.step = 2U;

    /* 串口屏不通，这里直接把读到的位置按 ASCII 打到 USART1(PA9)。
     * 用 USB-TTL 的 RX 接 PA9、GND 共地、115200 8N1，上电即可看到。
     * 数值就是驱动器内部的累计脉冲，和 0x36 读回来的完全一致。
     */
    AIHMI_printf("\r\n==== ARM POSITION ====\r\n");
    AIHMI_printf("LIFT addr1 = %d\r\n", (int)init_lift);
    AIHMI_printf("EXT  addr2 = %d\r\n", (int)init_extend);
    AIHMI_printf("found_mask = 0x%X\r\n", (unsigned)g_arm_boot_test.found_mask);
    AIHMI_printf("=====================\r\n");

#if ARM_BOOT_TEST_SPIN1_ENABLE
    /* 轴1（地址1，横轴）：目标 = 初始位置 ± 1067。 */
#if ARM_BOOT_TEST_SPIN1_DIR
    target = (uint32_t)(init_lift - (int64_t)ARM_BOOT_TEST_SPIN1_PULSES);
#else
    target = (uint32_t)(init_lift + (int64_t)ARM_BOOT_TEST_SPIN1_PULSES);
#endif
    Emm_V5_En_Control(ARM_LIFT_STEPPER_ID, true, false);
    HAL_Delay(10U);
    Emm_V5_Pos_Control(ARM_LIFT_STEPPER_ID, ARM_BOOT_TEST_SPIN1_DIR,
                       ARM_BOOT_TEST_SPIN_RPM, ARM_BOOT_TEST_SPIN_ACC,
                       target, true, false);
    HAL_Delay(ARM_BOOT_TEST_SPIN1_MS);
#endif

#if ARM_BOOT_TEST_SPIN2_ENABLE
    /* 轴2（地址2，竖轴）：目标 = 初始位置 ± 2133。 */
#if ARM_BOOT_TEST_SPIN2_DIR
    target = (uint32_t)(init_extend - (int64_t)ARM_BOOT_TEST_SPIN2_PULSES);
#else
    target = (uint32_t)(init_extend + (int64_t)ARM_BOOT_TEST_SPIN2_PULSES);
#endif
    Emm_V5_En_Control(ARM_EXTEND_STEPPER_ID, true, false);
    HAL_Delay(10U);
    Emm_V5_Pos_Control(ARM_EXTEND_STEPPER_ID, ARM_BOOT_TEST_SPIN2_DIR,
                       ARM_BOOT_TEST_SPIN_RPM, ARM_BOOT_TEST_SPIN_ACC,
                       target, true, false);
    HAL_Delay(ARM_BOOT_TEST_SPIN2_MS);
#endif
    g_arm_boot_test.step = 3U;
#else
    /* 先置 1，屏幕看到 step>=1 才能证明这段代码真的执行过。
     * 如果屏幕显示 0，说明根本没进这个函数（固件没烧进去或调用被裁掉）。
     */
    g_arm_boot_test.step = 1U;

    /* DCar 例程分支不初始化 USART3，这里按需补一次。
     * 工创流程分支已经初始化过，Instance 非空就直接跳过，避免重复初始化。
     */
    if (huart3.Instance == 0) {
        MX_USART3_UART_Init();
    }

    g_arm_boot_test.baud = 0U;
    g_arm_boot_test.baud_tried = 0U;
    g_arm_boot_test.found_mask = 0U;
    g_arm_boot_test.tried_mask = 0U;

    /* 步骤1：片内回环自检，不依赖外部接线，先证明 USART3 本身是好的。 */
    g_arm_boot_test.loopback_ok = ArmBootTest_Loopback();

    /* 步骤2：扫描波特率和地址。找到可用波特率后再继续，找不到也照常往下走，
     * 只是电机不会响应，屏幕上的 found_mask 会保持 0。
     */
    (void)ArmBootTest_FindBaud();
    g_arm_boot_test.step = 2U;

    /* 先广播停止，清掉上电前可能残留的运动指令。 */
    Emm_V5_Stop_Now(0U, false);
    HAL_Delay(100U);

    /* 步骤2：显式使能三个轴，排除驱动器上电未使能导致指令被忽略。 */
    Emm_V5_En_Control(ARM_LIFT_STEPPER_ID, true, false);
    HAL_Delay(5U);
    Emm_V5_En_Control(ARM_EXTEND_STEPPER_ID, true, false);
    HAL_Delay(5U);
    Emm_V5_En_Control(ARM_ROTATE_STEPPER_ID, true, false);
    HAL_Delay(5U);
    g_arm_boot_test.step = 2U;

    /* 步骤3/4：不管上次停在哪，先把伸缩收回、升降升到最高。
     * 这两个是安全位，先归位再测试，避免伸着臂、低着杆时直接往返撞机。
     */
    ArmBootTest_Move(ARM_EXTEND_STEPPER_ID, 0U, ARM_BOOT_TEST_EXTEND_SAFE,
                     ARM_BOOT_TEST_HOME_MS);
    ArmBootTest_Move(ARM_LIFT_STEPPER_ID, 1U, ARM_BOOT_TEST_LIFT_SAFE,
                     ARM_BOOT_TEST_HOME_MS);

    /* 步骤5/6：地址 1 升降往返。先降后升，看方向位是否和实际上下一致。 */
    ArmBootTest_Move(ARM_LIFT_STEPPER_ID, 1U, ARM_BOOT_TEST_LIFT_OUT,
                     ARM_BOOT_TEST_LIFT_MS);
    ArmBootTest_Move(ARM_LIFT_STEPPER_ID, 1U, ARM_BOOT_TEST_LIFT_SAFE,
                     ARM_BOOT_TEST_LIFT_MS);

    /* 步骤7/8：地址 2 伸缩往返。伸出去再收回，看地址和方向是否正确。 */
    ArmBootTest_Move(ARM_EXTEND_STEPPER_ID, 0U, ARM_BOOT_TEST_EXTEND_OUT,
                     ARM_BOOT_TEST_EXTEND_MS);
    ArmBootTest_Move(ARM_EXTEND_STEPPER_ID, 0U, ARM_BOOT_TEST_EXTEND_SAFE,
                     ARM_BOOT_TEST_EXTEND_MS);

    /* 步骤9/10：地址 3 旋转往返。零点和方向都没标定，只走一个小角度。 */
    ArmBootTest_Move(ARM_ROTATE_STEPPER_ID, ARM_BOOT_TEST_ROTATE_DIR,
                     ARM_BOOT_TEST_ROTATE_OUT, ARM_BOOT_TEST_ROTATE_MS);
    ArmBootTest_Move(ARM_ROTATE_STEPPER_ID, ARM_BOOT_TEST_ROTATE_DIR, 0U,
                     ARM_BOOT_TEST_ROTATE_MS);

    /* 步骤11/12：结束停在安全位，后续正常流程从这里继续。 */
    ArmBootTest_Move(ARM_EXTEND_STEPPER_ID, 0U, ARM_BOOT_TEST_EXTEND_SAFE,
                     ARM_BOOT_TEST_HOME_MS);
    ArmBootTest_Move(ARM_LIFT_STEPPER_ID, 1U, ARM_BOOT_TEST_LIFT_SAFE,
                     ARM_BOOT_TEST_HOME_MS);
#endif /* ARM_BOOT_TEST_SIMPLE_SPIN */
}

#else

/* 关掉开关时保留空实现，main.c 不用再套一层条件编译。 */
void ArmBootTest_Run(void)
{
}

#endif /* APP_ARM_BOOT_TEST_ENABLED */

