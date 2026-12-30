#ifndef __ACTIONINIT_H
#define __ACTIONINIT_H
#include <stdbool.h>
#include "main.h"
#include "app_config.h"

#define ARM_LIFT_STEPPER_ID   1U
#define ARM_EXTEND_STEPPER_ID 2U
#define ARM_ROTATE_STEPPER_ID 3U

void action_Init(void);
void Plate(uint16_t num);
HAL_StatusTypeDef MaterialPlate_SetAngle(float angle_deg, uint16_t time_ms);
HAL_StatusTypeDef RadarPlate_SetAngle(float angle_deg, uint16_t time_ms);
void ser_set(float angle_set, uint16_t time);
/* PC9 夹爪。1 夹紧，2 松开。用于任务中调用，每次动作等待 500 ms。 */
void servo_set(uint16_t num);
void ZDT_set(uint8_t id , uint16_t num);
void ZDT_set2(uint8_t id, uint16_t num);
void ArmRotate_SetPulse(uint8_t direction, uint32_t target_pulses, uint16_t rpm);
/* 上电三轴自检：按 地址扫描 -> 使能 -> 升降往返 -> 伸缩往返 -> 旋转往返 -> 安全位 执行。
 * 只在 APP_ARM_BOOT_TEST_ENABLED 为 1 时由 main.c 在调度器启动前调用一次。
 */
void ArmBootTest_Run(void);

/* 上电自检的调试快照，直接加 Keil Watch 观察 g_arm_boot_test。
 * 电机不动时先看 found_mask 和 step，能区分是通信没通还是卡在某一步。
 */
#if APP_ARM_BOOT_TEST_ENABLED
#if ARM_BOOT_GRAB_ENABLED
/* 双轴模式只执行电机 3、1 和舵机 1 开爪，完整模式继续抓取和放置。 */
void ArmBootGrab_Run(void);
/* 由 TIM6 中断每毫秒调用一次。 */
void ArmPwmServo_Tick1ms(void);
#endif
typedef enum {
    ARM_OK, ARM_START_RX, ARM_MOTOR_TX, ARM_MOVE_RX, ARM_NOT_SETTLED,
    ARM_SERVO_RX, ARM_SERVO_RANGE, ARM_SERVO_TX, ARM_BAD_PARAM, ARM_VISION_FAILED
} ArmFault;

typedef struct {
    uint32_t step;       /* 1=初始化，2=电机3，3=电机1和开爪，4~11=抓放或回程，12=全部完成，13=视觉对准。 */
    uint32_t baud;       /* 有应答的波特率，0 表示四种波特率全部无应答。 */
    uint32_t baud_tried; /* 已尝试的波特率个数，用来判断扫描是否跑完。 */
    uint8_t loopback_ok; /* 1=USART3 内部单线回环自检通过，说明外设本身能收发。 */
    uint8_t found_mask;  /* bit0=地址1 ... bit7=地址8，为 1 表示该地址回了 0x36。 */
    uint8_t tried_mask;  /* 双轴为 0x05，完整抓放为 0x07，完整扫描为 0xFF。 */
    uint8_t fault_axis;  /* 发生故障的步进电机地址，0 表示无步进电机故障。 */
    int64_t count[8];    /* 各地址读回的累计位置，未应答保持 0。 */
    uint8_t fault_servo; /* 参数无效时记录总线 ID。 */
    uint16_t servo1_target_pos; /* 夹爪最近发送的 HTS 目标位置，无回读。 */
    int32_t servo4_target_pos; /* 转盘最近发送的 HTS 目标位置，无回读。 */
    ArmFault fault_reason;         /* 例如 ARM_START_RX 表示未读到本段起点。 */
    uint32_t step_ms[13];          /* 下标 1~12，记录各步最近一次耗时（ms）。 */
    uint32_t read_misses[13];      /* 每步未收到有效位置的查询次数，不等于丢失字节数。 */
    uint32_t uart_errors;          /* 位置回读期间的溢出、帧、噪声或奇偶错误次数。 */
    uint32_t valid_reads;          /* 最近一段位移发出后的有效回包次数。 */
    int64_t last_count;            /* 最近一次有效电机位置，单位为编码器计数。 */
    int64_t target_count;          /* 最近一段位移的目标位置。 */
    uint8_t camera_locked;         /* 1=连续有效帧且底盘已停稳。 */
    uint8_t camera_color;          /* 最近有效相机帧的颜色码。 */
    uint16_t camera_x_px;
    uint16_t camera_y_px;
    uint32_t camera_frame_count;
    int32_t camera_error_x_px;
    int32_t camera_error_y_px;
    uint32_t pwm_target_us;    /* PC9 持续输出的目标脉宽，无实际角度反馈。 */
    uint8_t placed_count;     /* 松爪指令等待结束的次数，0~3，不检测落物。 */
    uint8_t returning;        /* 1=回程，电机沿用放置步骤号，顺序相反。 */
    uint32_t vision_ms;         /* 步骤 13 独立计时，原有诊断字段偏移不变。 */
    uint8_t vision_result;      /* VisualPosition_Result_t，详见 action.h。 */
} ArmBootTest_Debug_t;

extern volatile ArmBootTest_Debug_t g_arm_boot_test;
#endif
#endif 
