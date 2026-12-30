#ifndef CHASSIS_RUNTIME_H
#define CHASSIS_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_nav.h"

typedef enum {
    CHASSIS_RUNTIME_NOT_READY = 0,
    CHASSIS_RUNTIME_IDLE,
    CHASSIS_RUNTIME_RUNNING,
    CHASSIS_RUNTIME_DONE,
    CHASSIS_RUNTIME_FAULT
} ChassisRuntime_Status_t;

typedef enum {
    CHASSIS_RUNTIME_FAULT_NONE = 0,
    CHASSIS_RUNTIME_FAULT_QUEUE_CREATE,
    CHASSIS_RUNTIME_FAULT_NAVIGATION,
    CHASSIS_RUNTIME_FAULT_ODOM_LOST,
    CHASSIS_RUNTIME_FAULT_TASK_REJECTED,
    CHASSIS_RUNTIME_FAULT_TASK_TIMEOUT,
    CHASSIS_RUNTIME_FAULT_SETTLE_TIMEOUT,
    CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED
} ChassisRuntime_Fault_t;

/* 转向采用“位置脉冲粗转 -> PD微调”的连续衔接控制。 */
typedef enum {
    CHASSIS_TURN_PHASE_NONE = 0,
    CHASSIS_TURN_PHASE_COARSE,
    CHASSIS_TURN_PHASE_SETTLE, /* 保留旧调试编号，当前正常流程不再进入。 */
    CHASSIS_TURN_PHASE_FINE
} ChassisRuntime_TurnPhase_t;

/* 底盘调试快照，可直接加入 Keil Watch。保留原导航状态字段，供路径跟随使用。 */
typedef struct {
    ChassisRuntime_Status_t status;
    ChassisRuntime_Fault_t fault;
    uint8_t nav_initialized;
    uint8_t encoder_valid_mask;
    uint8_t command_queue_ready;
    uint8_t encoder_query_enabled;
    uint32_t cycle_count;
    uint32_t overrun_count;
    uint32_t bus_time_ms;
    uint32_t active_sequence;
    uint32_t completed_sequence;
    uint8_t dcar_task_command;     /* 0x63原地转向；0x64直线。 */
    uint8_t dcar_task_ack_phase;   /* 'A'=入队受理，'D'=动作结束。 */
    uint8_t dcar_task_notice;      /* 保留车端 notice 原值；没有回包时为0。 */
    const char *dcar_queue_error;  /* DFLink 最近一次故障的原始文字，供 Watch 查看。 */
    uint32_t dcar_linear_ms;      /* 直线指令运行和等待其状态的时间。 */
    uint32_t dcar_arc_ms;
    float dcar_straight_peak_mm_s; /* 普通长直道里程计实测速率。 */
    int64_t motor_count[CHASSIS_NAV_WHEEL_COUNT];
    float imu_yaw_deg;
    uint8_t imu_valid;
    ChassisRuntime_TurnPhase_t turn_phase;
    uint8_t coarse_stable_cycles;
    uint8_t coarse_direction;
    uint8_t coarse_handoff_early;
    uint32_t coarse_pulse_count;
    uint32_t coarse_guard_ms;
    uint32_t turn_phase_elapsed_ms;
    float turn_target_yaw_deg;
    float turn_error_deg;
    ChassisNav_Output_t output;
    ChassisNav_State_t nav;
} ChassisRuntime_State_t;

extern ChassisRuntime_State_t g_chassis_runtime;

/* 上电联调用。循环执行每圈四段动作，遇到错误取消队列后返回。 */
void DCar_RunDemo(void);

uint8_t ColorToCameraMode(uint8_t color);

/* 底盘地图联调初始化。调用前应启动 DCar 串口、订阅里程计。 */
bool ChassisRuntime_Create(void);

typedef enum {
    CHASSIS_QUEUE_WAIT,
    CHASSIS_QUEUE_READY,
    CHASSIS_QUEUE_ERROR
} ChassisRuntime_QueueResult_t;

/* 停车后逐周期确认车端空队列。WAIT 期间保持停车，继续轮询里程计。 */
ChassisRuntime_QueueResult_t ChassisRuntime_ReopenQueueStep(void);

/* 地图联调由主任务轮询里程计后调用，不另建底盘任务。 */
void ChassisRuntime_TaskStep(void);

/* 起点车头对准目标。按比例增加前进指令距离，仍以里程计目标点停车。 */
bool ChassisRuntime_DriveStraightTo(float x_mm, float y_mm, float yaw_deg,
                                    float speed_mps, float distance_scale, uint32_t *sequence);

/* 以下接口供主流程任务和路径跟随调用。DCar 驱动就绪后才接收命令。 */
bool ChassisRuntime_GotoXY(float x_mm, float y_mm, float yaw_deg,
                           uint32_t *sequence);
/* 保持指定航向全向移动，本次独立限速；用于工位离站。 */
bool ChassisRuntime_GotoXYLimited(float x_mm, float y_mm, float yaw_deg,
                                  float max_rpm, uint32_t *sequence);
/* 独立限速并采用路径衔接容差；用于起步保持航向离站。 */
bool ChassisRuntime_GotoXYLimitedTransit(float x_mm, float y_mm, float yaw_deg,
                                         float max_rpm, uint32_t *sequence);
bool ChassisRuntime_TurnTo(float yaw_deg, uint32_t *sequence);
/* 普通路段快速衔接；工位对接仍使用上面的严格接口。 */
bool ChassisRuntime_GotoXYTransit(float x_mm, float y_mm, float yaw_deg,
                                  uint32_t *sequence);

typedef struct {
    float entry_mm, radius_mm, sweep_rad;
    float entry_x_mm, entry_y_mm, entry_yaw_deg;
    float exit_x_mm, exit_y_mm;
    float end_x_mm, end_y_mm, end_yaw_deg;
    bool transit;
    bool reverse;
} ChassisRuntime_ArcMove_t;

/* 车头已对准入弯方向。核对入弯、出弯位姿后才允许执行下一条指令。 */
bool ChassisRuntime_GotoXYViaArc(const ChassisRuntime_ArcMove_t *move, uint32_t *sequence);
bool ChassisRuntime_TurnToTransit(float yaw_deg, uint32_t *sequence);
bool ChassisRuntime_CorrectPose(float x_mm, float y_mm, float yaw_deg);
/* 带执行序号的位姿修正：入队不等于生效；初始选区后必须等待此序号完成。 */
bool ChassisRuntime_CorrectPoseWithSequence(float x_mm, float y_mm, float yaw_deg,
                                           uint32_t *sequence);
bool ChassisRuntime_Stop(void);

/*
 * 旧底盘的编码器反馈开关。路径执行器在离站前仍调用开启入口。
 * DCar 始终接收独立 USART6 的里程计。此开关只控制路径层能否提交新目标。
 */
void ChassisRuntime_SetEncoderQueryEnabled(bool enabled);
bool ChassisRuntime_IsEncoderQueryEnabled(void);

void ChassisRuntime_GetState(ChassisRuntime_State_t *state);

#endif /* CHASSIS_RUNTIME_H */
