/* DCar STM32客户端公共接口（STM32F407VET6 + HAL 库版本）。
 * USART6 通过 DMA2 收发。运动使用 DFQueue_* 队列 v6 API，固定 SI 单位。
 * Cmd_Move_* / WaitMoveDone 是无任务ID的独立接口，不能混入活动队列。
 * DFCom_Poll() 和运动接口由同一个 FreeRTOS 任务调用，超时使用 TIM2 毫秒时基。
 */
#ifndef __DFCOM_H
#define __DFCOM_H

#include <stdint.h>
#include <stdbool.h>

/* ===========================================================================
 * 1. 协议常量
 * ===========================================================================*/
#define DFCOM_FRAME_HEADER   0xDF       /* 帧头 */
#define DFCOM_FRAME_TAIL     0xFD       /* 帧尾 */
#define DFCOM_ROBOT_ID       0x01       /* 小车 ID（默认 1） */
#define DFCOM_PC_ID          0x97       /* 上位机 ID（本 STM32 端） */

/* 运动命令码。队列v6的平移+旋转也编码为0x64；0x65只用于无ID接口。 */
#define CMD_VEL              0x62       /* Motion_Velocity   - 持续速度（无完成回传） */
#define CMD_ROT              0x63       /* Motion_Rotate     - 原地旋转（按 yaw 增量） */
#define CMD_LINEAR           0x64       /* Motion_Linear     - 直线位移 */
#define CMD_LINEAR_WITH_YAW  0x65       /* Motion_LinearWithYaw - 平移+yaw（无头） */
#define CMD_ARC              0x66       /* Motion_Arc        - 圆弧 */

/* WaitMoveDone 返回值 */
#define MOVE_WAIT_TIMEOUT      0        /* 等待超时 */
#define MOVE_WAIT_DONE         1        /* 自然到位: progress=0xFF, notice=0x00 */
#define MOVE_WAIT_INTERRUPTED  2        /* 被打断:   progress=0xFF, notice!=0x00 */

/* 完成帧 notice：新运动指令打断时，notice 就是对应的 CMD_xxx */
#define MOVE_NOTICE_NONE         0x00
#define MOVE_NOTICE_REJECTED     0x01   /* 版本不支持或参数非法，任务未启动 */
#define MOVE_NOTICE_RC_TAKEOVER  0x0A   /* 遥控器接管 */

/* ODOM 订阅模式（Cmd_Subscribe_Odom 第一个参数） */
#define ODOM_MODE_CONTINUOUS 0x01       /* 持续发送（最常用，发一次后小车自己 N Hz 推） */
#define ODOM_MODE_ONESHOT    0x02       /* 只发一次（用来"拍一帧"快照） */
#define ODOM_MODE_STOP       0x00       /* 停止发送（内部转成 ONESHOT 实现） */

/* ODOM 订阅频率（Cmd_Subscribe_Odom 第二个参数，单位 Hz） */
#define ODOM_FREQ_10HZ       10
#define ODOM_FREQ_50HZ       50
#define ODOM_FREQ_100HZ      100
#define ODOM_FREQ_200HZ      200
#define ODOM_FREQ_250HZ      250
#define ODOM_FREQ_500HZ      500

/* ===========================================================================
 * 2. 接收到的 ODOM 数据（应用直接读 g_odom）
 *
 *  ★ 坐标系（ROS REP-103）★
 *    g_odom.n_pos_x_m  = 世界系 +X 方向位移（开机起累计），+X = 前进方向
 *    g_odom.n_pos_y_m  = 世界系 +Y 方向位移（开机起累计），+Y = 左方
 *    g_odom.b_vel_x_mps = 车体系 Vx（前进为正）
 *    g_odom.b_vel_y_mps = 车体系 Vy（左方为正）
 *    g_odom.yaw_rad    = 当前航向角，单位弧度 (rad)，CCW（逆时针）为正，范围 [-pi, pi]
 * ===========================================================================*/

/* rad → deg 转换辅助宏 */
#define DFCOM_RAD2DEG(rad) ((rad) * 57.29578f)
#define DFCOM_DEG2RAD(deg) ((deg) * 0.01745329f)

/* OdomData_t — 统一 Odom 数据；车端按型号提供普通或全量字段 */
typedef struct {
    float roll_rad;         /* ROS roll */
    float pitch_rad;        /* ROS pitch */
    float yaw_rad;          /* ROS yaw (CCW+, wrap 到 [-pi, pi]) */

    float acc_x_mps2;
    float acc_y_mps2;
    float acc_z_mps2;

    float gyro_x_rps;
    float gyro_y_rps;
    float gyro_z_rps;       /* +Z 轴角速度, CCW+ */

    float b_vel_x_mps;      /* Vx 前进速度 */
    float b_vel_y_mps;      /* Vy 左方速度 */
    float b_vel_z_mps;      /* Vz (2D 车 = 0) */

    float n_vel_x_mps;
    float n_vel_y_mps;
    float n_vel_z_mps;

    float n_pos_x_m;        /* +X 前进方向 位移 */
    float n_pos_y_m;        /* +Y 左方     位移 */
    float n_pos_z_m;        /* +Z 上       位移 (2D 车 = 0) */

    uint32_t   car_time_int_s;   /* 历史字段名；实际保存车端原始 timestamp_ms */
    uint32_t   car_time_dec_us;  /* 车端原始 timestamp_us 字段 */

    uint32_t   local_tick_ms;
    uint32_t   frame_count;
    uint8_t    fresh;
} OdomData_t;

extern volatile OdomData_t g_odom;

/* ===========================================================================
 * 3. 运动状态
 * ===========================================================================*/
typedef struct {
    uint8_t cmd_code;     /* 当前槽绑定的命令码；0 = 空槽 */
    uint8_t progress;     /* 0~0xFE = 进度%×255, 0xFF = 完成 */
    uint8_t last_notice;  /* 最近一次回传的 notice 字节 */
    uint8_t fresh;        /* 1 = 有新进度回传 */
} MoveStatus_t;

extern volatile MoveStatus_t g_move_status[2];

/* ===========================================================================
 * 4. 小车状态（启动诊断用）
 * ===========================================================================*/
typedef struct {
    uint8_t  received;
    uint8_t  imu_calibrated;
    uint8_t  is_finetune;
    int16_t imu_offset_z_x100;
    int16_t imu_param2_x10000;
    int16_t imu_temp_x10000;
    int16_t ctrl_par1_x100;
    int16_t ctrl_par2_x100;
} DcarState_t;

extern volatile DcarState_t g_dcar_state;

/* ===========================================================================
 * 无任务ID Cmd_Move_* 的单位模式 (g_dfcom_unit_mode)，不影响队列v6
 * ===========================================================================*/
typedef enum {
    DFCOM_UNIT_CM = 0,
    DFCOM_UNIT_M  = 1,
    DFCOM_UNIT_MM = 2
} DFCom_UnitMode_e;

extern uint8_t g_dfcom_unit_mode;

/* ===========================================================================
 * 4. API
 * ===========================================================================*/
void Cmd_Move_Linear        (float px, float py, float speed_mps, uint8_t profile);
void Cmd_Move_LinearWithYaw (float px, float py, float dyaw_rad, float speed_mps, uint8_t profile);
void Cmd_Move_Rot           (float dyaw_rad, float omega_max_rad_s);
bool Cmd_Move_Vel           (float vx_mps, float vy_mps, float vz_rad_s);
void Cmd_Move_Arc           (float radius_m, float dyaw_rad, float speed_mps, uint8_t profile);

void Cmd_Subscribe_Odom   (uint8_t mode, uint16_t freq_hz);
void Cmd_Query_DcarState(void);

/* Rx 接收侧 */
void DFCom_RxParse(uint8_t *data, uint16_t size);
void DFCom_RxReset(void);

/* 启动阶段的运动回传隔离 */
void DFCom_MoveSessionQuarantine(void);
void DFCom_MoveSessionStart(void);

/* 无任务ID辅助 */
uint8_t WaitMoveDone(uint8_t cmd_code, uint32_t timeout_ms);
uint8_t GetMoveProgress(uint8_t cmd_code);
uint8_t GetMoveNotice(uint8_t cmd_code);

typedef struct {
    uint32_t odom_wire;
    uint32_t odom_rejected;
    uint8_t odom_len, odom_version;
} DFComRxDiag_t;
extern volatile DFComRxDiag_t g_dfcom_rx_diag;

/* USART6 端口。任务内收帧，HAL 回调只更新 DMA 标志。 */
bool DFCom_Init(void);
void DFCom_Poll(void);
bool DFCom_Send(const uint8_t *data, uint8_t size);
void DFCom_OnRxComplete(void);
void DFCom_OnTxComplete(void);
void DFCom_OnUartError(void);

/* ---- 当前运动接口：DFLink队列v6；只允许在主循环调用 ---- */
#define DF_QUEUE_MAX_TASKS    8
#define DF_QUEUE_WAIT_DONE    1
#define DF_QUEUE_WAIT_TIMEOUT 2
#define DF_QUEUE_WAIT_FAULT   3
#define DF_QUEUE_WAIT_OUTSIDE_TOLERANCE 4 /* 0x26：车端动作已结束，但未到位。 */
#define DF_QUEUE_NOTICE_OUTSIDE_TOLERANCE 0x26U
#define DF_ACCEL_VERY_LOW    16
#define DF_ACCEL_LOW         17
#define DF_ACCEL_MEDIUM      18
#define DF_ACCEL_HIGH        19
#define DF_ACCEL_VERY_HIGH   20
uint8_t DFQueue_Begin(void);
uint16_t DFQueue_Linear(float x_m, float y_m, float speed_mps, float yaw_rad, uint8_t grade);
uint16_t DFQueue_Rotate(float yaw_rad, float omega_rad_s);
uint16_t DFQueue_Arc(float radius_m, float yaw_rad, float signed_speed_mps, uint8_t grade);
/* 靠近切点时提前排队。缩短确认窗口，避免在交接期间长时间阻塞 Odom 检查。 */
uint16_t DFQueue_ArcLookahead(float radius_m, float yaw_rad, float signed_speed_mps, uint8_t grade);
uint8_t DFQueue_Wait(uint16_t id, uint32_t timeout_ms);
uint8_t DFQueue_Status(uint16_t id, uint8_t *process, uint8_t *notice);
/* 主动查询单条任务。完成状态仍由 DFCom_Poll 解析回包后更新。 */
void DFQueue_RequestStatus(uint16_t id);
void DFQueue_Cancel(void);
const char *DFQueue_LastError(void);
bool DFQueue_PeerBusy(void);
/* 停稳后的单轮短握手。暂时忙、发送失败或回执超时可由上层限时重试。 */
uint8_t DFQueue_BeginRecovery(void);
bool DFQueue_RecoveryRetryable(void);
uint8_t DFQueue_LastNotice(void);
void DFQueue_Receive(const uint8_t *payload, uint8_t len);

#endif /* __DFCOM_H */
