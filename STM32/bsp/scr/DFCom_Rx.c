/* DCar串口接收与状态分发（STM32F407VET6 + HAL 库版本）。
 * DFCom_RxParse保存跨调用残帧，校验地址/帧尾/累加和，处理噪声与多帧。
 * 遥测：0x6C/0x80统一Odom。
 * 队列：0x6F/0x85含任务ID，状态交给Tx中的队列模块。
 * 无ID运动：0x6F/0x63..66使用本文件A/B本地槽。
 * 状态：0x8C/0x40含校准与控制参数。
 */
#include "DFCom.h"
#include "cmsis_os.h"
#include "tim.h"
#include <string.h>

/* ===========================================================================
 * 全局数据存储
 * ===========================================================================*/
volatile OdomData_t   g_odom         = {0};
volatile MoveStatus_t g_move_status[2] = {{0}};
volatile DcarState_t  g_dcar_state   = {0};

#define MOVE_SLOT_NONE  0xFF

static volatile uint8_t g_move_current_slot    = MOVE_SLOT_NONE;
static volatile uint8_t g_move_discard_slot    = MOVE_SLOT_NONE;
static volatile uint8_t g_move_discard_cmd     = 0;
static volatile uint8_t g_move_session_active  = 0;
static volatile uint8_t g_move_send_failed     = 0;
static volatile uint8_t g_move_failed_cmd      = 0;


/* ===========================================================================
 * 小端字节合成
 * ===========================================================================*/
static int16_t read_s16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t read_s32(const uint8_t *p) {
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static uint32_t read_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint8_t move_is_bounded_cmd(uint8_t cmd_code)
{
    return (cmd_code >= CMD_ROT && cmd_code <= CMD_ARC);
}

static void move_clear_slot(uint8_t slot)
{
    if (slot > 1) return;
    g_move_status[slot].cmd_code    = 0;
    g_move_status[slot].progress    = 0;
    g_move_status[slot].last_notice = 0;
    g_move_status[slot].fresh       = 0;
}

static uint8_t move_slot_is_terminal(uint8_t slot)
{
    return (slot <= 1 &&
            g_move_status[slot].fresh &&
            g_move_status[slot].progress == 0xFF);
}

static void move_release_discard(void)
{
    if (g_move_discard_slot <= 1) {
        move_clear_slot(g_move_discard_slot);
    }
    g_move_discard_slot = MOVE_SLOT_NONE;
    g_move_discard_cmd  = 0;
}

static void move_retire_current(void)
{
    uint8_t slot = g_move_current_slot;
    uint8_t cmd_code;

    if (slot > 1) return;
    cmd_code = g_move_status[slot].cmd_code;

    if (move_slot_is_terminal(slot)) {
        move_clear_slot(slot);
    } else {
        if (g_move_discard_slot <= 1 &&
            g_move_discard_slot != slot) {
            move_release_discard();
        }
        move_clear_slot(slot);
        g_move_discard_slot = slot;
        g_move_discard_cmd  = cmd_code;
    }
    g_move_current_slot = MOVE_SLOT_NONE;
}

static uint8_t move_next_slot(void)
{
    if (g_move_current_slot <= 1) return g_move_current_slot ^ 1U;
    if (g_move_discard_slot <= 1) return g_move_discard_slot ^ 1U;
    return 0;
}

static uint32_t move_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void move_exit_critical(uint32_t primask)
{
    if ((primask & 1U) == 0) __enable_irq();
}

static void move_reset_session_state(uint8_t active)
{
    move_clear_slot(0);
    move_clear_slot(1);
    g_move_current_slot   = MOVE_SLOT_NONE;
    g_move_discard_slot   = MOVE_SLOT_NONE;
    g_move_discard_cmd    = 0;
    g_move_send_failed    = 0;
    g_move_failed_cmd     = 0;
    g_move_session_active = active;
}

void DFCom_MoveSessionQuarantine(void)
{
    uint32_t primask = move_enter_critical();
    move_reset_session_state(0);
    move_exit_critical(primask);
}

void DFCom_MoveSessionStart(void)
{
    uint32_t primask = move_enter_critical();
    move_reset_session_state(1);
    move_exit_critical(primask);
}

void DFCom_MoveCommandSent(uint8_t cmd_code)
{
    uint32_t primask;
    uint8_t next;

    if (cmd_code != CMD_VEL && !move_is_bounded_cmd(cmd_code)) return;

    primask = move_enter_critical();
    g_move_send_failed = 0;
    g_move_failed_cmd  = 0;

    if (!g_move_session_active) {
        move_exit_critical(primask);
        return;
    }

    if (cmd_code == CMD_VEL) {
        move_retire_current();
        move_exit_critical(primask);
        return;
    }

    next = move_next_slot();

    if (g_move_discard_slot == next) {
        move_release_discard();
    }

    move_retire_current();
    move_clear_slot(next);
    g_move_status[next].cmd_code = cmd_code;
    g_move_current_slot = next;
    move_exit_critical(primask);
}

void DFCom_MoveCommandSendFailed(uint8_t cmd_code)
{
    uint32_t primask;
    if (!move_is_bounded_cmd(cmd_code)) return;

    primask = move_enter_critical();
    if (g_move_session_active) {
        g_move_send_failed = 1;
        g_move_failed_cmd  = cmd_code;
    }
    move_exit_critical(primask);
}

/* ===========================================================================
 * 共享 scale 表
 * ===========================================================================*/
#define DFCOM_SCALE_ANGLE_RAD   10000.0f
#define DFCOM_SCALE_ACC_MPS2      400.0f
#define DFCOM_SCALE_GYRO_RAD     1800.0f
#define DFCOM_SCALE_VEL_MPS      5000.0f
#define DFCOM_SCALE_POS_M        1000.0f

/* ===========================================================================
 * 解析 1：Odom v4 数据帧 (A=0x6C, B=0x80, 51B payload)
 * ===========================================================================*/
static void parse_odom_v4(const uint8_t *payload, uint8_t payload_len)
{
    if (payload_len < 51) return;
    if (payload[0] != 0x04) return;

    g_odom.roll_rad    = read_s16(&payload[1])  / DFCOM_SCALE_ANGLE_RAD;
    g_odom.pitch_rad   = read_s16(&payload[3])  / DFCOM_SCALE_ANGLE_RAD;
    g_odom.yaw_rad     = read_s16(&payload[5])  / DFCOM_SCALE_ANGLE_RAD;

    g_odom.acc_x_mps2  = read_s16(&payload[7])  / DFCOM_SCALE_ACC_MPS2;
    g_odom.acc_y_mps2  = read_s16(&payload[9])  / DFCOM_SCALE_ACC_MPS2;
    g_odom.acc_z_mps2  = read_s16(&payload[11]) / DFCOM_SCALE_ACC_MPS2;

    g_odom.gyro_x_rps  = read_s16(&payload[13]) / DFCOM_SCALE_GYRO_RAD;
    g_odom.gyro_y_rps  = read_s16(&payload[15]) / DFCOM_SCALE_GYRO_RAD;
    g_odom.gyro_z_rps  = read_s16(&payload[17]) / DFCOM_SCALE_GYRO_RAD;

    g_odom.b_vel_x_mps = read_s16(&payload[19]) / DFCOM_SCALE_VEL_MPS;
    g_odom.b_vel_y_mps = read_s16(&payload[21]) / DFCOM_SCALE_VEL_MPS;
    g_odom.b_vel_z_mps = read_s16(&payload[23]) / DFCOM_SCALE_VEL_MPS;

    g_odom.n_vel_x_mps = read_s16(&payload[25]) / DFCOM_SCALE_VEL_MPS;
    g_odom.n_vel_y_mps = read_s16(&payload[27]) / DFCOM_SCALE_VEL_MPS;
    g_odom.n_vel_z_mps = read_s16(&payload[29]) / DFCOM_SCALE_VEL_MPS;

    g_odom.n_pos_x_m   = read_s32(&payload[31]) / DFCOM_SCALE_POS_M;
    g_odom.n_pos_y_m   = read_s32(&payload[35]) / DFCOM_SCALE_POS_M;
    g_odom.n_pos_z_m   = read_s32(&payload[39]) / DFCOM_SCALE_POS_M;

    g_odom.car_time_int_s  = read_u32(&payload[43]);
    g_odom.car_time_dec_us = read_u32(&payload[47]);

    g_odom.local_tick_ms = DCarTimer_NowMs();
    g_odom.frame_count++;
    g_odom.fresh = 1;
}

/* ===========================================================================
 * 解析 2：运动完成回传 ProgressBack (A=0x6F, B=cmd)
 * ===========================================================================*/
static void parse_move_progress(uint8_t cmd_code, const uint8_t *payload, uint8_t payload_len)
{
    if (payload_len < 2) return;
    if (!g_move_session_active) return;
    if (!move_is_bounded_cmd(cmd_code)) return;

    if (g_move_discard_slot <= 1 && cmd_code == g_move_discard_cmd) {
        if (payload[0] == 0xFF) {
            move_release_discard();
        }
        return;
    }

    if (g_move_current_slot <= 1 &&
        g_move_status[g_move_current_slot].cmd_code == cmd_code) {
        g_move_status[g_move_current_slot].progress    = payload[0];
        g_move_status[g_move_current_slot].last_notice = payload[1];
        g_move_status[g_move_current_slot].fresh       = 1;
    }
}

/* ===========================================================================
 * 解析 3：激活/校准状态 DcarParmState (A=0x8C, B=0x40)
 * ===========================================================================*/
static void parse_dcar_state(const uint8_t *payload, uint8_t payload_len)
{
    if (payload_len < 12) return;
    g_dcar_state.imu_calibrated    = payload[0];
    g_dcar_state.is_finetune       = payload[1];
    g_dcar_state.imu_offset_z_x100 = read_s16(&payload[2]);
    g_dcar_state.imu_param2_x10000 = read_s16(&payload[4]);
    g_dcar_state.imu_temp_x10000   = read_s16(&payload[6]);
    g_dcar_state.ctrl_par1_x100    = read_s16(&payload[8]);
    g_dcar_state.ctrl_par2_x100    = read_s16(&payload[10]);
    g_dcar_state.received = 1;
}

volatile DFComRxDiag_t g_dfcom_rx_diag;

static void dispatch_frame(const uint8_t *frame)
{
    uint8_t a = frame[3];
    uint8_t b = frame[4];
    uint8_t length = frame[5];
    const uint8_t *payload = frame + 6;
    if (a == 0x6C) {
        if (b == 0x80) {
            g_dfcom_rx_diag.odom_wire++;
            g_dfcom_rx_diag.odom_len = length;
            g_dfcom_rx_diag.odom_version = length ? payload[0] : 0;
            if (length < 51 || payload[0] != 4) g_dfcom_rx_diag.odom_rejected++;
            parse_odom_v4(payload, length);
        }
    } else if (a == 0x6F) {
        if (b == 0x85) DFQueue_Receive(payload, length);
        else parse_move_progress(b, payload, length);
    } else if (a == 0x8C && b == 0x40) {
        parse_dcar_state(payload, length);
    }
}

static uint8_t stream[128];
static uint16_t used;

void DFCom_RxReset(void)
{
    used = 0;
}

void DFCom_RxParse(uint8_t *data, uint16_t size)
{
    uint16_t input;
    uint16_t header;
    uint16_t incomplete;
    uint16_t total;
    uint16_t sum;
    uint16_t received_sum;
    uint16_t i;
    uint8_t length;
    uint8_t found;

    for (input = 0; input < size; input++) {
        if (used == sizeof(stream)) {
            memmove(stream, stream + 1, --used);
        }
        stream[used++] = data[input];
        do {
            found = 0;
            incomplete = used;
            for (header = 0; header < used; header++) {
                if (stream[header] != DFCOM_FRAME_HEADER) continue;
                if (used - header < 3) {
                    if (header < incomplete) incomplete = header;
                    continue;
                }
                if (stream[header+1] != DFCOM_PC_ID || stream[header+2] != DFCOM_ROBOT_ID) continue;
                if (used - header < 6) {
                    if (header < incomplete) incomplete = header;
                    continue;
                }
                length = stream[header+5];
                if (length > 60) continue;
                total = (uint16_t)length + 9;
                if (used - header < total) {
                    if (header < incomplete) incomplete = header;
                    continue;
                }
                if (stream[header+total-3] != DFCOM_FRAME_TAIL) continue;
                sum = 0;
                for (i = 0; i < total - 2; i++) sum += stream[header+i];
                received_sum = (uint16_t)stream[header+total-2] | ((uint16_t)stream[header+total-1] << 8);
                if (sum != received_sum) continue;
                dispatch_frame(stream + header);
                used -= header + total;
                memmove(stream, stream + header + total, used);
                found = 1;
                break;
            }
            if (!found) {
                used -= incomplete;
                memmove(stream, stream + incomplete, used);
            }
        } while (found);
    }
}

/* 无ID运动的本地阻塞等待 */
uint8_t WaitMoveDone(uint8_t cmd_code, uint32_t timeout_ms)
{
    uint8_t slot;
    uint8_t notice;
    uint8_t send_failed;
    uint32_t primask;
    uint32_t start;

    primask = move_enter_critical();
    send_failed = (g_move_send_failed && g_move_failed_cmd == cmd_code);
    if (g_move_current_slot <= 1 &&
        g_move_status[g_move_current_slot].cmd_code == cmd_code) {
        slot = g_move_current_slot;
    } else {
        slot = MOVE_SLOT_NONE;
    }
    move_exit_critical(primask);

    start = DCarTimer_NowMs();

    if (send_failed) {
        return MOVE_WAIT_TIMEOUT;
    }

    if (slot == MOVE_SLOT_NONE) {
        return MOVE_WAIT_TIMEOUT;
    }

    while (1) {
        if (g_move_status[slot].fresh &&
            g_move_status[slot].progress == 0xFF) {
            notice = g_move_status[slot].last_notice;
            if (notice == MOVE_NOTICE_NONE) {
                return MOVE_WAIT_DONE;
            }

            return MOVE_WAIT_INTERRUPTED;
        }
        if (timeout_ms != 0) {
            if ((DCarTimer_NowMs() - start) >= timeout_ms) {
                return MOVE_WAIT_TIMEOUT;
            }
        }
        DFCom_Poll();
        osDelay(10);
    }
}

uint8_t GetMoveProgress(uint8_t cmd_code)
{
    uint8_t slot = g_move_current_slot;
    if (slot <= 1 && g_move_status[slot].cmd_code == cmd_code) {
        return g_move_status[slot].progress;
    }
    return 0;
}

uint8_t GetMoveNotice(uint8_t cmd_code)
{
    uint8_t slot = g_move_current_slot;
    if (slot <= 1 && g_move_status[slot].cmd_code == cmd_code) {
        return g_move_status[slot].last_notice;
    }
    return 0;
}
