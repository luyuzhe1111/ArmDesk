/* DCar发送实现（STM32F407VET6 + HAL 库版本）。当前队列v6 API位于本文件后半段，参数固定SI。
 * 无ID Cmd_Move_*读取单位开关，发送后不等运动完成；不能夹入活动队列。
 * 两类接口共用组帧和DMA发送。队列回包由Rx验证后交给DFQueue_Receive。
 */
#include "DFCom.h"
#include "cmsis_os.h"
#include "tim.h"
#include <math.h>
#include <string.h>

void DFCom_MoveCommandSent(uint8_t cmd_code);
void DFCom_MoveCommandSendFailed(uint8_t cmd_code);

#define BYTE0(v) ((uint8_t)((v) & 0xFF))
#define BYTE1(v) ((uint8_t)(((v) >> 8) & 0xFF))
#define BYTE2(v) ((uint8_t)(((v) >> 16) & 0xFF))
#define BYTE3(v) ((uint8_t)(((v) >> 24) & 0xFF))

#define SCALE_SI     10000

uint8_t g_dfcom_unit_mode = DFCOM_UNIT_CM;

static uint8_t build_header(uint8_t *buf, uint8_t A, uint8_t B)
{
    buf[0] = DFCOM_FRAME_HEADER;
    buf[1] = DFCOM_ROBOT_ID;
    buf[2] = DFCOM_PC_ID;
    buf[3] = A;
    buf[4] = B;
    return 5;
}

static uint8_t finalize_frame(uint8_t *buf, uint8_t data_len)
{
    uint8_t cnt = 6 + data_len;
    uint16_t sc;
    uint8_t sum_len;
    uint8_t i;
    buf[cnt++] = DFCOM_FRAME_TAIL;
    sc = 0;
    sum_len = data_len + 7;
    for (i = 0; i < sum_len; i++) sc += buf[i];
    buf[cnt++] = BYTE0(sc);
    buf[cnt++] = BYTE1(sc);
    return cnt;
}

static uint8_t send_frame(uint8_t *buf, uint8_t len)
{
    uint8_t retry;
    for (retry = 0; retry < 3; retry++) {
        if (DFCom_Send(buf, len)) return 1;
        osDelay(1U);
    }
    return 0;
}

static bool send_motion_frame(uint8_t *buf, uint8_t len, uint8_t cmd_code)
{
    if (send_frame(buf, len)) {
        DFCom_MoveCommandSent(cmd_code);
        return true;
    }
    DFCom_MoveCommandSendFailed(cmd_code);
    return false;
}

static void put_s32_le(uint8_t *buf, int32_t v)
{
    buf[0] = BYTE0(v);
    buf[1] = BYTE1(v);
    buf[2] = BYTE2(v);
    buf[3] = BYTE3(v);
}

void Cmd_Move_Linear(float px, float py, float speed_mps, uint8_t profile)
{
    uint8_t buf[32];
    uint8_t cnt;
    int32_t ipx, ipy, ispd;

    if (g_dfcom_unit_mode == DFCOM_UNIT_CM) {
        px        *= 0.01f;
        py        *= 0.01f;
        speed_mps *= 0.01f;
    } else if (g_dfcom_unit_mode == DFCOM_UNIT_MM) {
        px        *= 0.001f;
        py        *= 0.001f;
        speed_mps *= 0.001f;
    }

    if (speed_mps <= 0.0f) {
        DFCom_MoveCommandSendFailed(CMD_LINEAR);
        return;
    }
    if (profile > 2) profile = 2;

    cnt = build_header(buf, 0x02, CMD_LINEAR);

    ipx  = (int32_t)(px        * SCALE_SI);
    ipy  = (int32_t)(py        * SCALE_SI);
    ispd = (int32_t)(speed_mps * SCALE_SI);

    buf[cnt++] = 13;
    put_s32_le(&buf[cnt], ipx);  cnt += 4;
    put_s32_le(&buf[cnt], ipy);  cnt += 4;
    put_s32_le(&buf[cnt], ispd); cnt += 4;
    buf[cnt++] = profile;

    cnt = finalize_frame(buf, 13);
    send_motion_frame(buf, cnt, CMD_LINEAR);
}

void Cmd_Move_LinearWithYaw(float px, float py, float dyaw_rad, float speed_mps, uint8_t profile)
{
    uint8_t buf[32];
    uint8_t cnt;
    int32_t ipx, ipy, idyaw, ispd;

    if (g_dfcom_unit_mode == DFCOM_UNIT_CM) {
        px        *= 0.01f;
        py        *= 0.01f;
        dyaw_rad  *= 0.01745329f;
        speed_mps *= 0.01f;
    } else if (g_dfcom_unit_mode == DFCOM_UNIT_MM) {
        px        *= 0.001f;
        py        *= 0.001f;
        dyaw_rad  *= 0.01745329f;
        speed_mps *= 0.001f;
    }

    if (speed_mps <= 0.0f) {
        DFCom_MoveCommandSendFailed(CMD_LINEAR_WITH_YAW);
        return;
    }
    if (profile > 2) profile = 2;

    cnt = build_header(buf, 0x02, CMD_LINEAR_WITH_YAW);

    ipx   = (int32_t)(px        * SCALE_SI);
    ipy   = (int32_t)(py        * SCALE_SI);
    idyaw = (int32_t)(dyaw_rad  * SCALE_SI);
    ispd  = (int32_t)(speed_mps * SCALE_SI);

    buf[cnt++] = 17;
    put_s32_le(&buf[cnt], ipx);   cnt += 4;
    put_s32_le(&buf[cnt], ipy);   cnt += 4;
    put_s32_le(&buf[cnt], idyaw); cnt += 4;
    put_s32_le(&buf[cnt], ispd);  cnt += 4;
    buf[cnt++] = profile;

    cnt = finalize_frame(buf, 17);
    send_motion_frame(buf, cnt, CMD_LINEAR_WITH_YAW);
}

void Cmd_Move_Rot(float dyaw_rad, float omega_max_rad_s)
{
    uint8_t buf[32];
    uint8_t cnt;
    int32_t idyaw, iomega;

    if (g_dfcom_unit_mode == DFCOM_UNIT_CM ||
        g_dfcom_unit_mode == DFCOM_UNIT_MM) {
        dyaw_rad        *= 0.01745329f;
        omega_max_rad_s *= 0.01745329f;
    }

    if (omega_max_rad_s <= 0.0f) {
        DFCom_MoveCommandSendFailed(CMD_ROT);
        return;
    }

    cnt = build_header(buf, 0x02, CMD_ROT);

    idyaw  = (int32_t)(dyaw_rad        * SCALE_SI);
    iomega = (int32_t)(omega_max_rad_s * SCALE_SI);

    buf[cnt++] = 8;
    put_s32_le(&buf[cnt], idyaw);  cnt += 4;
    put_s32_le(&buf[cnt], iomega); cnt += 4;

    cnt = finalize_frame(buf, 8);
    send_motion_frame(buf, cnt, CMD_ROT);
}

bool Cmd_Move_Vel(float vx_mps, float vy_mps, float vz_rad_s)
{
    uint8_t buf[32];
    uint8_t cnt;
    int32_t ivx, ivy, ivz;

    if (g_dfcom_unit_mode == DFCOM_UNIT_CM) {
        vx_mps   *= 0.01f;
        vy_mps   *= 0.01f;
        vz_rad_s *= 0.01745329f;
    } else if (g_dfcom_unit_mode == DFCOM_UNIT_MM) {
        vx_mps   *= 0.001f;
        vy_mps   *= 0.001f;
        vz_rad_s *= 0.01745329f;
    }

    cnt = build_header(buf, 0x02, CMD_VEL);

    ivx = (int32_t)(vx_mps   * SCALE_SI);
    ivy = (int32_t)(vy_mps   * SCALE_SI);
    ivz = (int32_t)(vz_rad_s * SCALE_SI);

    buf[cnt++] = 12;
    put_s32_le(&buf[cnt], ivx); cnt += 4;
    put_s32_le(&buf[cnt], ivy); cnt += 4;
    put_s32_le(&buf[cnt], ivz); cnt += 4;

    cnt = finalize_frame(buf, 12);
    return send_motion_frame(buf, cnt, CMD_VEL);
}

void Cmd_Move_Arc(float radius_m, float dyaw_rad, float speed_mps, uint8_t profile)
{
    uint8_t buf[32];
    uint8_t cnt;
    int32_t ir, idyaw, ispd;

    if (g_dfcom_unit_mode == DFCOM_UNIT_CM) {
        radius_m  *= 0.01f;
        dyaw_rad  *= 0.01745329f;
        speed_mps *= 0.01f;
    } else if (g_dfcom_unit_mode == DFCOM_UNIT_MM) {
        radius_m  *= 0.001f;
        dyaw_rad  *= 0.01745329f;
        speed_mps *= 0.001f;
    }

    if (speed_mps <= 0.0f) {
        DFCom_MoveCommandSendFailed(CMD_ARC);
        return;
    }
    if (profile > 2) profile = 2;

    cnt = build_header(buf, 0x02, CMD_ARC);

    ir    = (int32_t)(radius_m  * SCALE_SI);
    idyaw = (int32_t)(dyaw_rad  * SCALE_SI);
    ispd  = (int32_t)(speed_mps * SCALE_SI);

    buf[cnt++] = 13;
    put_s32_le(&buf[cnt], ir);    cnt += 4;
    put_s32_le(&buf[cnt], idyaw); cnt += 4;
    put_s32_le(&buf[cnt], ispd);  cnt += 4;
    buf[cnt++] = profile;

    cnt = finalize_frame(buf, 13);
    send_motion_frame(buf, cnt, CMD_ARC);
}

/* ===========================================================================
 * ODOM 订阅
 * ===========================================================================*/
void Cmd_Subscribe_Odom(uint8_t mode, uint16_t freq_hz)
{
    uint8_t fcode;
    uint8_t vtype;
    uint8_t buf[15];
    uint8_t cnt;

    if      (freq_hz == 10)  fcode = 1;
    else if (freq_hz == 50)  fcode = 5;
    else if (freq_hz == 100) fcode = 10;
    else if (freq_hz == 200) fcode = 20;
    else if (freq_hz == 250) fcode = 25;
    else if (freq_hz == 500) fcode = 50;
    else                     fcode = 1;

    if      (mode == ODOM_MODE_CONTINUOUS) vtype = 0x01;
    else if (mode == ODOM_MODE_ONESHOT)    vtype = 0x02;
    else                                   vtype = 0x02;

    cnt = build_header(buf, 0x04, 0x80);
    buf[cnt++] = 2;
    buf[cnt++] = vtype;
    buf[cnt++] = fcode;
    cnt = finalize_frame(buf, 2);
    send_frame(buf, cnt);
}

/* ===========================================================================
 * 查询小车状态
 * ===========================================================================*/
void Cmd_Query_DcarState(void)
{
    uint8_t buf[12];
    uint8_t cnt = build_header(buf, 0x0B, 0x40);
    buf[cnt++] = 0;
    cnt = finalize_frame(buf, 0);
    send_frame(buf, cnt);
}

/* ===========================================================================
 * 队列 v6
 * ===========================================================================*/
typedef struct {
    volatile uint16_t id;
    volatile uint8_t process;
    volatile uint8_t notice;
    volatile uint8_t received;
} DFQueueSlot;

static DFQueueSlot q_slots[DF_QUEUE_MAX_TASKS];
static volatile uint16_t q_query_id;
static volatile uint8_t q_query_notice;
static volatile uint8_t q_query_process;
static volatile uint8_t q_query_ready;
static volatile uint8_t q_enabled;
static uint16_t q_next;
static const char *q_error = "none";
static uint8_t q_last_notice;
static bool q_peer_busy;
static bool q_handshake_retryable;

const char *DFQueue_LastError(void) { return q_error; }
uint8_t DFQueue_LastNotice(void) { return q_last_notice; }
bool DFQueue_PeerBusy(void) { return q_peer_busy; }
bool DFQueue_RecoveryRetryable(void) { return q_handshake_retryable; }

static uint8_t q_manage(uint8_t operation, uint16_t id)
{
    uint8_t frame[12];
    uint8_t length = (operation == 5) ? 3 : 1;
    build_header(frame, 2, 0x85);
    frame[5] = length;
    frame[6] = operation;
    if (length == 3) {
        frame[7] = (uint8_t)id;
        frame[8] = (uint8_t)(id >> 8);
    }
    return send_frame(frame, finalize_frame(frame, length));
}

void DFQueue_Receive(const uint8_t *payload, uint8_t length)
{
    uint8_t i;
    uint16_t id;
    if (length != 4) return;
    id = (uint16_t)payload[2] | ((uint16_t)payload[3] << 8);
    if (payload[1] == 0x21 || payload[1] == 0x28) {
        q_query_id = id;
        q_query_notice = payload[1];
        q_query_process = payload[0];
        q_query_ready = 1;
        return;
    }
    if (!q_enabled || !id) return;
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (q_slots[i].id != id) continue;
        if (q_slots[i].received && q_slots[i].process == 255 && q_slots[i].notice != 0x11) return;
        q_slots[i].process = payload[0];
        q_slots[i].notice = payload[1];
        q_slots[i].received = 1;
        return;
    }
}

static uint8_t q_query(uint8_t operation, uint8_t expected_notice,
                       uint8_t attempts, uint32_t timeout_ms)
{
    uint8_t attempt;
    uint32_t start;
    for (attempt = 0; attempt < attempts; attempt++) {
        q_query_ready = 0;
        if (!q_manage(operation, 0)) {
            q_error = "DMA transmission failed";
            q_handshake_retryable = true;
            return 0;
        }
        start = DCarTimer_NowMs();
        while ((uint32_t)(DCarTimer_NowMs() - start) < timeout_ms) {
            if (q_query_ready && q_query_notice == expected_notice) return 1;
            DFCom_Poll();
            osDelay(1);
        }
    }
    q_error = "queue query timed out; check link and v6 firmware";
    q_handshake_retryable = true;
    return 0; 
}

static uint8_t q_begin(uint8_t attempts, uint32_t timeout_ms)
{
    uint8_t i;
    q_error = "none";
    q_last_notice = 0;
    q_peer_busy = false;
    q_handshake_retryable = false;
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (q_slots[i].id && (!q_slots[i].received || q_slots[i].process != 255)) {
            q_error = "local tasks still active; wait or cancel first";
            return 0;
        }
    }
    q_enabled = 0;
    if (!q_query(0, 0x21, attempts, timeout_ms)) return 0;
    if (q_query_id < 6) {
        q_error = "device does not support queue v6";
        return 0;
    }
    if (!q_query(7, 0x28, attempts, timeout_ms)) return 0;
    if (q_query_process < 16U) {
        q_peer_busy = true;
        q_handshake_retryable = true;
        q_error = "device queue is not empty";
        return 0;
    }
    if (!q_query_id || q_query_process != 16U) {
        q_error = "device queue is not empty or next task ID is invalid";
        return 0;
    }
    memset(q_slots, 0, sizeof(q_slots));
    q_next = q_query_id;
    q_enabled = 1;
    return 1;
}

uint8_t DFQueue_Begin(void)
{
    return q_begin(3U, 500U);
}

uint8_t DFQueue_BeginRecovery(void)
{
    return q_begin(1U, 80U);
}

void DFQueue_Cancel(void)
{
    uint8_t frame[21];
    q_manage(4, 0);
    build_header(frame, 2, 0x62);
    frame[5] = 12;
    memset(frame + 6, 0, 12);
    send_frame(frame, finalize_frame(frame, 12));
    q_enabled = 0;
    memset(q_slots, 0, sizeof(q_slots));
}

uint8_t DFQueue_Status(uint16_t id, uint8_t *process, uint8_t *notice)
{
    uint8_t i;
    uint32_t irq;
    if (!process || !notice) return 0;
    irq = __get_PRIMASK();
    __disable_irq();
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (id && q_slots[i].id == id && q_slots[i].received) {
            *process = q_slots[i].process;
            *notice = q_slots[i].notice;
            if (!irq) __enable_irq();
            return 1;
        }
    }
    if (!irq) __enable_irq();
    return 0;
}

void DFQueue_RequestStatus(uint16_t id)
{
    (void)q_manage(5, id);
}

static uint8_t q_number(uint8_t *destination, float value)
{
    double scaled = (double)value * 10000.0;
    if (!isfinite(scaled) || scaled > 2147483647.0 || scaled < (-2147483647.0 - 1.0)) return 0;
    put_s32_le(destination, (int32_t)scaled);
    return 1;
}

/* 正数表示已受理，负数表示车端明确拒绝，零表示还没得到受理结果。 */
static int8_t q_wait_admission(uint16_t id, uint32_t timeout_ms)
{
    uint32_t start = DCarTimer_NowMs();
    do {
        uint8_t process;
        uint8_t notice;
        if (DFQueue_Status(id, &process, &notice)) {
            if (notice == 0U || notice == 0x10U || notice == 0x25U || notice == 0x27U) {
                return 1;
            }
            /* 短动作的终态可能早于入队确认到达。先交给 Wait 回收该 ID。 */
            if (process == 255U && notice == DF_QUEUE_NOTICE_OUTSIDE_TOLERANCE) {
                return 1;
            }
            if (notice != 0x11U) {
                q_last_notice = notice;
                q_error = "device rejected submitted task";
                return -1;
            }
        }
        DFCom_Poll();
        osDelay(1U);
    } while (DCarTimer_NowMs() - start < timeout_ms);
    return 0;
}

static uint16_t q_submit(uint8_t command, const float *values, uint8_t count, uint8_t grade,
                         uint8_t send_attempts, uint32_t ack_timeout_ms)
{
    uint8_t frame[28];
    uint8_t i;
    uint8_t slot = DF_QUEUE_MAX_TASKS;
    uint8_t length = (uint8_t)(count * 4 + (command == CMD_ROT ? 0 : 1));
    uint8_t attempt;
    uint16_t id;
    int8_t admission = 0;
    q_error = "none";
    q_last_notice = 0;
    if (!q_enabled) {
        q_error = "call DFQueue_Begin successfully before submitting";
        return 0;
    }
    if (grade < DF_ACCEL_VERY_LOW || grade > DF_ACCEL_VERY_HIGH) {
        q_error = "acceleration grade must be 16..20";
        return 0;
    }
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (!q_slots[i].id) { slot = i; break; }
    }
    if (slot == DF_QUEUE_MAX_TASKS) {
        q_error = "8 local task slots used; consume completed results with Wait";
        return 0;
    }
    build_header(frame, 2, command);
    frame[5] = length + 2;
    for (i = 0; i < count; i++) {
        if (!q_number(frame + 6 + 4*i, values[i])) {
            q_error = "motion parameter is nonfinite or outside S32 fixed-point range";
            return 0;
        }
    }
    if (command != CMD_ROT) frame[6 + length - 1] = grade;
    id = q_next;
    frame[6 + length] = (uint8_t)id;
    frame[7 + length] = (uint8_t)(id >> 8);
    q_slots[slot].received = 0;
    q_slots[slot].id = id;
    for (attempt = 0; attempt < send_attempts; attempt++) {
        if (!send_frame(frame, finalize_frame(frame, length + 2))) {
            q_error = "DMA transmission failed";
            DFQueue_Cancel();
            return 0;
        }
        admission = q_wait_admission(id, ack_timeout_ms);
        if (admission != 0) break;
    }
    /* 若车端已接到任务但主动回包丢失，停机前查一次同一 ID。
     * 这里只查询状态，不生成新任务，也不覆盖车端已返回的拒绝码。
     */
    if (admission == 0 && q_manage(5U, id)) {
        admission = q_wait_admission(id, ack_timeout_ms);
    }
    if (admission > 0) {
        q_next = id == 65535U ? 1U : (uint16_t)(id + 1U);
        return id;
    }
    if (admission == 0) {
        q_error = "task admission timed out or device queue stayed full";
    }
    DFQueue_Cancel();
    return 0;
}

uint16_t DFQueue_Linear(float x, float y, float speed, float yaw, uint8_t grade)
{
    float values[4];
    if (!(speed > 0)) { q_error = "linear speed must be positive"; q_last_notice = 0; return 0; }
    values[0] = x; values[1] = y; values[2] = speed; values[3] = yaw;
    return q_submit(CMD_LINEAR, values, yaw == 0 ? 3 : 4, grade, 3U, 500U);
}

uint16_t DFQueue_Rotate(float yaw, float omega)
{
    float values[2];
    if (!(omega > 0)) { q_error = "angular speed must be positive"; q_last_notice = 0; return 0; }
    values[0] = yaw; values[1] = omega;
    return q_submit(CMD_ROT, values, 2, DF_ACCEL_MEDIUM, 3U, 500U);
}

static uint16_t q_arc(float radius, float yaw, float speed, uint8_t grade,
                      uint8_t send_attempts, uint32_t ack_timeout_ms)
{
    float values[3];
    if (!(radius > 0) || speed == 0) { q_error = "arc radius must be positive and speed nonzero"; q_last_notice = 0; return 0; }
    values[0] = radius; values[1] = yaw; values[2] = speed;
    return q_submit(CMD_ARC, values, 3, grade, send_attempts, ack_timeout_ms);
}

uint16_t DFQueue_Arc(float radius, float yaw, float speed, uint8_t grade)
{
    return q_arc(radius, yaw, speed, grade, 3U, 500U);
}

uint16_t DFQueue_ArcLookahead(float radius, float yaw, float speed, uint8_t grade)
{
    /* ACK 丢失时查询同一 ID。等待期间车可能已执行，因此不重发运动帧。 */
    return q_arc(radius, yaw, speed, grade, 1U, 60U);
}

uint8_t DFQueue_Wait(uint16_t id, uint32_t timeout_ms)
{
    uint32_t start = DCarTimer_NowMs();
    uint32_t last = start;
    uint8_t process;
    uint8_t notice;
    uint8_t i;
    uint8_t found = 0;
    q_error = "none";
    q_last_notice = 0;
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) if (id && q_slots[i].id == id) found = 1;
    if (!found || !timeout_ms) {
        q_error = "unknown task ID or zero wait timeout";
        return DF_QUEUE_WAIT_TIMEOUT;
    }
    while ((uint32_t)(DCarTimer_NowMs() - start) < timeout_ms) {
        if (DFQueue_Status(id, &process, &notice) && process == 255 && notice != 0x11) {
            q_last_notice = notice;
            if (notice == DF_QUEUE_NOTICE_OUTSIDE_TOLERANCE) {
                /* 照实返回未到位。动作已结束，释放槽，交给调用方决定停车或纠偏。 */
                q_error = "device ended outside position tolerance";
                for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) if (q_slots[i].id == id) q_slots[i].id = 0;
                return DF_QUEUE_WAIT_OUTSIDE_TOLERANCE;
            }
            if (notice != 0 && notice != 0x27) {
                q_error = "device reported task failure";
                DFQueue_Cancel();
                return DF_QUEUE_WAIT_FAULT;
            }
            for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) if (q_slots[i].id == id) q_slots[i].id = 0;
            return DF_QUEUE_WAIT_DONE;
        }
        if ((uint32_t)(DCarTimer_NowMs() - last) >= 500) { DFQueue_RequestStatus(id); last = DCarTimer_NowMs(); }
        DFCom_Poll();
        osDelay(1);
    }
    q_error = "task completion timed out; cancellation attempted";
    DFQueue_Cancel();
    return DF_QUEUE_WAIT_TIMEOUT;
}
