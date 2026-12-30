#include <stddef.h>
#include <math.h>
#include <string.h>
#include "app_config.h"
#include "chassis_runtime.h"
#include "DFCom.h"
#include "cmsis_os.h"
#include "tim.h"

/*
 * 固定路线例程和地图联调用同一 DCar 串口。地图联调以车端里程计为反馈，
 * 每次只发一条 DFLink 队列动作，确认位姿后才允许跟随器进入下一段。
 */
ChassisRuntime_State_t g_chassis_runtime = {
    .status = CHASSIS_RUNTIME_NOT_READY
};

#define DCAR_DEMO_START_DELAY_MS 3000U
#define DCAR_DEMO_WAIT_MS       60000U

/* 等待期间每 5 ms 让主任务继续消费 DMA 数据，保持里程计和队列回传更新。 */
static void DCar_DemoDelay(uint32_t duration_ms)
{
    uint32_t start_ms = DCarTimer_NowMs();
    do {
        DFCom_Poll();
        osDelay(5U);
    } while (DCarTimer_NowMs() - start_ms < duration_ms);
}

void DCar_RunDemo(void)
{
    uint16_t ids[4];
    uint8_t i;

    /* 主控复位时车端可能仍在执行上一条动作。沿用原例程先隔离旧回传，
     * 相隔 1 s 发两次零速，给车端留出上电时间。
     */
    DFCom_MoveSessionQuarantine();
    Cmd_Move_Vel(0.0f, 0.0f, 0.0f);
    DCar_DemoDelay(1000U);
    Cmd_Move_Vel(0.0f, 0.0f, 0.0f);

    /* 订阅 10 Hz 里程计并查询车端状态。遥测用于观察，运动以队列握手和任务回执为准。 */
    Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, ODOM_FREQ_10HZ);
    DCar_DemoDelay(20U);
    g_dcar_state.received = 0U;
    Cmd_Query_DcarState();
    DCar_DemoDelay(500U);
    DCar_DemoDelay(50U);
    DFCom_MoveSessionStart();

    /* 与独立例程一样，准备完成后等 3 s 自动开始。每圈重新确认队列状态。 */
    DCar_DemoDelay(DCAR_DEMO_START_DELAY_MS);
    for (;;) {
        DFCom_Poll();
        if (!DFQueue_Begin()) goto failed;

        /* 四段连续入队：前进 60 cm、右转 90°、再前进 60 cm、左转 90°。
         * 直行速度 0.15 m/s、加速度档位 18，原地转向速度 2.0 rad/s。
         */
        ids[0] = DFQueue_Linear(0.60f, 0.0f, 0.15f, 0.0f, 18);
        if (ids[0] == 0U) goto failed;
        ids[1] = DFQueue_Rotate(-1.57079633f, 2.0f);
        if (ids[1] == 0U) goto failed;
        ids[2] = DFQueue_Linear(0.60f, 0.0f, 0.15f, 0.0f, 18);
        if (ids[2] == 0U) goto failed;
        ids[3] = DFQueue_Rotate(1.57079633f, 2.0f);
        if (ids[3] == 0U) goto failed;

        /* 入队成功只表示车端接受命令，四个 ID 都收到完成结果后才开始下一圈。 */
        for (i = 0U; i < sizeof(ids) / sizeof(ids[0]); ++i) {
            if (DFQueue_Wait(ids[i], DCAR_DEMO_WAIT_MS) != DF_QUEUE_WAIT_DONE) goto failed;
        }
    }
//			if (!DFQueue_Linear(0.60f, 0.0f, 0.15f, 0.0f, 18)) goto failed;

//        /* 2. 右转 90° */
//        if (!DFQueue_Rotate(-1.57079633f, 1.0f)) goto failed;

//        /* 3. 前进 60cm */
//        if (!DFQueue_Linear(0.60f, 0.0f, 0.15f, 0.0f, 18)) goto failed;

//        /* 4. 右转 90° */
//        if (!DFQueue_Rotate(-1.57079633f, 1.0f)) goto failed;

//        /* 5. 前进 60cm */
//        if (!DFQueue_Linear(0.60f, 0.0f, 0.15f, 0.0f, 18)) goto failed;

//        /* 6. 左转 90° */
//        if (!DFQueue_Rotate(1.57079633f, 1.0f)) goto failed;
    


failed:
    /* 协议发取消和零速，主任务锁存故障后继续收车端反馈。 */
    DFQueue_Cancel();
}

void ChassisRuntime_GetState(ChassisRuntime_State_t *state)
{
    if (state != NULL) {
        *state = g_chassis_runtime;
    }
}

/* 以下为地图联调使用的限速与反馈时限。距离用 mm，DFLink 队列用 m/rad。 */
#define DCAR_TRAVEL_SPEED_SCALE     2.25f /* 原 1.50 倍巡航参数再乘 1.5。 */
#define DCAR_ROUTE_SPEED_MPS       (2.00f * DCAR_TRAVEL_SPEED_SCALE)
#define DCAR_PRECISION_TURN_RAD_S   1.00f
#define DCAR_ROUTE_TURN_RAD_S       3.00f
#define DCAR_STATION_TURN_RAD_S     2.00f
#define DCAR_FAST_TURN_MIN_ANGLE_DEG 12.0f /* 大角度首转提速，短转和后续补角保持低速。 */
#define DCAR_TURN_TIMEOUT_RAD_S     1.00f /* 车端可能达不到指令速度，等待仍按原预算。 */
#define DCAR_ODOM_TIMEOUT_MS       600U
#define DCAR_STATUS_QUERY_MS       500U
#define DCAR_SETTLE_TIMEOUT_MS    1500U
#define DCAR_QUEUE_REOPEN_MS       1000U
#define DCAR_QUEUE_RETRY_MS         100U
#define DCAR_QUEUE_CANCEL_RETRY_MS  250U
#define DCAR_QUEUE_ATTEMPT_BUDGET_MS 220U /* 两条80ms查询，加上DMA发送的预算。 */
#define DCAR_RECOVERY_ODOM_MAX_MS  220U   /* 正常10 Hz里程计，回执缺失时要求更新足够及时。 */
#define DCAR_LINEAR_TIMEOUT_SPEED_MPS 0.45f /* 运动可以提速，等待时限仍按保守速度估算。 */
#define DCAR_NEAR_STOP_CONFIRM_MS  500U   /* 位置和速度连续稳定后，可以提前处理缺失的终态。 */
#define DCAR_ARC_STOP_CONFIRM_MS   240U
#define DCAR_NEAR_STOP_MIN_TRAVEL_MM 60.0f
#define DCAR_NEAR_STOP_DRIFT_MM       4.0f
#define DCAR_NEAR_STOP_MIN_TURN_DEG  12.0f
#define DCAR_NEAR_STOP_YAW_DRIFT_DEG  1.0f
#define DCAR_TRANSIT_HANDOFF_YAW_DEG 10.0f /* 普通平移路点已到位时，下一条边会按实测车头重新对准。 */
#define DCAR_MAX_TARGET_COMMANDS     4U
#define DCAR_RETRY_DISTANCE_MM     100.0f /* 未到位时只允许在目标附近低速补走。 */
#define DCAR_RETRY_HEADING_DEG      15.0f
#define DCAR_RETRY_SPEED_MPS        0.08f
#define DCAR_SHORT_RETRY_DISTANCE_MM 180.0f /* 旧任务已停下后，一次补走的最大剩余路程。 */
#define DCAR_SHORT_RETRY_LATERAL_MM   20.0f /* 只接受近似沿下一目标前进，不用此策略横移或倒车。 */
#define DCAR_SCAN_BRAKE_MARGIN_MM   35.0f /* 留出 50 Hz 采样、串口和底盘停车的余量。 */
#define DCAR_SCAN_ODOM_TIMEOUT_MS  150U   /* 高速直行时连续丢反馈，尽快取消队列。 */
#define DCAR_SCAN_POSITION_MM      40.0f /* 扫码为停靠点，补偿采样间隔与停车滑移。 */
#define DCAR_ODOM_MM_PER_M        (1000.0f * APP_DCAR_ODOM_DISTANCE_SCALE)
#define DCAR_ARC_ENTRY_MPS          0.15f /* 切点很近时保持低速。 */
#define DCAR_ARC_MID_ENTRY_MPS      0.35f
#define DCAR_ARC_MID_ENTRY_MM     250.0f
#define DCAR_ARC_LONG_ENTRY_MPS     0.75f
#define DCAR_ARC_LONG_ENTRY_MM    450.0f
#define DCAR_ARC_FAST_ENTRY_MPS     1.40f /* 足够长的直道提速，仍在切点停稳验证。 */
#define DCAR_ARC_FAST_ENTRY_MM    650.0f
#define DCAR_ARC_SPEED_MPS          0.10f
#define DCAR_WIDE_ARC_SPEED_MPS     0.12f /* 120 mm弯的横向加速度不超过80 mm弯。 */
#define DCAR_ARC_SPEED_SCALE        3.00f /* 半径不变，原 1.50 倍弧线线速度再翻倍。 */
#define DCAR_ARC_EXIT_MPS           0.18f
#define DCAR_ARC_ENTRY_ERROR_MM    18.0f
#define DCAR_ARC_ENTRY_TRIM_MM     32.0f
#define DCAR_ARC_EXIT_ERROR_MM     35.0f
#define DCAR_ARC_EXIT_YAW_DEG       8.0f
#define DCAR_ARC_HANDOFF_ODOM_MS   100U
#define DCAR_ARC_HANDOFF_QUERY_MS  100U
#define DCAR_ARC_HANDOFF_DISTANCE_MM 18.0f
#define DCAR_ARC_HANDOFF_CROSS_MM     5.0f
#define DCAR_ARC_HANDOFF_SPEED_MM_S 150.0f

static ChassisNav_Pose_t s_map_origin;
static float s_odom_origin_x;
static float s_odom_origin_y;
static float s_odom_to_map_cos;
static float s_odom_to_map_sin;
static float s_yaw_offset_deg;
static float s_last_odom_yaw;
static uint32_t s_last_odom_tick;
static uint32_t s_last_odom_frame;
static uint32_t s_next_sequence;
static uint32_t s_action_started_ms;
static uint32_t s_action_timeout_ms;
static uint32_t s_status_query_ms;
static uint32_t s_verified_after_frame;
static uint32_t s_last_task_step_ms;
static uint32_t s_near_stop_since_ms;
static float s_action_start_error_mm;
static float s_action_start_yaw_error_deg;
static float s_near_stop_x_mm;
static float s_near_stop_y_mm;
static float s_near_stop_yaw_deg;
static uint16_t s_task_id;
static uint8_t s_commands;
static bool s_turn_only;
static float s_straight_distance_scale;
static bool s_straight_braked;
static bool s_waiting_to_settle;
static bool s_resync_after_cancel;
static uint8_t s_resync_stop_samples;
static bool s_correcting_tolerance;
static bool s_short_retry_used;
static float s_target_speed_mps;
static ChassisRuntime_ArcMove_t s_arc_move;
static bool s_arc_turning;
static bool s_arc_done_ack;
static bool s_arc_lookahead_enabled;
static bool s_arc_from_lookahead;
static uint16_t s_arc_lookahead_id;
static uint32_t s_arc_lookahead_ms;
static bool s_arc_entry_trim_used;
static bool s_arc_active;
static struct {
    bool active;
    bool opened;
    bool tried;
    bool cancel_repeated;
    uint8_t still_samples;
    uint32_t started_ms;
    uint32_t last_try_ms;
    uint32_t last_frame;
} s_queue_reopen;

static void ResetQueueReopen(void)
{
    s_queue_reopen.active = false;
}

static float WrapDegrees(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle <= -180.0f) angle += 360.0f;
    return angle;
}

static uint32_t NextSequence(void)
{
    if (++s_next_sequence == 0U) ++s_next_sequence;
    return s_next_sequence;
}

static bool OdomIsFresh(void)
{
    return g_odom.fresh != 0U &&
           DCarTimer_NowMs() - g_odom.local_tick_ms <= DCAR_ODOM_TIMEOUT_MS &&
           isfinite(g_odom.n_pos_x_m) && isfinite(g_odom.n_pos_y_m) &&
           isfinite(g_odom.yaw_rad);
}

static void UpdatePose(void)
{
    ChassisNav_State_t *nav = &g_chassis_runtime.nav;
    uint32_t dt_ms = g_odom.local_tick_ms - s_last_odom_tick;
    float x_mm = (g_odom.n_pos_x_m - s_odom_origin_x) * DCAR_ODOM_MM_PER_M;
    float y_mm = (g_odom.n_pos_y_m - s_odom_origin_y) * DCAR_ODOM_MM_PER_M;
    float yaw_deg = DFCOM_RAD2DEG(g_odom.yaw_rad);

    /* 地图 yaw=0 朝 Y+。DFLink 世界系 X 对应前进，Y 对应左移。
     * 按选区校准时的航向差把世界位移旋转到地图，再加停车点坐标。
     */
    nav->pose.x_mm = s_map_origin.x_mm - x_mm * s_odom_to_map_sin -
                     y_mm * s_odom_to_map_cos;
    nav->pose.y_mm = s_map_origin.y_mm + x_mm * s_odom_to_map_cos -
                     y_mm * s_odom_to_map_sin;
    nav->pose.yaw_deg = WrapDegrees(yaw_deg + s_yaw_offset_deg);
    nav->velocity.vx_mm_s = g_odom.b_vel_x_mps * DCAR_ODOM_MM_PER_M;
    nav->velocity.vy_mm_s = g_odom.b_vel_y_mps * DCAR_ODOM_MM_PER_M;
    if (dt_ms != 0U) {
        nav->velocity.wz_deg_s = WrapDegrees(yaw_deg - s_last_odom_yaw) *
                                 1000.0f / (float)dt_ms;
    }
    s_last_odom_yaw = yaw_deg;
    s_last_odom_tick = g_odom.local_tick_ms;
    s_last_odom_frame = g_odom.frame_count;
    ++g_chassis_runtime.cycle_count;
    g_chassis_runtime.encoder_valid_mask = CHASSIS_NAV_ENCODER_ALL_VALID;
}

bool ChassisRuntime_Create(void)
{
    if (!OdomIsFresh() || !DFQueue_Begin()) return false;
    g_chassis_runtime.command_queue_ready = 1U;
    g_chassis_runtime.encoder_query_enabled = 1U;
    g_chassis_runtime.status = CHASSIS_RUNTIME_IDLE;
    g_chassis_runtime.dcar_linear_ms = 0U;
    g_chassis_runtime.dcar_arc_ms = 0U;
    g_chassis_runtime.dcar_straight_peak_mm_s = 0.0f;
    s_last_task_step_ms = DCarTimer_NowMs();
    s_arc_lookahead_enabled = true;
    ResetQueueReopen();
    return true;
}

static void FailTarget(ChassisRuntime_Fault_t fault)
{
    g_chassis_runtime.fault = fault;
    g_chassis_runtime.status = CHASSIS_RUNTIME_FAULT;
    g_chassis_runtime.nav.status = CHASSIS_NAV_FAULT;
    (void)ChassisRuntime_Stop();
}

static void FinishTarget(void)
{
    ResetQueueReopen();
    g_chassis_runtime.completed_sequence = g_chassis_runtime.active_sequence;
    g_chassis_runtime.status = CHASSIS_RUNTIME_DONE;
    g_chassis_runtime.nav.status = CHASSIS_NAV_DONE;
}

static bool SetTarget(float x_mm, float y_mm, float yaw_deg, float speed_mps,
                      bool turn_only, bool transit, uint32_t *sequence)
{
    ChassisNav_State_t *nav = &g_chassis_runtime.nav;
    if ((g_chassis_runtime.status != CHASSIS_RUNTIME_IDLE &&
         g_chassis_runtime.status != CHASSIS_RUNTIME_DONE) ||
        g_chassis_runtime.nav_initialized == 0U ||
        !ChassisRuntime_IsEncoderQueryEnabled() || !OdomIsFresh() ||
        !isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg) ||
        !isfinite(speed_mps) || speed_mps <= 0.0f) return false;

    nav->target_x_mm = x_mm;
    nav->target_y_mm = y_mm;
    nav->target_yaw_deg = WrapDegrees(yaw_deg);
    nav->transit_mode = transit;
    nav->status = CHASSIS_NAV_RUNNING;
    s_turn_only = turn_only;
    s_straight_distance_scale = 0.0f;
    s_arc_active = false;
    s_straight_braked = false;
    s_target_speed_mps = speed_mps;
    s_commands = 0U;
    s_task_id = 0U;
    s_waiting_to_settle = false;
    s_resync_after_cancel = false;
    s_resync_stop_samples = 0U;
    s_correcting_tolerance = false;
    s_short_retry_used = false;
    g_chassis_runtime.active_sequence = NextSequence();
    g_chassis_runtime.status = CHASSIS_RUNTIME_RUNNING;
    if (sequence != NULL) *sequence = g_chassis_runtime.active_sequence;
    return true;
}

static void WaitForStop(uint32_t now)
{
    ResetQueueReopen();
    s_task_id = 0U;
    s_waiting_to_settle = true;
    s_action_started_ms = now;
    s_verified_after_frame = g_odom.frame_count;
}

static bool ChassisIsStill(const ChassisNav_State_t *nav)
{
    return hypotf(nav->velocity.vx_mm_s, nav->velocity.vy_mm_s) <= 25.0f &&
           fabsf(nav->velocity.wz_deg_s) <= 8.0f;
}

ChassisRuntime_QueueResult_t ChassisRuntime_ReopenQueueStep(void)
{
    uint32_t now = DCarTimer_NowMs();
    if (!s_queue_reopen.active) {
        memset(&s_queue_reopen, 0, sizeof(s_queue_reopen));
        s_queue_reopen.active = true;
        s_queue_reopen.started_ms = now;
        s_queue_reopen.last_frame = g_odom.frame_count;
    }
    if (now - s_queue_reopen.started_ms >= DCAR_QUEUE_REOPEN_MS) {
        g_chassis_runtime.dcar_queue_error = "could not verify an empty queue while stopped";
        return CHASSIS_QUEUE_ERROR;
    }
    /* 只消费当前控制周期已经更新的里程计，握手前后各取两帧新反馈确认停稳。 */
    if (g_odom.frame_count == s_queue_reopen.last_frame || g_odom.frame_count != s_last_odom_frame ||
        !OdomIsFresh() || now - g_odom.local_tick_ms > DCAR_RECOVERY_ODOM_MAX_MS)
        return CHASSIS_QUEUE_WAIT;
    s_queue_reopen.last_frame = g_odom.frame_count;
    if (!ChassisIsStill(&g_chassis_runtime.nav)) {
        s_queue_reopen.still_samples = 0U;
        return CHASSIS_QUEUE_WAIT;
    }
    if (s_queue_reopen.still_samples < 2U) ++s_queue_reopen.still_samples;
    if (s_queue_reopen.still_samples < 2U) return CHASSIS_QUEUE_WAIT;
    if (s_queue_reopen.opened) {
        ResetQueueReopen();
        return CHASSIS_QUEUE_READY;
    }
    if (s_queue_reopen.tried && now - s_queue_reopen.last_try_ms < DCAR_QUEUE_RETRY_MS)
        return CHASSIS_QUEUE_WAIT;
    if (now - s_queue_reopen.started_ms >= DCAR_QUEUE_REOPEN_MS - DCAR_QUEUE_ATTEMPT_BUDGET_MS) {
        g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
        return CHASSIS_QUEUE_ERROR;
    }

    s_queue_reopen.tried = true;
    s_queue_reopen.last_try_ms = now;
    if (DFQueue_BeginRecovery()) {
        s_queue_reopen.opened = true;
    } else if (!DFQueue_RecoveryRetryable()) {
        g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
        return CHASSIS_QUEUE_ERROR;
    } else if (DFQueue_PeerBusy() && !s_queue_reopen.cancel_repeated &&
               now - s_queue_reopen.started_ms >= DCAR_QUEUE_CANCEL_RETRY_MS) {
        /* 车端仍有旧任务时最多补发一次取消和零速，随后只查询空闲状态。 */
        DFQueue_Cancel();
        s_queue_reopen.cancel_repeated = true;
    }
    s_queue_reopen.still_samples = 0U;
    s_queue_reopen.last_frame = g_odom.frame_count;
    return CHASSIS_QUEUE_WAIT;
}

static void RecordTargetError(ChassisNav_State_t *nav)
{
    nav->position_error_mm = hypotf(nav->target_x_mm - nav->pose.x_mm,
                                    nav->target_y_mm - nav->pose.y_mm);
    nav->heading_error_deg = WrapDegrees(nav->target_yaw_deg - nav->pose.yaw_deg);
}

static bool CanRetryShortForward(const ChassisNav_State_t *nav)
{
    float dx, dy, yaw;
    if (s_short_retry_used || s_commands >= DCAR_MAX_TARGET_COMMANDS ||
        g_chassis_runtime.dcar_task_command != CMD_LINEAR || !nav->transit_mode ||
        s_straight_distance_scale > 0.0f ||
        nav->position_error_mm > DCAR_SHORT_RETRY_DISTANCE_MM ||
        fabsf(nav->heading_error_deg) > CHASSIS_NAV_TRANSIT_HEADING_DEG) return false;

    /* 用实测车头方向分解剩余位移。只有仍在目标后方、横向偏差很小时才低速补走。 */
    dx = nav->target_x_mm - nav->pose.x_mm;
    dy = nav->target_y_mm - nav->pose.y_mm;
    yaw = DFCOM_DEG2RAD(nav->pose.yaw_deg);
    return -dx * sinf(yaw) + dy * cosf(yaw) > 0.0f &&
           fabsf(-dx * cosf(yaw) - dy * sinf(yaw)) <= DCAR_SHORT_RETRY_LATERAL_MM;
}

static bool RecoveryTargetReached(const ChassisNav_State_t *nav, float pos_tol, float yaw_tol)
{
    /* 只有普通平移可把小航向残差交给下一导航动作；转向、对接和入库
     * 必须达到原来的位置及航向要求。 */
    if (g_chassis_runtime.dcar_task_command == CMD_LINEAR && nav->transit_mode)
        yaw_tol = DCAR_TRANSIT_HANDOFF_YAW_DEG;
    return nav->position_error_mm <= pos_tol &&
           fabsf(nav->heading_error_deg) <= yaw_tol;
}

static bool CanResumeTarget(const ChassisNav_State_t *nav, float pos_tol, float yaw_tol)
{
    return RecoveryTargetReached(nav, pos_tol, yaw_tol) || CanRetryShortForward(nav);
}

static bool ConfirmNearTargetStop(const ChassisNav_State_t *nav, float position_error_mm,
                                  float heading_error_deg, bool resumable, bool new_odom,
                                  uint32_t confirm_ms)
{
    bool progressed = g_chassis_runtime.dcar_task_command == CMD_ROT ?
                      s_action_start_yaw_error_deg - fabsf(heading_error_deg) >= DCAR_NEAR_STOP_MIN_TURN_DEG :
                      s_action_start_error_mm - position_error_mm >= DCAR_NEAR_STOP_MIN_TRAVEL_MM;
    /* 必须先确实向目标走了一段或转过明显的角度。连续核对新样本的位置和速度，
     * 区分“车端还未执行”和“车端已经停下，但结束回执没到”。 */
    if (!resumable || !progressed) {
        s_near_stop_since_ms = 0U;
        return false;
    }
    if (!new_odom) return false;
    if (s_near_stop_since_ms == 0U ||
        hypotf(nav->pose.x_mm - s_near_stop_x_mm, nav->pose.y_mm - s_near_stop_y_mm) >
            DCAR_NEAR_STOP_DRIFT_MM ||
        fabsf(WrapDegrees(nav->pose.yaw_deg - s_near_stop_yaw_deg)) > DCAR_NEAR_STOP_YAW_DRIFT_DEG) {
        s_near_stop_since_ms = g_odom.local_tick_ms;
        s_near_stop_x_mm = nav->pose.x_mm;
        s_near_stop_y_mm = nav->pose.y_mm;
        s_near_stop_yaw_deg = nav->pose.yaw_deg;
        return false;
    }
    return g_odom.local_tick_ms - s_near_stop_since_ms >= confirm_ms;
}

static float ArcBaselineSpeed(void)
{
    return s_arc_move.radius_mm >= 120.0f ? DCAR_WIDE_ARC_SPEED_MPS : DCAR_ARC_SPEED_MPS;
}

static uint32_t ArcTimeoutMs(void)
{
    /* 升速会缩短理想用时，仍按原速度预算车端限速、加减速和回执延迟。 */
    return 2500U + (uint32_t)(1800.0f * s_arc_move.radius_mm * fabsf(s_arc_move.sweep_rad) /
                             (DCAR_ODOM_MM_PER_M * ArcBaselineSpeed()));
}

static bool ArcEntryReadyForLookahead(const ChassisNav_State_t *nav, float yaw_error)
{
    float a = DFCOM_DEG2RAD(s_arc_move.entry_yaw_deg);
    float dx = s_arc_move.entry_x_mm - nav->pose.x_mm;
    float dy = s_arc_move.entry_y_mm - nav->pose.y_mm;
    float forward = -dx * sinf(a) + dy * cosf(a);
    float cross = -dx * cosf(a) - dy * sinf(a);
    float along_speed = nav->velocity.vx_mm_s;

    if (s_arc_move.reverse) {
        forward = -forward;
        along_speed = -along_speed;
    }
    /* 只给圆顺路线的原始直道提前排弯。确认车在切点之前，沿正确方向减速接近。
     * 偏离中心线、已经停止或在切点补走时，仍走停稳核对的入口流程。 */
    return s_arc_lookahead_enabled && !s_arc_turning && !s_arc_entry_trim_used && s_arc_move.transit &&
           hypotf(s_arc_move.end_x_mm - s_arc_move.exit_x_mm,
                  s_arc_move.end_y_mm - s_arc_move.exit_y_mm) <= 0.1f &&
           s_arc_move.entry_mm >= DCAR_NEAR_STOP_MIN_TRAVEL_MM + DCAR_ARC_HANDOFF_DISTANCE_MM &&
           forward >= 0.0f && forward <= DCAR_ARC_HANDOFF_DISTANCE_MM &&
           fabsf(cross) <= DCAR_ARC_HANDOFF_CROSS_MM && yaw_error <= 2.0f &&
           along_speed > 25.0f && along_speed <= DCAR_ARC_HANDOFF_SPEED_MM_S &&
           fabsf(nav->velocity.vy_mm_s) <= 20.0f && fabsf(nav->velocity.wz_deg_s) <= 8.0f;
}

static void RecoverArcQueue(bool at_exit)
{
    /* 这次运行中若提前排弯缺少可靠回执，后续弯道改在切点停稳后逐条发送。 */
    if (s_arc_lookahead_id != 0U || s_arc_from_lookahead) s_arc_lookahead_enabled = false;
    s_arc_lookahead_id = 0U;
    s_arc_from_lookahead = false;
    s_arc_turning = at_exit;
    s_arc_done_ack = false;
    if (at_exit) g_chassis_runtime.dcar_task_command = CMD_ARC;
    DFQueue_Cancel();
    s_resync_after_cancel = true;
    s_resync_stop_samples = 0U;
    WaitForStop(DCarTimer_NowMs());
}

static void ArcMoveStep(uint32_t now, bool new_odom)
{
    ChassisNav_State_t *nav = &g_chassis_runtime.nav;
    float x = s_arc_turning ? s_arc_move.exit_x_mm : s_arc_move.entry_x_mm;
    float y = s_arc_turning ? s_arc_move.exit_y_mm : s_arc_move.entry_y_mm;
    float yaw = s_arc_turning ? s_arc_move.end_yaw_deg : s_arc_move.entry_yaw_deg;
    float error_mm = hypotf(x - nav->pose.x_mm, y - nav->pose.y_mm);
    float error_deg = fabsf(WrapDegrees(yaw - nav->pose.yaw_deg));
    bool in_range = error_mm <= (s_arc_turning ? DCAR_ARC_EXIT_ERROR_MM : DCAR_ARC_ENTRY_ERROR_MM) &&
                    error_deg <= (s_arc_turning ? DCAR_ARC_EXIT_YAW_DEG : CHASSIS_NAV_TRANSIT_HEADING_DEG);
    float entry_error_mm = error_mm;
    float entry_error_deg = error_deg;
    bool still = ChassisIsStill(nav);
    bool stalled_at_entry = false;
    bool trim_entry = false;
    uint8_t process, notice;

    if (s_arc_from_lookahead) {
        entry_error_mm = hypotf(s_arc_move.entry_x_mm - nav->pose.x_mm,
                                s_arc_move.entry_y_mm - nav->pose.y_mm);
        entry_error_deg = fabsf(WrapDegrees(s_arc_move.entry_yaw_deg - nav->pose.yaw_deg));
        stalled_at_entry = still && entry_error_mm <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
                           entry_error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG;
    }
    if (s_task_id != 0U) {
        if (s_arc_lookahead_id != 0U && now - g_odom.local_tick_ms > DCAR_ARC_HANDOFF_ODOM_MS) {
            FailTarget(CHASSIS_RUNTIME_FAULT_ODOM_LOST);
            return;
        }
        if (DFQueue_Status(s_task_id, &process, &notice) && process == 255U && notice != 0x11U) {
            uint8_t result = DFQueue_Wait(s_task_id, 20U);
            if (s_arc_lookahead_id != 0U && result == DF_QUEUE_WAIT_DONE) {
                /* 直线已完成。圆弧已在车端队列中，不再等切点静止或重复发送。 */
                g_chassis_runtime.dcar_task_command = CMD_ARC;
                s_task_id = s_arc_lookahead_id;
                s_arc_lookahead_id = 0U;
                s_arc_turning = true;
                s_arc_from_lookahead = true;
                s_action_started_ms = s_arc_lookahead_ms;
                s_status_query_ms = now;
                s_action_timeout_ms = ArcTimeoutMs();
                s_action_start_error_mm = hypotf(s_arc_move.exit_x_mm - s_arc_move.entry_x_mm,
                                                 s_arc_move.exit_y_mm - s_arc_move.entry_y_mm);
                s_near_stop_since_ms = 0U;
                return;
            }
            /* 已排入后续圆弧时，直线越界也须停车，不能让弯从偏离的起点继续。 */
            if (s_arc_lookahead_id != 0U && result == DF_QUEUE_WAIT_OUTSIDE_TOLERANCE) {
                FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
                return;
            }
            if (result != DF_QUEUE_WAIT_DONE && result != DF_QUEUE_WAIT_OUTSIDE_TOLERANCE) {
                g_chassis_runtime.dcar_task_ack_phase = 'D';
                g_chassis_runtime.dcar_task_notice = DFQueue_LastNotice();
                g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
                FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
                return;
            }
            s_arc_done_ack = result == DF_QUEUE_WAIT_DONE;
            WaitForStop(now);
        } else if (s_arc_lookahead_id != 0U) {
            float exit_error_mm = hypotf(s_arc_move.exit_x_mm - nav->pose.x_mm,
                                         s_arc_move.exit_y_mm - nav->pose.y_mm);
            float exit_error_deg = fabsf(WrapDegrees(s_arc_move.end_yaw_deg - nav->pose.yaw_deg));
            bool at_entry = in_range && still;
            bool at_exit = exit_error_mm <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
                           exit_error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG && still;

            if (DFQueue_Status(s_arc_lookahead_id, &process, &notice) && process == 255U && notice != 0x11U) {
                if (notice != 0U && notice != 0x27U) {
                    /* 圆弧主动报告失败或越界，保留车端原因并停车，禁止重放。 */
                    g_chassis_runtime.dcar_task_command = CMD_ARC;
                    g_chassis_runtime.dcar_task_ack_phase = 'D';
                    g_chassis_runtime.dcar_task_notice = notice;
                    FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
                    return;
                }
                /* 车端已报告圆弧完成，若实测位置仍在入口，不能在两者冲突时重发。 */
                at_entry = false;
            }
            /* 圆弧可能仍在排队，也可能已经执行，不能把直线回执晚到当成运动失败。
             * 入口/出口相距约一个弧弦，按新里程计区分两处。稳定在入口才能重新发弯，
             * 稳定在出口只能完成动作。两种情况都先取消旧队列并复核停稳位置。 */
            if (ConfirmNearTargetStop(nav, at_exit ? exit_error_mm : error_mm,
                                      at_exit ? exit_error_deg : error_deg, at_entry || at_exit,
                                      new_odom, DCAR_ARC_STOP_CONFIRM_MS)) {
                RecoverArcQueue(at_exit);
            } else if (now - s_action_started_ms >= s_action_timeout_ms &&
                       now - s_arc_lookahead_ms >= ArcTimeoutMs()) {
                nav->position_error_mm = error_mm;
                nav->heading_error_deg = error_deg;
                g_chassis_runtime.dcar_task_ack_phase = 'I';
                FailTarget(CHASSIS_RUNTIME_FAULT_TASK_TIMEOUT);
            } else if (now - s_status_query_ms >= DCAR_ARC_HANDOFF_QUERY_MS) {
                DFQueue_RequestStatus(s_task_id);
                DFQueue_RequestStatus(s_arc_lookahead_id);
                s_status_query_ms = now;
            }
        } else if (ConfirmNearTargetStop(nav, stalled_at_entry ? entry_error_mm : error_mm,
                                        stalled_at_entry ? entry_error_deg : error_deg,
                                        (stalled_at_entry || (error_mm <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
                                         error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG)) && still &&
                                        now - g_odom.local_tick_ms <= DCAR_RECOVERY_ODOM_MAX_MS,
                                        new_odom, DCAR_ARC_STOP_CONFIRM_MS) ||
                   (now - s_action_started_ms >= s_action_timeout_ms && in_range &&
                    still && now - g_odom.local_tick_ms <= DCAR_RECOVERY_ODOM_MAX_MS)) {
            /* 没收到完成但确实到达切点且停稳，取消旧任务并重新核对队列。 */
            RecoverArcQueue(s_arc_turning && !stalled_at_entry);
        } else if (now - s_action_started_ms >= s_action_timeout_ms) {
            nav->position_error_mm = error_mm;
            nav->heading_error_deg = error_deg;
            if (!s_arc_turning) g_chassis_runtime.dcar_task_ack_phase = 'I';
            FailTarget(CHASSIS_RUNTIME_FAULT_TASK_TIMEOUT);
        } else if (new_odom && now - g_odom.local_tick_ms <= DCAR_ARC_HANDOFF_ODOM_MS &&
                   ArcEntryReadyForLookahead(nav, error_deg)) {
            float speed = ArcBaselineSpeed() * DCAR_ARC_SPEED_SCALE;
            s_arc_lookahead_ms = now;
            s_arc_lookahead_id = DFQueue_ArcLookahead(s_arc_move.radius_mm / DCAR_ODOM_MM_PER_M,
                                                      s_arc_move.sweep_rad,
                                                      s_arc_move.reverse ? -speed : speed,
                                                      DF_ACCEL_VERY_LOW);
            if (s_arc_lookahead_id == 0U) {
                g_chassis_runtime.dcar_task_command = CMD_ARC;
                g_chassis_runtime.dcar_task_ack_phase = 'A';
                g_chassis_runtime.dcar_task_notice = DFQueue_LastNotice();
                g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
                if (g_chassis_runtime.dcar_task_notice != 0U) {
                    FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
                } else {
                    /* 没有入队确认时，无法知道弯有没有开始。只在停稳且仍处于
                     * 入口容差内时允许重新发这一弯。 */
                    s_arc_lookahead_enabled = false;
                    g_chassis_runtime.dcar_task_command = CMD_LINEAR;
                    RecoverArcQueue(false);
                }
            }
        } else if (now - s_status_query_ms >= DCAR_STATUS_QUERY_MS) {
            DFQueue_RequestStatus(s_task_id);
            s_status_query_ms = now;
        }
        return;
    }

    if (s_waiting_to_settle) {
        if (now - s_action_started_ms >= DCAR_SETTLE_TIMEOUT_MS) {
            FailTarget(CHASSIS_RUNTIME_FAULT_SETTLE_TIMEOUT);
            return;
        }
        if (!new_odom || g_odom.frame_count == s_verified_after_frame) return;
        if (!ChassisIsStill(nav)) {
            s_resync_stop_samples = 0U;
            return;
        }
        /* 正常回执且切点准确，仅等一帧新位姿。越界回执、补偿和恢复保持两帧。 */
        if (++s_resync_stop_samples < 2U &&
            !(s_arc_done_ack && !s_arc_entry_trim_used &&
              error_mm <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
              error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG)) return;
        if (!in_range) {
            float a = DFCOM_DEG2RAD(yaw);
            float cross = -(x - nav->pose.x_mm) * cosf(a) - (y - nav->pose.y_mm) * sinf(a);
            /* 入弯直道到位回执已结束且实测停稳时，只补一次小的纵向误差。
             * 弯中、横向跑偏、车头不正或队列未重新确认的情况继续停车。 */
            trim_entry = !s_arc_turning && !s_arc_entry_trim_used && !s_resync_after_cancel &&
                         error_mm <= DCAR_ARC_ENTRY_TRIM_MM &&
                         fabsf(cross) <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
                         error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG;
            if (!trim_entry) {
                nav->position_error_mm = error_mm;
                nav->heading_error_deg = error_deg;
                FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
                return;
            }
        }
        if (s_resync_after_cancel) {
            ChassisRuntime_QueueResult_t queue = ChassisRuntime_ReopenQueueStep();
            if (queue == CHASSIS_QUEUE_ERROR) {
                FailTarget(CHASSIS_RUNTIME_FAULT_QUEUE_CREATE);
                return;
            }
            if (queue == CHASSIS_QUEUE_WAIT) return;
            s_resync_after_cancel = false;
        }
        s_waiting_to_settle = false;
        s_resync_stop_samples = 0U;
        if (s_arc_turning) {
            /* 用实际出弯位姿计算后续直线，避免沿漂移后的旧车头方向直接冲出去。 */
            if (error_mm <= CHASSIS_NAV_TRANSIT_POSITION_MM &&
                error_deg <= CHASSIS_NAV_TRANSIT_HEADING_DEG)
                s_target_speed_mps = DCAR_ROUTE_SPEED_MPS;
            s_arc_active = false;
            if (nav->position_error_mm <= (nav->transit_mode ? CHASSIS_NAV_TRANSIT_POSITION_MM : 6.0f) &&
                fabsf(nav->heading_error_deg) <=
                    (nav->transit_mode ? CHASSIS_NAV_TRANSIT_HEADING_DEG : 2.0f))
                FinishTarget();
            return;
        }
        s_arc_turning = !trim_entry;
    }

    g_chassis_runtime.dcar_task_ack_phase = 'A';
    s_arc_done_ack = false;
    if (trim_entry) {
        float a = DFCOM_DEG2RAD(nav->pose.yaw_deg);
        float dx = x - nav->pose.x_mm;
        float dy = y - nav->pose.y_mm;
        s_arc_entry_trim_used = true;
        g_chassis_runtime.dcar_task_command = CMD_LINEAR;
        s_task_id = DFQueue_Linear((-dx * sinf(a) + dy * cosf(a)) / DCAR_ODOM_MM_PER_M,
                                   (-dx * cosf(a) - dy * sinf(a)) / DCAR_ODOM_MM_PER_M,
                                   DCAR_RETRY_SPEED_MPS, 0.0f, DF_ACCEL_VERY_LOW);
        s_action_timeout_ms = 2500U + (uint32_t)(1800.0f * error_mm /
                              (DCAR_ODOM_MM_PER_M * DCAR_RETRY_SPEED_MPS));
    } else if (s_arc_turning) {
        float speed = ArcBaselineSpeed() * DCAR_ARC_SPEED_SCALE;
        g_chassis_runtime.dcar_task_command = CMD_ARC;
        s_task_id = DFQueue_Arc(s_arc_move.radius_mm / DCAR_ODOM_MM_PER_M,
                                s_arc_move.sweep_rad,
                                s_arc_move.reverse ? -speed : speed,
                                DF_ACCEL_VERY_LOW);
        s_action_timeout_ms = ArcTimeoutMs();
    } else {
        float base_speed = DCAR_ARC_ENTRY_MPS;
        uint8_t grade = DF_ACCEL_VERY_LOW;
        /* 切点之间也有直道。按长度限制直道速度，圆弧依旧单独限速。 */
        if (s_arc_move.entry_mm >= DCAR_ARC_FAST_ENTRY_MM) {
            base_speed = DCAR_ARC_FAST_ENTRY_MPS;
            grade = DF_ACCEL_MEDIUM;
        } else if (s_arc_move.entry_mm >= DCAR_ARC_LONG_ENTRY_MM) {
            base_speed = DCAR_ARC_LONG_ENTRY_MPS;
            grade = DF_ACCEL_LOW;
        } else if (s_arc_move.entry_mm >= DCAR_ARC_MID_ENTRY_MM) {
            base_speed = DCAR_ARC_MID_ENTRY_MPS;
        }
        g_chassis_runtime.dcar_task_command = CMD_LINEAR;
        s_task_id = DFQueue_Linear((s_arc_move.reverse ? -s_arc_move.entry_mm : s_arc_move.entry_mm) /
                                   DCAR_ODOM_MM_PER_M, 0.0f,
                                   base_speed * DCAR_TRAVEL_SPEED_SCALE, 0.0f, grade);
        s_action_timeout_ms = 2500U + (uint32_t)(1800.0f * s_arc_move.entry_mm /
                              (DCAR_ODOM_MM_PER_M * fminf(base_speed, DCAR_LINEAR_TIMEOUT_SPEED_MPS)));
    }
    if (s_task_id == 0U) {
        g_chassis_runtime.dcar_task_notice = DFQueue_LastNotice();
        g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
        FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
        return;
    }
    s_action_started_ms = DCarTimer_NowMs();
    s_status_query_ms = s_action_started_ms;
    s_action_start_error_mm = s_arc_turning ? hypotf(s_arc_move.exit_x_mm - nav->pose.x_mm,
                                                     s_arc_move.exit_y_mm - nav->pose.y_mm) : error_mm;
    s_near_stop_since_ms = 0U;
}

void ChassisRuntime_TaskStep(void)
{
    ChassisNav_State_t *nav = &g_chassis_runtime.nav;
    uint32_t now = DCarTimer_NowMs();
    bool new_odom = g_odom.frame_count != s_last_odom_frame;
    float dx, dy, yaw_error, distance, yaw_rad, duration;
    float pos_tol, yaw_tol, linear_speed, forward_mm = 0.0f, left_mm = 0.0f;
    float straight_payload_m;
    uint8_t process, notice;
    bool resynced = false;
    uint32_t step_ms = now - s_last_task_step_ms;

    s_last_task_step_ms = now;
    if (g_chassis_runtime.nav_initialized == 0U ||
        g_chassis_runtime.status == CHASSIS_RUNTIME_FAULT) return;
    if (g_chassis_runtime.status == CHASSIS_RUNTIME_RUNNING && s_task_id != 0U) {
        if (g_chassis_runtime.dcar_task_command == CMD_LINEAR) g_chassis_runtime.dcar_linear_ms += step_ms;
        if (g_chassis_runtime.dcar_task_command == CMD_ARC) g_chassis_runtime.dcar_arc_ms += step_ms;
    }
    if (!OdomIsFresh() ||
        (s_straight_distance_scale > 0.0f &&
         g_chassis_runtime.status == CHASSIS_RUNTIME_RUNNING &&
         now - g_odom.local_tick_ms > DCAR_SCAN_ODOM_TIMEOUT_MS)) {
        g_chassis_runtime.encoder_valid_mask = 0U;
        /* 等码时底盘已停稳，短时丢回传只标为无效。等收到新反馈后可以继续。
         * 正在执行目标时仍立即停车并锁存故障。
         */
        if (g_chassis_runtime.status == CHASSIS_RUNTIME_RUNNING) {
            FailTarget(CHASSIS_RUNTIME_FAULT_ODOM_LOST);
        }
        return;
    }
    if (new_odom) UpdatePose();
    if (g_chassis_runtime.status != CHASSIS_RUNTIME_RUNNING) return;
    if (new_odom && s_task_id != 0U && s_straight_distance_scale == 0.0f &&
        g_chassis_runtime.dcar_task_command == CMD_LINEAR && s_action_start_error_mm >= 450.0f)
        g_chassis_runtime.dcar_straight_peak_mm_s =
            fmaxf(g_chassis_runtime.dcar_straight_peak_mm_s, hypotf(nav->velocity.vx_mm_s, nav->velocity.vy_mm_s));

    dx = nav->target_x_mm - nav->pose.x_mm;
    dy = nav->target_y_mm - nav->pose.y_mm;
    RecordTargetError(nav);
    distance = nav->position_error_mm;
    yaw_error = nav->heading_error_deg;
    pos_tol = s_straight_distance_scale > 0.0f ? DCAR_SCAN_POSITION_MM :
              (nav->transit_mode ? CHASSIS_NAV_TRANSIT_POSITION_MM : 6.0f);
    yaw_tol = nav->transit_mode ? CHASSIS_NAV_TRANSIT_HEADING_DEG : 2.0f;
    if (s_arc_active) {
        ArcMoveStep(now, new_odom);
        return;
    }
    if (s_straight_distance_scale > 0.0f) {
        yaw_rad = DFCOM_DEG2RAD(nav->target_yaw_deg);
        forward_mm = -dx * sinf(yaw_rad) + dy * cosf(yaw_rad);
        left_mm = -dx * cosf(yaw_rad) - dy * sinf(yaw_rad);
    }

    if (s_task_id != 0U) {
        if (DFQueue_Status(s_task_id, &process, &notice) && process == 255U && notice != 0x11U) {
            uint8_t result;
            /* 已确认收到终态，Wait 只取走该回执并释放本地任务槽。 */
            result = DFQueue_Wait(s_task_id, 20U);
            if (result != DF_QUEUE_WAIT_DONE) {
                g_chassis_runtime.dcar_task_ack_phase = 'D';
                g_chassis_runtime.dcar_task_notice = DFQueue_LastNotice();
                g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
                if (result != DF_QUEUE_WAIT_OUTSIDE_TOLERANCE) {
                    FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
                    return;
                }
                s_correcting_tolerance = true;
            }
            WaitForStop(now);
        } else if (s_straight_distance_scale > 0.0f && new_odom &&
                   forward_mm <= DCAR_SCAN_BRAKE_MARGIN_MM) {
            /* 加长的是 DCar 前进指令。扫码点到达后先停止，再用新 Odom 核对停靠。
             * 等码结束时主流程会重新握手，取新的车端任务编号。
             */
            DFQueue_Cancel();
            s_straight_braked = true;
            WaitForStop(DCarTimer_NowMs());
        } else {
            bool expired = now - s_action_started_ms >= s_action_timeout_ms;
            bool resumable = s_straight_distance_scale == 0.0f &&
                             now - g_odom.local_tick_ms <= DCAR_RECOVERY_ODOM_MAX_MS &&
                             CanResumeTarget(nav, pos_tol, yaw_tol);
            bool still = ChassisIsStill(nav);
            if (ConfirmNearTargetStop(nav, distance, yaw_error, resumable && still,
                                      new_odom, DCAR_NEAR_STOP_CONFIRM_MS) ||
                (expired && resumable && (still || RecoveryTargetReached(nav, pos_tol, yaw_tol)))) {
                /* 已到路点却在时限内收到不了终态时，即便车还在收尾减速，
                 * 也先取消旧任务。只有两帧确认静止、重新核对空队列才放行。
                 * 仍差一段时只允许停稳后的前向短距恢复。
                 */
                DFQueue_Cancel();
                s_resync_after_cancel = true;
                s_resync_stop_samples = 0U;
                WaitForStop(DCarTimer_NowMs());
            } else if (expired) {
                FailTarget(CHASSIS_RUNTIME_FAULT_TASK_TIMEOUT);
            } else if (now - s_status_query_ms >= DCAR_STATUS_QUERY_MS) {
                DFQueue_RequestStatus(s_task_id);
                s_status_query_ms = now;
            }
        }
        return;
    }

    if (s_waiting_to_settle) {
        /* 等待完成回执之后的新里程计。防止用动作最后一帧旧位姿误判。 */
        if (now - s_action_started_ms >= DCAR_SETTLE_TIMEOUT_MS) {
            FailTarget(CHASSIS_RUNTIME_FAULT_SETTLE_TIMEOUT);
            return;
        }
        if (!new_odom || g_odom.frame_count == s_verified_after_frame) return;
        if (!ChassisIsStill(nav)) {
            s_resync_stop_samples = 0U;
            return;
        }
        if (s_resync_after_cancel) {
            if (!CanResumeTarget(nav, pos_tol, yaw_tol)) {
                FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
                return;
            }
            if (++s_resync_stop_samples < 2U) return;
            ChassisRuntime_QueueResult_t queue = ChassisRuntime_ReopenQueueStep();
            if (queue == CHASSIS_QUEUE_ERROR) {
                FailTarget(CHASSIS_RUNTIME_FAULT_QUEUE_CREATE);
                return;
            }
            if (queue == CHASSIS_QUEUE_WAIT) return;
            /* 握手前后都要确认停稳，再检查当前目标能否安全恢复。 */
            if (!OdomIsFresh() ||
                DCarTimer_NowMs() - g_odom.local_tick_ms > DCAR_RECOVERY_ODOM_MAX_MS) {
                FailTarget(CHASSIS_RUNTIME_FAULT_ODOM_LOST);
                return;
            }
            if (g_odom.frame_count != s_last_odom_frame) UpdatePose();
            RecordTargetError(nav);
            if (!ChassisIsStill(nav)) {
                FailTarget(CHASSIS_RUNTIME_FAULT_SETTLE_TIMEOUT);
                return;
            }
            if (!CanResumeTarget(nav, pos_tol, yaw_tol)) {
                FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
                return;
            }
            s_resync_after_cancel = false;
            if (RecoveryTargetReached(nav, pos_tol, yaw_tol)) {
                s_waiting_to_settle = false;
                FinishTarget();
                return;
            }
            resynced = true;
            s_correcting_tolerance = true;
            /* 用握手结束后的新位置计算剩余量，避免重发整条行程。 */
            dx = nav->target_x_mm - nav->pose.x_mm;
            dy = nav->target_y_mm - nav->pose.y_mm;
            distance = nav->position_error_mm;
            yaw_error = nav->heading_error_deg;
        }
        s_waiting_to_settle = false;
    }

    if ((s_turn_only || distance <= pos_tol) && fabsf(yaw_error) <= yaw_tol) {
        FinishTarget();
        return;
    }
    if (s_straight_braked || s_short_retry_used || s_commands >= DCAR_MAX_TARGET_COMMANDS) {
        FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
        return;
    }
    if (s_correcting_tolerance &&
        (resynced || distance > DCAR_RETRY_DISTANCE_MM ||
         fabsf(yaw_error) > DCAR_RETRY_HEADING_DEG)) {
        if (!CanRetryShortForward(nav)) {
            FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
            return;
        }
        /* 同一目标只允许一次这个补走；仍未到位就保留实际剩余距离并停车。 */
        s_short_retry_used = true;
    }

    if (s_straight_distance_scale > 0.0f) {
        /* 用起步朝向计算纵向剩余距离，车头始终朝扫码点。
         * 对不上的横向位置或航向交给现场校准，避免自动倒车、横移或转向。
         */
        if (forward_mm <= 0.0f || fabsf(left_mm) > pos_tol ||
            fabsf(yaw_error) > yaw_tol) {
            FailTarget(CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED);
            return;
        }
    }

    /* 每条命令是相对车体的有限位移。完成后只对剩余误差发修正，
     * 丢反馈或修正仍不到位会取消队列，避免无限重复走同一段。
     */
    duration = fabsf(DFCOM_DEG2RAD(yaw_error)) / DCAR_TURN_TIMEOUT_RAD_S;
    g_chassis_runtime.dcar_task_ack_phase = 'A';
    /* 正常完成回执也可能留下里程计尾差。后续补走统一按低速下发。 */
    linear_speed = (s_commands != 0U || s_correcting_tolerance) ?
                   fminf(s_target_speed_mps, DCAR_RETRY_SPEED_MPS) : s_target_speed_mps;
    if (s_straight_distance_scale > 0.0f) {
        g_chassis_runtime.dcar_task_command = CMD_LINEAR;
        straight_payload_m = forward_mm / DCAR_ODOM_MM_PER_M;
        if (s_commands == 0U) {
            /* 保留原有首条长指令，再按校准后的里程计在扫码点停车。 */
            straight_payload_m = fmaxf(straight_payload_m,
                                       forward_mm * 0.001f * s_straight_distance_scale);
        }
        s_task_id = DFQueue_Linear(straight_payload_m, 0.0f, linear_speed, 0.0f,
                                  DF_ACCEL_VERY_LOW);
        duration = straight_payload_m / linear_speed;
    } else if (s_turn_only || distance <= pos_tol) {
        float turn_speed = DCAR_PRECISION_TURN_RAD_S;
        if (s_turn_only && s_commands == 0U && fabsf(yaw_error) > DCAR_FAST_TURN_MIN_ANGLE_DEG) {
            turn_speed = nav->transit_mode ? DCAR_ROUTE_TURN_RAD_S : DCAR_STATION_TURN_RAD_S;
        }
        g_chassis_runtime.dcar_task_command = CMD_ROT;
        s_task_id = DFQueue_Rotate(DFCOM_DEG2RAD(yaw_error), turn_speed);
    } else {
        float forward, lateral;
        uint8_t grade = DF_ACCEL_VERY_LOW;
        g_chassis_runtime.dcar_task_command = CMD_LINEAR;
        yaw_rad = DFCOM_DEG2RAD(nav->pose.yaw_deg);
        /* 地图误差是实地毫米，发指令时反算为车端里程计的米。 */
        forward = -dx * sinf(yaw_rad) + dy * cosf(yaw_rad);
        lateral = -dx * cosf(yaw_rad) - dy * sinf(yaw_rad);
        /* 长直道在车头对准时提升加速度，微调、横移和停车继续低速缓起。 */
        if (nav->transit_mode && s_commands == 0U && linear_speed >= 0.50f &&
            fabsf(lateral) <= 20.0f && fabsf(yaw_error) <= yaw_tol &&
            fabsf(forward) >= 450.0f)
            grade = fabsf(forward) >= 700.0f ? DF_ACCEL_MEDIUM : DF_ACCEL_LOW;
        s_task_id = DFQueue_Linear(forward / DCAR_ODOM_MM_PER_M, lateral / DCAR_ODOM_MM_PER_M,
                                  linear_speed,
                                  fabsf(yaw_error) > yaw_tol ? DFCOM_DEG2RAD(yaw_error) : 0.0f,
                                  grade);
        duration += distance / DCAR_ODOM_MM_PER_M /
                    fminf(linear_speed, DCAR_LINEAR_TIMEOUT_SPEED_MPS);
    }
    ++s_commands;
    if (s_task_id == 0U) {
        g_chassis_runtime.dcar_task_notice = DFQueue_LastNotice();
        g_chassis_runtime.dcar_queue_error = DFQueue_LastError();
        FailTarget(CHASSIS_RUNTIME_FAULT_TASK_REJECTED);
        return;
    }
    s_action_started_ms = DCarTimer_NowMs();
    s_status_query_ms = s_action_started_ms;
    s_action_timeout_ms = 2500U + (uint32_t)(duration * 1800.0f);
    s_action_start_error_mm = distance;
    s_action_start_yaw_error_deg = fabsf(yaw_error);
    s_near_stop_since_ms = 0U;
}

bool ChassisRuntime_DriveStraightTo(float x_mm, float y_mm, float yaw_deg,
                                    float speed_mps, float distance_scale, uint32_t *sequence)
{
    if (!isfinite(distance_scale) || distance_scale < 1.0f) return false;
    if (!SetTarget(x_mm, y_mm, yaw_deg, speed_mps, false, true, sequence)) return false;
    s_straight_distance_scale = distance_scale;
    return true;
}

bool ChassisRuntime_GotoXY(float x_mm, float y_mm, float yaw_deg,
                          uint32_t *sequence)
{
    return SetTarget(x_mm, y_mm, yaw_deg, DCAR_ROUTE_SPEED_MPS, false, false, sequence);
}

bool ChassisRuntime_GotoXYLimited(float x_mm, float y_mm, float yaw_deg,
                                 float max_rpm, uint32_t *sequence)
{
    /* 旧路径层仍用 RPM 表达限速比例。DCar 实际按 m/s 限速。 */
    return SetTarget(x_mm, y_mm, yaw_deg, fminf(max_rpm * 0.0015f, DCAR_ROUTE_SPEED_MPS),
                     false, false, sequence);
}

bool ChassisRuntime_GotoXYTransit(float x_mm, float y_mm, float yaw_deg,
                                 uint32_t *sequence)
{
    return SetTarget(x_mm, y_mm, yaw_deg, DCAR_ROUTE_SPEED_MPS, false, true, sequence);
}

bool ChassisRuntime_GotoXYViaArc(const ChassisRuntime_ArcMove_t *move, uint32_t *sequence)
{
    if (move == NULL || !isfinite(move->entry_mm) ||
        !isfinite(move->entry_x_mm) || !isfinite(move->entry_y_mm) || !isfinite(move->entry_yaw_deg) ||
        !isfinite(move->exit_x_mm) || !isfinite(move->exit_y_mm) ||
        !isfinite(move->radius_mm) || !isfinite(move->sweep_rad) ||
        !(move->entry_mm > 0.0f &&
          move->radius_mm > 0.0f && fabsf(move->sweep_rad) > 0.0f) ||
        !SetTarget(move->end_x_mm, move->end_y_mm, move->end_yaw_deg,
                   DCAR_ARC_EXIT_MPS, false, move->transit, sequence)) return false;
    s_arc_move = *move;
    s_arc_turning = false;
    s_arc_done_ack = false;
    s_arc_entry_trim_used = false;
    s_arc_lookahead_id = 0U;
    s_arc_from_lookahead = false;
    s_arc_active = true;
    return true;
}

bool ChassisRuntime_GotoXYLimitedTransit(float x_mm, float y_mm, float yaw_deg,
                                        float max_rpm, uint32_t *sequence)
{
    return SetTarget(x_mm, y_mm, yaw_deg, fminf(max_rpm * 0.0015f, DCAR_ROUTE_SPEED_MPS),
                     false, true, sequence);
}

bool ChassisRuntime_TurnTo(float yaw_deg, uint32_t *sequence)
{
    return SetTarget(g_chassis_runtime.nav.pose.x_mm, g_chassis_runtime.nav.pose.y_mm,
                     yaw_deg, DCAR_ROUTE_SPEED_MPS, true, false, sequence);
}

bool ChassisRuntime_TurnToTransit(float yaw_deg, uint32_t *sequence)
{
    return SetTarget(g_chassis_runtime.nav.pose.x_mm, g_chassis_runtime.nav.pose.y_mm,
                     yaw_deg, DCAR_ROUTE_SPEED_MPS, true, true, sequence);
}

bool ChassisRuntime_CorrectPoseWithSequence(float x_mm, float y_mm, float yaw_deg,
                                          uint32_t *sequence)
{
    if (!g_chassis_runtime.command_queue_ready || !OdomIsFresh() ||
        (g_chassis_runtime.status != CHASSIS_RUNTIME_IDLE &&
         g_chassis_runtime.status != CHASSIS_RUNTIME_DONE) ||
        !isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg)) return false;
    s_map_origin.x_mm = x_mm;
    s_map_origin.y_mm = y_mm;
    s_odom_origin_x = g_odom.n_pos_x_m;
    s_odom_origin_y = g_odom.n_pos_y_m;
    s_yaw_offset_deg = WrapDegrees(yaw_deg - DFCOM_RAD2DEG(g_odom.yaw_rad));
    s_odom_to_map_cos = cosf(DFCOM_DEG2RAD(s_yaw_offset_deg));
    s_odom_to_map_sin = sinf(DFCOM_DEG2RAD(s_yaw_offset_deg));
    s_last_odom_tick = g_odom.local_tick_ms;
    g_chassis_runtime.nav.velocity.wz_deg_s = 0.0f;
    UpdatePose();
    g_chassis_runtime.nav_initialized = 1U;
    g_chassis_runtime.active_sequence = NextSequence();
    FinishTarget();
    if (sequence != NULL) *sequence = g_chassis_runtime.completed_sequence;
    return true;
}

bool ChassisRuntime_CorrectPose(float x_mm, float y_mm, float yaw_deg)
{
    return ChassisRuntime_CorrectPoseWithSequence(x_mm, y_mm, yaw_deg, NULL);
}

bool ChassisRuntime_Stop(void)
{
    if (!g_chassis_runtime.command_queue_ready) return false;
    DFQueue_Cancel();
    s_arc_active = false;
    s_task_id = 0U;
    g_chassis_runtime.active_sequence = 0U;
    g_chassis_runtime.command_queue_ready = 0U;
    if (g_chassis_runtime.status != CHASSIS_RUNTIME_FAULT) {
        g_chassis_runtime.status = CHASSIS_RUNTIME_IDLE;
        g_chassis_runtime.nav.status = CHASSIS_NAV_IDLE;
    }
    return true;
}

/* 沿用路径层的反馈开关语义，车端里程计订阅保持开启。 */
void ChassisRuntime_SetEncoderQueryEnabled(bool enabled)
{
    g_chassis_runtime.encoder_query_enabled = enabled;
}

bool ChassisRuntime_IsEncoderQueryEnabled(void)
{
    return g_chassis_runtime.encoder_query_enabled != 0U;
}
