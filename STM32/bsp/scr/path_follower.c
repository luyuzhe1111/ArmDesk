#include "path_follower.h"

#include <math.h>
#include <string.h>

#include "chassis_runtime.h"

PathFollower_State_t g_path_follower;

static path_plan_result_t s_plan;
static PathPlan_StartProfile_t s_start_profile;
static uint32_t s_exit_resume_cycle;
static uint32_t s_start_exit_cycle;
static uint8_t s_use_actual_edge_start;
static uint8_t s_direct_scan_clearance_pending;
static uint8_t s_move_edge_count;
static bool s_move_reversed;
static bool s_scan_reverse_route;
static bool s_axis_pending;
static bool s_drive_only;
static bool s_station_approached;
static float s_station_arrival_x_mm;
static float s_station_arrival_y_mm;
static bool (*s_execute_arc)(const ChassisRuntime_ArcMove_t *, uint32_t *);

/*
 * 离站安全点：地图中的车辆中心坐标，单位mm。
 * 视觉定位贴近圆环后先回到这里，再原地转向。
 * 若修改地图中的加工/暂存节点，也需同步修改这些坐标。
 * 270x300车体自旋半径约201.8 mm；机构收回后再离站，实车核对圆环余量。
 */
/* 两圈原料共用：先保持-90度移到(1200,300)，到位后才转向下一段。
 * 当前A*原料节点为(1280,300)，不修改地图；后续转向从实际离站位置计算。
 */
#define PATH_EXIT_RAW_X_MM         1200.0f
#define PATH_EXIT_RAW_Y_MM          300.0f
#define PATH_EXIT_PROCESS_X_MM     1200.0f
#define PATH_EXIT_PROCESS_Y_MM     2000.0f
#define PATH_EXIT_STORAGE_X_MM     2000.0f
#define PATH_EXIT_STORAGE_Y_MM     1200.0f
#define PATH_EXIT_MAX_RPM            60.0f
#define PATH_EXIT_FEEDBACK_CYCLES       2U
#define PATH_EXIT_FEEDBACK_TIMEOUT     50U /* 约1秒未恢复有效回读则停止路径。 */
#define PATH_START_EXIT_MAX_RPM        80.0f
#define PATH_START_EXIT_TIMEOUT_CYCLES 400U /* 20ms周期约8秒，离站异常不能一直跑。 */
#define PATH_GRID1_EXIT_TIMEOUT_CYCLES 700U /* 1号格绕行先横移600mm，给两条轴向动作留出时间。 */
#define PATH_PARK_MAX_RPM               60.0f /* 本区安全点到蓝块中心，严格入库。 */
#define PATH_SCAN_EXIT_MAX_RPM         3000.0f /* 扫码后沿底边直行，指令4.50 m/s。 */
#define PATH_REVERSE_MAX_RPM           1507.5f /* 倒行通过已规划的直道，指令约2.26 m/s。 */
#define PATH_TRAVEL_YAW_BLEND_DEG         8.0f
#define PATH_ARC_OPEN_RADIUS_MM         120.0f
#define PATH_ARC_TIGHT_RADIUS_MM         80.0f
#define PATH_ARC_MIN_STRAIGHT_MM        100.0f
#define PATH_ARC_SAMPLES                 16U
#define PATH_DOCK_MAX_RPM               120.0f
#define PATH_DOCK_HEADING_TOL_DEG         2.0f
#define PATH_MAP_TEST_APPROACH_MM        25.0f /* 路点停稳后沿单轴靠近工位。 */
#define PATH_AXIS_PARK_MAX_RPM           80.0f
#define PATH_MAP_TEST_GRID1_START_RPM  360.0f /* 1号格绕行的出库两段，DCar指令0.54 m/s。 */
#define PATH_MAP_TEST_PARK_MAX_RPM      320.0f /* 联调入库的平移，DCar指令0.48 m/s。 */
#define PATH_PARK_TOWARD_Y_ZERO_MM       10.0f
#define PATH_PARK_X_EDGE_MARGIN_MM       15.0f
#define PATH_PARK_Y_EDGE_MARGIN_MM       12.0f
#define PATH_MAP_TEST_CLEARANCE_MAX_RPM  90.0f /* 扫码后横移到转弯安全线，DCar指令 0.135 m/s。 */

static uint8_t PathFollower_GetExitTarget(uint8_t stage,
                                         float *x, float *y, float *yaw)
{
    if (stage == 1U || stage == 4U) {
        *x = PATH_EXIT_RAW_X_MM;
        *y = PATH_EXIT_RAW_Y_MM;
        *yaw = -90.0f;
        return 1U;
    }
    if (stage == 2U || stage == 5U) {
        *x = PATH_EXIT_PROCESS_X_MM;
        *y = PATH_EXIT_PROCESS_Y_MM;
        *yaw = 90.0f;
        return 1U;
    }
    if (stage == 3U || stage == 6U) {
        *x = PATH_EXIT_STORAGE_X_MM;
        *y = PATH_EXIT_STORAGE_Y_MM;
        *yaw = 0.0f;
        return 1U;
    }
    return 0U;
}

static void PathFollower_AdvanceStage(void)
{
    g_path_follower.stage_index++;
#if PP_TASK_LAPS == 1
    /* 第一圈暂存动作和原有安全离站均完成后，直接走第7段回家。
     * 不把4/5/6设成空动作来假装经过，避免触发第二圈对接或机构动作。
     */
    if (g_path_follower.stage_index == 4U) g_path_follower.stage_index = 7U;
#endif
    g_path_follower.edge_index = 0U;
    g_path_follower.active_sequence = 0U;
    g_path_follower.status = PATH_FOLLOWER_WAIT_CHASSIS;
}

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static void PathFollower_SetFault(PathFollower_Fault_t fault)
{
    g_path_follower.fault = fault;
    g_path_follower.status = PATH_FOLLOWER_FAULT;
    (void)ChassisRuntime_Stop();
}

static bool PathFollower_MovePosition(float x, float y, float yaw, float rpm, bool transit,
                                      bool y_first, uint32_t *sequence)
{
    s_axis_pending = false;
    if (s_plan.orthogonal) {
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        /* 起步、入库和工位偏移拆成两次轴向移动，保持车头不斜切。 */
        if (fabsf(chassis.nav.pose.x_mm - x) > CHASSIS_NAV_TRANSIT_POSITION_MM &&
            fabsf(chassis.nav.pose.y_mm - y) > CHASSIS_NAV_TRANSIT_POSITION_MM) {
            s_axis_pending = true;
            if (y_first) x = chassis.nav.pose.x_mm;
            else y = chassis.nav.pose.y_mm;
        }
    }
    return transit ? ChassisRuntime_GotoXYLimitedTransit(x, y, yaw, rpm, sequence)
                   : ChassisRuntime_GotoXYLimited(x, y, yaw, rpm, sequence);
}

static bool PathFollower_ContinueAxis(float rpm, bool transit, bool y_first)
{
    if (!s_axis_pending) return false;
    if (!PathFollower_MovePosition(g_path_follower.target_x_mm, g_path_follower.target_y_mm,
                                   g_path_follower.target_yaw_deg, rpm, transit, y_first,
                                   &g_path_follower.active_sequence)) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
    }
    return true;
}

/*
 * 三个工位的视觉、夹爪和扫码器都从车辆右侧工作。
 * 航向0度车头朝Y+，此时车辆右侧朝X+：
 * 原料区位于车辆Y-侧，所以航向-90度；
 * 加工区位于车辆Y+侧，所以航向+90度；
 * 暂存区位于车辆X+侧，所以航向0度。
 */
static uint8_t PathFollower_GetDockingYaw(uint8_t completed_stage,
                                          float *yaw_deg)
{
    if (yaw_deg == NULL) return 0U;

    /* 最终回库按Start时锁定的配置执行，不受之后误改全局选区影响。 */
    if (completed_stage == PP_MAX_STAGES - 1U) return 0U;

    /* 和A*共用朝向表，修改工位朝向后规划成本与执行保持一致。 */
    return (uint8_t)path_plan_stage_docking_yaw(completed_stage, yaw_deg);
}

static void PathFollower_MoveIntoParking(float yaw_deg, float rpm)
{
    uint32_t sequence = 0U;
    float park_x_mm = s_start_profile.park_x_mm;
    float park_y_mm = s_start_profile.park_y_mm;
    bool direct = false;
    bool accepted;

    if (s_plan.orthogonal && s_drive_only && s_start_profile.zone == PP_START_ZONE_2) {
        float yaw_rad = yaw_deg * ((float)M_PI / 180.0f);
        float cos_yaw = fabsf(cosf(yaw_rad));
        float sin_yaw = fabsf(sinf(yaw_rad));
        float half_x_mm = 0.5f * (PP_ROBOT_SIZE_X_MM * cos_yaw + PP_ROBOT_SIZE_Y_MM * sin_yaw);
        float half_y_mm = 0.5f * (PP_ROBOT_SIZE_X_MM * sin_yaw + PP_ROBOT_SIZE_Y_MM * cos_yaw);

        /* 场地图 Y=0 对应固件 Y=2400。往该线靠近的幅度受当前车身包络限制，
         * 最后沿 X 轴进库时也给车头或车尾留出外边线余量。 */
        park_y_mm = fminf(park_y_mm + PATH_PARK_TOWARD_Y_ZERO_MM,
                          PP_FIELD_SIZE_MM - half_y_mm - PATH_PARK_Y_EDGE_MARGIN_MM);
        park_x_mm = fmaxf(park_x_mm, half_x_mm + PATH_PARK_X_EDGE_MARGIN_MM);
        direct = path_plan_translation_clear(s_plan.occupied_grid_mask,
                                             g_chassis_runtime.nav.pose.x_mm, g_chassis_runtime.nav.pose.y_mm,
                                             park_x_mm, park_y_mm, half_x_mm, half_y_mm) != 0;
    }
    if (direct) {
        s_axis_pending = false;
        accepted = ChassisRuntime_GotoXYLimited(park_x_mm, park_y_mm, yaw_deg, rpm, &sequence);
    } else {
        /* 斜向平移会碰到障碍的扩张包络时，仍走原有 Y 优先的入库走廊。 */
        accepted = PathFollower_MovePosition(park_x_mm, park_y_mm, yaw_deg, rpm, false, true, &sequence);
    }
    if (!accepted) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
        return;
    }
    g_path_follower.target_x_mm = park_x_mm;
    g_path_follower.target_y_mm = park_y_mm;
    g_path_follower.target_yaw_deg = yaw_deg;
    g_path_follower.active_sequence = sequence;
    g_path_follower.status = PATH_FOLLOWER_PARKING_MOVING;
}

static bool PathFollower_UsesShortApproach(uint8_t stage)
{
    return s_plan.orthogonal && s_drive_only && stage >= 1U && stage <= 6U;
}

static void PathFollower_ApproachStation(uint8_t stage, float docking_yaw_deg)
{
    ChassisRuntime_State_t chassis;
    float x_mm, y_mm;

    ChassisRuntime_GetState(&chassis);
    s_station_arrival_x_mm = chassis.nav.pose.x_mm;
    s_station_arrival_y_mm = chassis.nav.pose.y_mm;
    x_mm = s_station_arrival_x_mm;
    y_mm = s_station_arrival_y_mm;
    /* 右侧已对准工位，沿单轴横移靠近。原料在 Y-，粗加工在 Y+，暂存在 X+。 */
    if (stage == 1U || stage == 4U) y_mm -= PATH_MAP_TEST_APPROACH_MM;
    else if (stage == 2U || stage == 5U) y_mm += PATH_MAP_TEST_APPROACH_MM;
    else x_mm += PATH_MAP_TEST_APPROACH_MM;
    if (!PathFollower_MovePosition(x_mm, y_mm, docking_yaw_deg, PATH_DOCK_MAX_RPM,
                                   false, false, &g_path_follower.active_sequence)) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
        return;
    }
    s_station_approached = true;
    g_path_follower.target_x_mm = x_mm;
    g_path_follower.target_y_mm = y_mm;
    g_path_follower.target_yaw_deg = docking_yaw_deg;
    g_path_follower.status = PATH_FOLLOWER_DOCKING_MOVING;
}

static void PathFollower_FinishWaypoint(void)
{
    g_path_follower.completed_waypoints += s_move_edge_count;
    g_path_follower.edge_index += s_move_edge_count;

    if (g_path_follower.edge_index >=
        (uint8_t)s_plan.length[g_path_follower.stage_index]) {
        float docking_yaw;
        uint32_t sequence;

        /* 每段先停到路点，再处理扫码、工位靠近或入库。 */
        g_path_follower.completed_stage = g_path_follower.stage_index;
        g_path_follower.signed_edge = 0;

        if (g_path_follower.completed_stage == PP_MAX_STAGES - 1U &&
            s_start_profile.final_parking_required != 0U) {
            ChassisRuntime_State_t chassis;
            ChassisRuntime_GetState(&chassis);
            /* 确实到达本区安全点后才入库。固定入库段不计入 A* 边数。 */
            if (chassis.status != CHASSIS_RUNTIME_DONE ||
                chassis.nav_initialized == 0U || chassis.encoder_query_enabled == 0U ||
                chassis.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID ||
                !isfinite(chassis.nav.pose.x_mm) || !isfinite(chassis.nav.pose.y_mm) ||
                hypotf(chassis.nav.pose.x_mm - g_path_follower.target_x_mm,
                       chassis.nav.pose.y_mm - g_path_follower.target_y_mm) >
                    CHASSIS_NAV_TRANSIT_POSITION_MM) {
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
                return;
            }
            if (s_plan.orthogonal && s_drive_only) {
                PathFollower_MoveIntoParking(chassis.nav.pose.yaw_deg, PATH_MAP_TEST_PARK_MAX_RPM);
                return;
            }
            sequence = 0U;
            if (!ChassisRuntime_TurnTo(s_start_profile.park_yaw_deg, &sequence)) {
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
                return;
            }
            g_path_follower.active_sequence = sequence;
            g_path_follower.target_yaw_deg = s_start_profile.park_yaw_deg;
            g_path_follower.status = PATH_FOLLOWER_PARKING_TURN;
            return;
        }

        if (PathFollower_GetDockingYaw(g_path_follower.completed_stage,
                                       &docking_yaw) != 0U) {
            if (PathFollower_UsesShortApproach(g_path_follower.completed_stage)) {
                float yaw_error = remainderf(docking_yaw - g_chassis_runtime.nav.pose.yaw_deg, 360.0f);
                if (fabsf(yaw_error) <= PATH_DOCK_HEADING_TOL_DEG) {
                    PathFollower_ApproachStation(g_path_follower.completed_stage, docking_yaw);
                    return;
                }
            }
            sequence = 0U;
            if (!ChassisRuntime_TurnTo(docking_yaw, &sequence)) {
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
                return;
            }
            g_path_follower.active_sequence = sequence;
            g_path_follower.target_yaw_deg = docking_yaw;
            g_path_follower.status = PATH_FOLLOWER_DOCKING_TURN;
        } else {
            g_path_follower.status = PATH_FOLLOWER_WAIT_ACTION;
        }
    } else {
        g_path_follower.status = PATH_FOLLOWER_WAIT_CHASSIS;
    }
}

bool PathFollower_Start(const path_plan_result_t *plan)
{
    uint16_t total = 0U;
    uint8_t stage;

    memset(&g_path_follower, 0, sizeof(g_path_follower));
    if (plan == NULL) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_PLAN);
        return false;
    }

    /* start_zone=0兼容旧工程手动构造的规划结果；非0必须和当前选区一致。 */
    if (plan->start_zone != 0U && plan->start_zone != path_plan_get_start_zone()) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_PLAN);
        return false;
    }

    for (stage = 0U; stage < PP_MAX_STAGES; stage++) {
        if (plan->ok[stage] == 0 || plan->length[stage] < 0 ||
            plan->length[stage] > PP_MAX_PATH_LEN) {
            PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_PLAN);
            return false;
        }
        total = (uint16_t)(total + (uint16_t)plan->length[stage]);
    }
    if (total == 0U) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_PLAN);
        return false;
    }

    s_plan = *plan;
    s_start_profile = path_plan_route_start_profile(plan);
    s_exit_resume_cycle = 0U;
    s_start_exit_cycle = 0U;
    s_use_actual_edge_start = 0U;
    s_direct_scan_clearance_pending = 0U;
    s_move_edge_count = 1U;
    s_axis_pending = false;
    s_station_approached = false;
    s_scan_reverse_route = false;
    if (s_plan.orthogonal && s_plan.length[0] > 1) {
        float sx, sy, tx, ty;
        if (path_plan_route_edge_points(&s_plan, 0, s_plan.edge_path[0][s_plan.length[0] - 1],
                                        &sx, &sy, &tx, &ty)) {
            float approach_yaw = atan2f(-(tx - sx), ty - sy) * (180.0f / (float)M_PI);
            s_scan_reverse_route = fabsf(remainderf(approach_yaw - PP_SCAN_RIGHT_YAW_DEG,
                                                  360.0f)) > 100.0f;
        }
    }
    g_path_follower.completed_stage = 0xFFU;
    g_path_follower.start_zone = s_start_profile.zone;
    g_path_follower.total_waypoints = total;
    g_path_follower.status = PATH_FOLLOWER_WAIT_CHASSIS;
    return true;
}

bool PathFollower_StartAtScanner(const path_plan_result_t *plan, float x_mm,
                                 float y_mm, float yaw_deg)
{
    if (!PathFollower_Start(plan)) return false;

    /* 已到第 0 段终点，等扫码放行后从第 1 段前往原料区。 */
    g_path_follower.completed_stage = 0U;
    g_path_follower.edge_index = (uint8_t)s_plan.length[0];
    g_path_follower.completed_waypoints = g_path_follower.edge_index;
    g_path_follower.startup_exit_done = 1U;
    g_path_follower.target_x_mm = x_mm;
    g_path_follower.target_y_mm = y_mm;
    g_path_follower.target_yaw_deg = yaw_deg;
    g_path_follower.status = PATH_FOLLOWER_WAIT_ACTION;
    /* 沿 Y 直行停在扫码线，下一条边用实车位置出发。 */
    s_use_actual_edge_start = 1U;
    s_direct_scan_clearance_pending = 1U;
    return true;
}

bool PathFollower_StartWithExitYaw(const path_plan_result_t *plan, float exit_yaw_deg)
{
    if (!PathFollower_Start(plan)) return false;
    s_start_profile.exit_yaw_deg = exit_yaw_deg;
    return true;
}

/* 只省去普通路径上的重复转向，不越过工位严格对接或离站避让。
 * 读取一致的反馈快照；转速仍大、回读关闭/无效时不允许直接前进。
 * 残余航向由GotoXY闭环在下一段行驶中继续修正。
 */
static uint8_t PathFollower_HeadingReady(float target_yaw)
{
    ChassisRuntime_State_t chassis;
    float error;
    float tolerance = CHASSIS_NAV_TRANSIT_HEADING_DEG;
    ChassisRuntime_GetState(&chassis);
    if (chassis.nav_initialized == 0U || chassis.encoder_query_enabled == 0U ||
        chassis.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID ||
        (chassis.status != CHASSIS_RUNTIME_IDLE && chassis.status != CHASSIS_RUNTIME_DONE) ||
        chassis.turn_phase != CHASSIS_TURN_PHASE_NONE ||
        !isfinite(chassis.nav.pose.yaw_deg) ||
        !isfinite(chassis.nav.velocity.wz_deg_s) ||
        !isfinite(chassis.nav.velocity.vx_mm_s) ||
        !isfinite(chassis.nav.velocity.vy_mm_s)) return 0U;
    error = target_yaw - chassis.nav.pose.yaw_deg;
    while (error > 180.0f) error -= 360.0f;
    while (error <= -180.0f) error += 360.0f;
    if (s_execute_arc != NULL && s_direct_scan_clearance_pending == 0U)
        tolerance = PATH_TRAVEL_YAW_BLEND_DEG;
    return (fabsf(error) <= tolerance &&
            fabsf(chassis.nav.velocity.wz_deg_s) <= CHASSIS_NAV_TRANSIT_YAW_RATE_DEG_S &&
            hypotf(chassis.nav.velocity.vx_mm_s, chassis.nav.velocity.vy_mm_s) <=
                CHASSIS_NAV_TRANSIT_SPEED_MM_S) ? 1U : 0U;
}

void PathFollower_SetArcExecutor(bool (*execute)(const ChassisRuntime_ArcMove_t *, uint32_t *))
{
    s_execute_arc = execute;
}

void PathFollower_SetDriveOnly(bool enabled)
{
    s_drive_only = enabled;
}

static bool PathFollower_TryArc(uint32_t *sequence)
{
    const uint8_t stage = g_path_follower.stage_index;
    const uint8_t next = g_path_follower.edge_index + s_move_edge_count;
    float bx, by, ix, iy, ox, oy, entry, exit, trim, sweep, center_x, center_y;
    float rx, ry, yaw_error;
    float yaw_offset = s_plan.orthogonal && s_move_reversed ? 180.0f : 0.0f;
    const float radii[] = {PATH_ARC_OPEN_RADIUS_MM, PATH_ARC_TIGHT_RADIUS_MM};
    unsigned choice;
    ChassisRuntime_State_t chassis;
    ChassisRuntime_ArcMove_t move;

    /* 只圆顺同一段任务中的转角。扫码线后的贴边横移必须照原流程完成。 */
    if (s_execute_arc == NULL || (stage == 1U && s_direct_scan_clearance_pending != 0U) ||
        next >= (uint8_t)s_plan.length[stage] ||
        !path_plan_route_edge_points(&s_plan, stage, s_plan.edge_path[stage][next], &bx, &by,
                                     &move.end_x_mm, &move.end_y_mm) ||
        hypotf(bx - g_path_follower.target_x_mm, by - g_path_follower.target_y_mm) > 0.1f)
        return false;
    ChassisRuntime_GetState(&chassis);
    ix = bx - chassis.nav.pose.x_mm;
    iy = by - chassis.nav.pose.y_mm;
    ox = move.end_x_mm - bx;
    oy = move.end_y_mm - by;
    entry = hypotf(ix, iy);
    exit = hypotf(ox, oy);
    if (!(entry > PATH_ARC_MIN_STRAIGHT_MM && exit > PATH_ARC_MIN_STRAIGHT_MM))
        return false;
    yaw_error = atan2f(-ix, iy) * (180.0f / (float)M_PI) + yaw_offset - chassis.nav.pose.yaw_deg;
    if (fabsf(remainderf(yaw_error, 360.0f)) > 1.5f) return false;
    ix /= entry;
    iy /= entry;
    ox /= exit;
    oy /= exit;
    sweep = atan2f(ix * oy - iy * ox, ix * ox + iy * oy);
    /* 避免把小偏角、掉头以及极短折线当作圆弧。 */
    if (fabsf(sweep) < 1.13f || fabsf(sweep) > 2.01f) return false;
    /* 空旷处优先走大半径，狭窄路口按车身包络重新校验小半径。 */
    for (choice = 0U; choice < sizeof(radii) / sizeof(radii[0]); ++choice) {
        unsigned sample;
        move.radius_mm = radii[choice];
        trim = move.radius_mm * tanf(fabsf(sweep) * 0.5f);
        if (entry < trim + PATH_ARC_MIN_STRAIGHT_MM ||
            exit < trim + PATH_ARC_MIN_STRAIGHT_MM) continue;
        rx = copysignf(move.radius_mm, sweep) * iy;
        ry = -copysignf(move.radius_mm, sweep) * ix;
        center_x = bx - ix * trim - rx;
        center_y = by - iy * trim - ry;
        for (sample = 0U; sample <= PATH_ARC_SAMPLES; ++sample) {
            float angle = sweep * (float)sample / (float)PATH_ARC_SAMPLES;
            float x = center_x + rx * cosf(angle) - ry * sinf(angle);
            float y = center_y + rx * sinf(angle) + ry * cosf(angle);
            if (!path_plan_arc_point_clear(s_plan.occupied_grid_mask, x, y)) break;
        }
        if (sample > PATH_ARC_SAMPLES) break;
    }
    if (choice == sizeof(radii) / sizeof(radii[0])) return false;

    move.entry_mm = entry - trim;
    move.entry_x_mm = bx - ix * trim;
    move.entry_y_mm = by - iy * trim;
    move.entry_yaw_deg = remainderf(atan2f(-ix, iy) * (180.0f / (float)M_PI) + yaw_offset, 360.0f);
    move.exit_x_mm = bx + ox * trim;
    move.exit_y_mm = by + oy * trim;
    move.sweep_rad = sweep;
    move.end_yaw_deg = remainderf(atan2f(-ox, oy) * (180.0f / (float)M_PI) + yaw_offset, 360.0f);
    move.reverse = yaw_offset != 0.0f;
    move.transit = !(stage == PP_MAX_STAGES - 1U &&
                     next + 1U >= (uint8_t)s_plan.length[stage]);
    /* 扫码点必须让车身右侧对码。若圆弧会把车头带到反向，
     * 由下一条直路选择倒行进入，以免在扫码点原地掉头。 */
    if (stage == 0U && next + 1U == (uint8_t)s_plan.length[stage] &&
        fabsf(remainderf(move.end_yaw_deg - PP_SCAN_RIGHT_YAW_DEG, 360.0f)) > 100.0f)
        return false;
    if (s_plan.orthogonal) {
        /* 先走到出弯切点，下次仍处理出弯直线，可继续圆顺相邻拐角。 */
        move.end_x_mm = move.exit_x_mm;
        move.end_y_mm = move.exit_y_mm;
        move.transit = true;
    }
    if (!s_execute_arc(&move, sequence)) return false;
    g_path_follower.target_x_mm = move.end_x_mm;
    g_path_follower.target_y_mm = move.end_y_mm;
    g_path_follower.target_yaw_deg = move.end_yaw_deg;
    if (s_plan.orthogonal) {
        s_use_actual_edge_start = 1U;
    } else {
        ++s_move_edge_count;
        if (next + 1U < (uint8_t)s_plan.length[stage]) s_use_actual_edge_start = 1U;
    }
    return true;
}

static void PathFollower_StartForward(void)
{
    bool accepted;
    uint32_t sequence = 0U;
    bool strict = g_path_follower.stage_index == PP_MAX_STAGES - 1U &&
                  g_path_follower.edge_index + s_move_edge_count >=
                  (uint8_t)s_plan.length[g_path_follower.stage_index];
    /* 最后停车仍严格；普通路径残差在运动中继续校正。 */
    if (PathFollower_TryArc(&sequence)) {
        accepted = true;
    } else if (strict && s_move_reversed) {
        accepted = ChassisRuntime_GotoXYLimited(g_path_follower.target_x_mm,
                                                g_path_follower.target_y_mm,
                                                g_path_follower.target_yaw_deg,
                                                PATH_REVERSE_MAX_RPM, &sequence);
    } else if (strict) {
        accepted = ChassisRuntime_GotoXY(g_path_follower.target_x_mm,
                                        g_path_follower.target_y_mm,
                                        g_path_follower.target_yaw_deg, &sequence);
    } else if (s_move_reversed) {
        accepted = ChassisRuntime_GotoXYLimitedTransit(g_path_follower.target_x_mm,
                                                       g_path_follower.target_y_mm,
                                                       g_path_follower.target_yaw_deg,
                                                       PATH_REVERSE_MAX_RPM, &sequence);
    } else if (s_direct_scan_clearance_pending != 0U &&
               g_path_follower.stage_index == 1U && g_path_follower.edge_index == 0U &&
               g_path_follower.signed_edge == -1) {
        /* 扫码后按此段限速沿底边直行，保持目标点与车头朝向。 */
        accepted = ChassisRuntime_GotoXYLimitedTransit(g_path_follower.target_x_mm,
                                                       g_path_follower.target_y_mm,
                                                       g_path_follower.target_yaw_deg,
                                                       PATH_SCAN_EXIT_MAX_RPM, &sequence);
    } else {
        accepted = ChassisRuntime_GotoXYTransit(g_path_follower.target_x_mm,
                                               g_path_follower.target_y_mm,
                                               g_path_follower.target_yaw_deg, &sequence);
    }
    if (!accepted) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
        return;
    }
    g_path_follower.active_sequence = sequence;
    g_path_follower.status = PATH_FOLLOWER_MOVING_FORWARD;
}

static void PathFollower_ExtendStraightMove(float start_x, float start_y,
                                            float *target_x, float *target_y)
{
    uint8_t stage = g_path_follower.stage_index;
    uint8_t first = g_path_follower.edge_index;
    uint8_t next;

    /* 扫码后的底边直行保留独立边，走完后才能横移到安全线。
     * 合并范围只到当前任务段终点，扫码、对接和停车仍在原点位触发。 */
    s_move_edge_count = 1U;
    if (stage == 1U && s_direct_scan_clearance_pending != 0U) return;
    for (next = first + 1U; next < (uint8_t)s_plan.length[stage]; ++next) {
        float sx, sy, tx, ty, dx, dy, distance;
        float previous_projection = 0.0f;
        uint8_t edge;
        if (!path_plan_route_edge_points(&s_plan, stage, s_plan.edge_path[stage][next],
                                         &sx, &sy, &tx, &ty) ||
            hypotf(sx - *target_x, sy - *target_y) > 0.1f) break;
        dx = tx - start_x;
        dy = ty - start_y;
        distance = hypotf(dx, dy);
        if (distance < 0.1f) break;
        dx /= distance;
        dy /= distance;

        /* 把原路线的每个中间点投影到合并后的直线。只有同向、距离线
         * 不超过原有到位容差的边才可合并，避免抄近路切过弯角。 */
        for (edge = first; edge < next; ++edge) {
            float x, y, projection;
            if (!path_plan_route_edge_points(&s_plan, stage, s_plan.edge_path[stage][edge],
                                             &sx, &sy, &x, &y)) break;
            x -= start_x;
            y -= start_y;
            projection = x * dx + y * dy;
            if (projection <= previous_projection || projection >= distance ||
                fabsf(x * dy - y * dx) > CHASSIS_NAV_TRANSIT_POSITION_MM) break;
            previous_projection = projection;
        }
        if (edge != next) break;
        *target_x = tx;
        *target_y = ty;
        ++s_move_edge_count;
    }
}

void PathFollower_Process(void)
{
    uint32_t sequence;
    float start_x;
    float start_y;
    float target_x;
    float target_y;
    float delta_x;
    float delta_y;
    float target_yaw;
    int signed_edge;
    const float exit_rpm = s_plan.orthogonal ? PATH_DOCK_MAX_RPM : PATH_EXIT_MAX_RPM;
    const bool grid1_exit = s_start_profile.zone == PP_START_ZONE_2 &&
                            s_start_profile.exit_x_mm == PP_ZONE2_GRID1_EXIT_X_MM;
    const float start_rpm = s_plan.orthogonal && s_drive_only && grid1_exit ? PATH_MAP_TEST_GRID1_START_RPM :
                             (s_plan.orthogonal ? PATH_DOCK_MAX_RPM : PATH_START_EXIT_MAX_RPM);
    const float park_rpm = s_plan.orthogonal && s_drive_only ? PATH_MAP_TEST_PARK_MAX_RPM :
                           (s_plan.orthogonal ? PATH_AXIS_PARK_MAX_RPM : PATH_PARK_MAX_RPM);

    if (g_path_follower.status == PATH_FOLLOWER_IDLE ||                        //判断这些状态不推进路线
        g_path_follower.status == PATH_FOLLOWER_DONE ||
        g_path_follower.status == PATH_FOLLOWER_FAULT ||
        g_path_follower.status == PATH_FOLLOWER_WAIT_ACTION) {           
        return;
    }

    if (g_chassis_runtime.status == CHASSIS_RUNTIME_FAULT) {                //检查底盘有没有故障
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
        return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_START_EXIT_MOVING) {              //起步离站过程中：确认已经进入安全位置
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        if (chassis.completed_sequence == g_path_follower.active_sequence &&
            g_path_follower.active_sequence != 0U &&
            chassis.status == CHASSIS_RUNTIME_DONE &&
            chassis.encoder_valid_mask == CHASSIS_NAV_ENCODER_ALL_VALID) {
            if (PathFollower_ContinueAxis(start_rpm, true, false)) return;
            /* 不能仅靠序号放行；位置必须进入安全点容差圈，才允许转向。
             * 离站点到两侧边界的距离需覆盖约201.8mm的车身自旋半径和位置容差。
             */
            if (!isfinite(chassis.nav.pose.x_mm) || !isfinite(chassis.nav.pose.y_mm) ||
                hypotf(chassis.nav.pose.x_mm - s_start_profile.exit_x_mm,
                       chassis.nav.pose.y_mm - s_start_profile.exit_y_mm) >
                    CHASSIS_NAV_TRANSIT_POSITION_MM) {
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
                return;
            }
            g_path_follower.startup_exit_done = 1U;
            g_path_follower.active_sequence = 0U;
            g_path_follower.status = PATH_FOLLOWER_WAIT_CHASSIS;
            /* 同次调用继续第一条边，不加固定延时，也不增加已完成路径点数。 */
        } else {
            uint32_t timeout_cycles = grid1_exit ? PATH_GRID1_EXIT_TIMEOUT_CYCLES : PATH_START_EXIT_TIMEOUT_CYCLES;
            if (chassis.cycle_count - s_start_exit_cycle >= timeout_cycles)
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
            return;
        }
    }

    if (g_path_follower.status == PATH_FOLLOWER_PARKING_TURN ||        //回库：先转回出发航向，再移入停车中心
        g_path_follower.status == PATH_FOLLOWER_PARKING_MOVING) {
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        if (g_path_follower.active_sequence == 0U ||
            chassis.completed_sequence != g_path_follower.active_sequence ||
            chassis.status != CHASSIS_RUNTIME_DONE ||
            chassis.nav_initialized == 0U || chassis.encoder_query_enabled == 0U ||
            chassis.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID) return;
        if (g_path_follower.status == PATH_FOLLOWER_PARKING_TURN) {
            /* 严格转正完成后才入库，当前航向在GotoXY中持续闭环保持。 */
            PathFollower_MoveIntoParking(s_start_profile.park_yaw_deg, park_rpm);
        } else {
            if (PathFollower_ContinueAxis(park_rpm, false, true)) return;
            g_path_follower.status = PATH_FOLLOWER_WAIT_ACTION;
        }
        return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_EXIT_WAIT_FEEDBACK) {                   //工位动作结束：先等新编码器反馈
        uint32_t cycles = g_chassis_runtime.cycle_count - s_exit_resume_cycle;
        /* 开关关闭期间视觉移动不会实时更新里程计，必须先取得新回读。 */
        if (cycles >= PATH_EXIT_FEEDBACK_CYCLES &&
            g_chassis_runtime.encoder_valid_mask == CHASSIS_NAV_ENCODER_ALL_VALID &&
            g_chassis_runtime.nav_initialized != 0U) {
            sequence = 0U;
            if (!PathFollower_MovePosition(g_path_follower.target_x_mm, g_path_follower.target_y_mm,
                                           g_path_follower.target_yaw_deg,
                                           exit_rpm, false, false, &sequence)) {
                PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
                return;
            }
            g_path_follower.active_sequence = sequence;
            g_path_follower.status = PATH_FOLLOWER_EXIT_MOVING;
        } else if (cycles >= PATH_EXIT_FEEDBACK_TIMEOUT) {
            PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
        }
        return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_EXIT_MOVING) {                     //几个“正在运动”的状态：等对应命令完成
        if (g_chassis_runtime.completed_sequence ==
                g_path_follower.active_sequence &&
            g_path_follower.active_sequence != 0U) {
            if (PathFollower_ContinueAxis(exit_rpm, false, false)) return;
            /* 同次调用准备下一条边，不再额外等一个主任务周期。 */
            if (g_path_follower.completed_stage == 1U ||
                g_path_follower.completed_stage == 4U) {
                s_use_actual_edge_start = 1U;
            }
            PathFollower_AdvanceStage();
        } else return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_SCAN_CLEARANCE_MOVING) {
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        if (chassis.completed_sequence != g_path_follower.active_sequence ||
            chassis.status != CHASSIS_RUNTIME_DONE) return;
        /* 横移没有消耗计划边。到达通道中心后，再从当前位置执行同一条边。 */
        if (chassis.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID ||
            !isfinite(chassis.nav.pose.x_mm) || !isfinite(chassis.nav.pose.y_mm) ||
            hypotf(chassis.nav.pose.x_mm - g_path_follower.target_x_mm,
                   chassis.nav.pose.y_mm - g_path_follower.target_y_mm) >
                CHASSIS_NAV_TRANSIT_POSITION_MM) {
            PathFollower_SetFault(PATH_FOLLOWER_FAULT_CHASSIS);
            return;
        }
        s_use_actual_edge_start = 1U;
        g_path_follower.active_sequence = 0U;
        g_path_follower.status = PATH_FOLLOWER_WAIT_CHASSIS;
    }

    if (g_path_follower.status == PATH_FOLLOWER_TURNING) {                         
        if (g_chassis_runtime.completed_sequence ==
                g_path_follower.active_sequence &&
            g_path_follower.active_sequence != 0U) {
            g_path_follower.status = PATH_FOLLOWER_WAIT_FORWARD;
        } else return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_MOVING_FORWARD) {                    
        if (g_chassis_runtime.completed_sequence ==
                g_path_follower.active_sequence &&
            g_path_follower.active_sequence != 0U) {
            PathFollower_FinishWaypoint();
            /* 工位对接已经下发命令；只在普通中间点继续准备下一条边。 */
            if (g_path_follower.status != PATH_FOLLOWER_WAIT_CHASSIS) return;
        } else return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_DOCKING_TURN) {                  
        if (g_chassis_runtime.completed_sequence ==
                g_path_follower.active_sequence &&
            g_path_follower.active_sequence != 0U) {
            if (PathFollower_UsesShortApproach(g_path_follower.completed_stage)) {
                PathFollower_ApproachStation(g_path_follower.completed_stage,
                                            g_path_follower.target_yaw_deg);
                return;
            }
            if (s_plan.orthogonal && !s_drive_only &&
                path_plan_work_point(g_path_follower.completed_stage, 0U,
                                     &g_path_follower.target_x_mm, &g_path_follower.target_y_mm)) {
                if (!PathFollower_MovePosition(g_path_follower.target_x_mm, g_path_follower.target_y_mm,
                                               g_path_follower.target_yaw_deg, PATH_DOCK_MAX_RPM,
                                               false, false, &g_path_follower.active_sequence)) {
                    PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
                    return;
                }
                g_path_follower.status = PATH_FOLLOWER_DOCKING_MOVING;
                return;
            }
            g_path_follower.status = PATH_FOLLOWER_WAIT_ACTION;
        }
        return;
    }
    if (g_path_follower.status == PATH_FOLLOWER_DOCKING_MOVING) {
        if (g_path_follower.active_sequence != 0U &&
            g_chassis_runtime.completed_sequence == g_path_follower.active_sequence &&
            !PathFollower_ContinueAxis(PATH_DOCK_MAX_RPM, false, false)) {
            g_path_follower.status = PATH_FOLLOWER_WAIT_ACTION;
        }
        return;
    }

    if (g_chassis_runtime.status != CHASSIS_RUNTIME_IDLE &&                       //底盘忙着时，不提交下一条运动   
        g_chassis_runtime.status != CHASSIS_RUNTIME_DONE) {
        return;
    }

    if (g_path_follower.status == PATH_FOLLOWER_WAIT_FORWARD) {                   //转向完成了，就提交前进     
        PathFollower_StartForward();
        return;
    }

    if (g_path_follower.stage_index == 0U && g_path_follower.edge_index == 0U &&   //第一次起步：先离开启停区，不允许直接旋转
        g_path_follower.startup_exit_done == 0U) {
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        if (chassis.nav_initialized == 0U || chassis.encoder_query_enabled == 0U ||
            chassis.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID) return;
        sequence = 0U;
        if (!PathFollower_MovePosition(s_start_profile.exit_x_mm, s_start_profile.exit_y_mm,
                                        s_start_profile.exit_yaw_deg,
                                        start_rpm, true, false, &sequence)) {
            PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
            return;
        }
        s_start_exit_cycle = chassis.cycle_count;
        g_path_follower.target_x_mm = s_start_profile.exit_x_mm;
        g_path_follower.target_y_mm = s_start_profile.exit_y_mm;
        g_path_follower.target_yaw_deg = s_start_profile.exit_yaw_deg;
        g_path_follower.active_sequence = sequence;
        g_path_follower.signed_edge = 0;
        g_path_follower.status = PATH_FOLLOWER_START_EXIT_MOVING;
        return;
    }

    signed_edge = s_plan.edge_path[g_path_follower.stage_index]                //解析道路并检查是否有效
                                    [g_path_follower.edge_index];
    /* 读取按阶段换算的坐标，回库段以本区安全点为终点。 */
    if (path_plan_route_edge_points(&s_plan, g_path_follower.stage_index,
                              signed_edge, &start_x, &start_y,
                              &target_x, &target_y) == 0) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_EDGE);
        return;
    }

    if (g_path_follower.stage_index == 1U && s_direct_scan_clearance_pending != 0U) {
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        if (g_path_follower.edge_index == 0U && signed_edge == -1) {
            /* 底部直路畅通时先沿扫码线进入 4 号格，保留放行后直行。 */
            target_x = chassis.nav.pose.x_mm;
        } else {
            /* 直行扫码时车中心离底边约150 mm，小于约202 mm的自旋半径。
             * 道路1畅通时在4号格横移，必须从扫码点绕路时在2号格横移。
             * 取当前计划边的起点X（通道中心），保持实测Y和车头朝向，
             * 低速横移到位后才允许执行下一条计划边上的转向。
             */
            s_direct_scan_clearance_pending = 0U;
            if (fabsf(chassis.nav.pose.x_mm - start_x) > CHASSIS_NAV_TRANSIT_POSITION_MM) {
                float clearance_rpm = s_drive_only ? PATH_MAP_TEST_CLEARANCE_MAX_RPM : PATH_EXIT_MAX_RPM;
                sequence = 0U;
                if (!ChassisRuntime_GotoXYLimitedTransit(start_x, chassis.nav.pose.y_mm,
                                                          chassis.nav.pose.yaw_deg,
                                                          clearance_rpm, &sequence)) {
                    PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
                    return;
                }
                g_path_follower.active_sequence = sequence;
                g_path_follower.target_x_mm = start_x;
                g_path_follower.target_y_mm = chassis.nav.pose.y_mm;
                g_path_follower.target_yaw_deg = chassis.nav.pose.yaw_deg;
                g_path_follower.signed_edge = (int16_t)signed_edge;
                g_path_follower.status = PATH_FOLLOWER_SCAN_CLEARANCE_MOVING;
                return;
            }
            s_use_actual_edge_start = 1U;
        }
    }

    if ((g_path_follower.edge_index == 0U && g_path_follower.stage_index == 0U &&
         g_path_follower.startup_exit_done != 0U) || s_use_actual_edge_start != 0U) {
        /* 从起步、离站或直行变更后的实际车辆中心继续走。 */
        ChassisRuntime_State_t chassis;
        ChassisRuntime_GetState(&chassis);
        start_x = chassis.nav.pose.x_mm;
        start_y = chassis.nav.pose.y_mm;
        s_use_actual_edge_start = 0U;
    }

    PathFollower_ExtendStraightMove(start_x, start_y, &target_x, &target_y);
    delta_x = target_x - start_x;
    delta_y = target_y - start_y;
    if (fabsf(delta_x) < 0.1f && fabsf(delta_y) < 0.1f) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_BAD_EDGE);
        return;
    }

    /*
     * 地图X+向左、Y+向下，车辆yaw=0朝Y+。
     * yaw = atan2(-dx, dy)：下0度、左-90度、上180度、右+90度。
     */
    target_yaw = atan2f(-delta_x, delta_y) * (180.0f / (float)M_PI);
    s_move_reversed = false;
    if (s_scan_reverse_route && g_path_follower.stage_index == 0U) {
        target_yaw = remainderf(target_yaw + 180.0f, 360.0f);
        s_move_reversed = true;
    } else if (s_execute_arc != NULL && s_direct_scan_clearance_pending == 0U &&
        (g_path_follower.stage_index > 0U ||
         g_path_follower.edge_index + s_move_edge_count >= (uint8_t)s_plan.length[0])) {
        ChassisRuntime_State_t chassis;
        float docking_yaw;
        float reverse_yaw = remainderf(target_yaw + 180.0f, 360.0f);
        float forward_cost, reverse_cost;
        ChassisRuntime_GetState(&chassis);
        forward_cost = fabsf(remainderf(target_yaw - chassis.nav.pose.yaw_deg, 360.0f));
        reverse_cost = fabsf(remainderf(reverse_yaw - chassis.nav.pose.yaw_deg, 360.0f));
        /* 路段末端的工位和停车朝向也计入，以免倒行省下的掉头在工位重新做一次。 */
        if (g_path_follower.edge_index + s_move_edge_count >=
                (uint8_t)s_plan.length[g_path_follower.stage_index] &&
            (!s_drive_only || !s_plan.orthogonal || g_path_follower.stage_index < PP_MAX_STAGES - 1U) &&
            path_plan_stage_docking_yaw(g_path_follower.stage_index, &docking_yaw)) {
            forward_cost += fabsf(remainderf(docking_yaw - target_yaw, 360.0f));
            reverse_cost += fabsf(remainderf(docking_yaw - reverse_yaw, 360.0f));
        }
        if (reverse_cost + 100.0f < forward_cost) {
            target_yaw = reverse_yaw;
            s_move_reversed = true;
        }
    }

    g_path_follower.signed_edge = (int16_t)signed_edge;
    g_path_follower.target_x_mm = target_x;
    g_path_follower.target_y_mm = target_y;
    g_path_follower.target_yaw_deg = target_yaw;

    g_path_follower.turn_skipped = 0U;
    if (PathFollower_HeadingReady(target_yaw) != 0U) {
        PathFollower_StartForward();
        if (g_path_follower.status == PATH_FOLLOWER_MOVING_FORWARD) {
            g_path_follower.turn_skipped = 1U;
            g_path_follower.skipped_turns++;
        }
        return;
    }

    /* 大角度换向仍先原地转向，避免横向跑向下一条路。 */
    sequence = 0U;
    if (!ChassisRuntime_TurnToTransit(target_yaw, &sequence)) {
        PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
        return;
    }
    g_path_follower.active_sequence = sequence;
    g_path_follower.status = PATH_FOLLOWER_TURNING;
}

bool PathFollower_Continue(void)
{
    if (g_path_follower.status != PATH_FOLLOWER_WAIT_ACTION) return false;

    if (g_path_follower.completed_stage >= (PP_MAX_STAGES - 1U)) {
        g_path_follower.status = PATH_FOLLOWER_DONE;
        return true;
    }

    if (s_station_approached) {
        /* 原轴退回已验证的通道点，后续道路仍从规划路点出发。 */
        s_station_approached = false;
        g_path_follower.target_x_mm = s_station_arrival_x_mm;
        g_path_follower.target_y_mm = s_station_arrival_y_mm;
        if (!PathFollower_MovePosition(g_path_follower.target_x_mm, g_path_follower.target_y_mm,
                                       g_path_follower.target_yaw_deg, PATH_DOCK_MAX_RPM,
                                       false, false, &g_path_follower.active_sequence)) {
            PathFollower_SetFault(PATH_FOLLOWER_FAULT_QUEUE);
            return false;
        }
        g_path_follower.status = PATH_FOLLOWER_EXIT_MOVING;
        return true;
    }

    if (!s_drive_only &&
        PathFollower_GetExitTarget(g_path_follower.completed_stage,
                                    &g_path_follower.target_x_mm,
                                    &g_path_follower.target_y_mm,
                                    &g_path_follower.target_yaw_deg) != 0U) {
        if (s_plan.orthogonal)
            (void)path_plan_work_point(g_path_follower.completed_stage, 1U,
                                       &g_path_follower.target_x_mm, &g_path_follower.target_y_mm);
        /* 工位动作完成并收臂后，等底盘反馈更新，再执行原离站路径。 */
        s_exit_resume_cycle = g_chassis_runtime.cycle_count;
        ChassisRuntime_SetEncoderQueryEnabled(true);
        g_path_follower.active_sequence = 0U;
        g_path_follower.status = PATH_FOLLOWER_EXIT_WAIT_FEEDBACK;
        return true;
    }

    PathFollower_AdvanceStage();
    return true;
}

void PathFollower_Stop(void)
{
    (void)ChassisRuntime_Stop();
    memset(&g_path_follower, 0, sizeof(g_path_follower));
}
