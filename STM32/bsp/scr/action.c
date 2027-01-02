#include "DFCom.h"
#include "tim.h"
#include "arm_motion.h"
#include "tuner.h"
#include <math.h>
#include "action.h"
#include "main.h"
#include "maixcam.h"
#include "actionInit.h"
#include "path_plan.h"
#include "cmsis_os.h"
#include "QR_code.h"
#include <string.h>


volatile uint8_t mat_1=0,mat_2=0,mat_3=0;
uint8_t yanse1=0,yanse2=0;

/* number决定工位圆环位置，slot决定车上的存料槽；机械动作参数保持原值。 */
void PutMaterialFromSlot(int number, uint8_t slot);
void PutStorageMaterialFromSlot(int number, uint8_t slot);
void GrabMaterialToSlot(int number, uint8_t slot);
void PutMaterial2FromSlot(int number, uint8_t slot);

uint8_t ColorToCameraMode(uint8_t color)
{
    switch (color)
    {
        case 1: return 3; // 红色：颜色1 → 模式3
        case 4: return 4; // 绿色：颜色4 → 模式4
        case 3: return 5; // 蓝色：颜色3 → 模式5
        case 5: return 6; // 黑色：颜色5 → 模式6
        case 2: return 7; // 黄色：颜色2 → 模式7
        case 6: return 8; // 浅蓝：颜色6 → 模式8
        default: return 0; // 无效颜色，不发送模式
    }
}

StorageStack_State_t g_storage_stack;

static uint8_t StorageStack_OrderValid(const uint8_t order[3], uint8_t max_id)
{
    uint8_t i;
    if (order == NULL) return 0U;
    for (i = 0U; i < 3U; ++i) {
        if (order[i] < 1U || order[i] > max_id) return 0U;
    }
    return (order[0] != order[1] && order[0] != order[2] &&
            order[1] != order[2]) ? 1U : 0U;
}

bool StorageStack_Configure(const uint8_t first_colors[3],
                            const uint8_t first_rings[3],
                            const uint8_t second_colors[3])
{
    uint8_t i, j;
    memset(&g_storage_stack, 0, sizeof(g_storage_stack));
    g_storage_stack.position_result = VISUAL_POSITION_TIMEOUT; /* 尚未定位。 */
    if (!StorageStack_OrderValid(first_colors, 6U) ||
        !StorageStack_OrderValid(first_rings, 3U) ||
        !StorageStack_OrderValid(second_colors, 6U)) {
        g_storage_stack.fault = STORAGE_STACK_FAULT_BAD_SCAN;
        return false;
    }

    for (i = 0U; i < 3U; ++i) {
        g_storage_stack.first_colors[i] = first_colors[i];
        g_storage_stack.first_rings[i] = first_rings[i];
        g_storage_stack.second_colors[i] = second_colors[i];
        /* 直接根据第1/2组扫码：ring_color[A2]=A1，B/C同理。
         * 不依赖会被第二圈抓取覆盖的mat_1/2/3。
         */
        g_storage_stack.ring_color[first_rings[i]] = first_colors[i];
    }
    for (i = 0U; i < 3U; ++i) {
        for (j = 0U; j < 3U; ++j) {
            if (second_colors[i] == first_colors[j]) {
                g_storage_stack.target_ring[i] = first_rings[j];
                break;
            }
        }
        if (j == 3U) {
            g_storage_stack.fault = STORAGE_STACK_FAULT_BAD_SCAN;
            return false; /* 两圈颜色集合不同，不能盲目码垛。 */
        }
    }
    g_storage_stack.camera_mode =
        ColorToCameraMode(g_storage_stack.ring_color[2]);
    g_storage_stack.configured = 1U;
    return true;
}

/* 由主任务调用，等待外设时让出 CPU 供串口中断及其他任务运行。
 * 保留原坐标、航向、机构参数和收臂等待；定位成功后才允许抓放。
 */
static bool StorageStack_RunLayer(uint8_t second_layer)
{
    uint8_t modeX;
    if (g_storage_stack.fault != STORAGE_STACK_FAULT_NONE) return false;
    if (g_storage_stack.configured == 0U) {
        g_storage_stack.fault = STORAGE_STACK_FAULT_BAD_SCAN;
        return false;
    }
    if (second_layer != 0U && g_storage_stack.first_layer_done == 0U) {
        g_storage_stack.fault = STORAGE_STACK_FAULT_NO_FIRST_LAYER;
        return false;
    }
    /* 主流程重入不能把已完成的同一层再次放一遍。 */
    if ((second_layer == 0U && g_storage_stack.first_layer_done != 0U) ||
        (second_layer != 0U && g_storage_stack.second_layer_done != 0U)) return true;

    modeX = second_layer != 0U ? g_storage_stack.camera_mode : 2U;
    Maixcam_setmode(modeX);
    ser_set(-69, 1000);
    osDelay(700U);
    g_storage_stack.position_attempted = 1U;
    if (second_layer != 0U) {
        /* 模式只识别圆环2已有物料的颜色；定位参数沿用用户验证值。 */
        g_storage_stack.position_result =
            VisualPosition_Run(76U, 65U, 0.0f, 1U, 8000U);  //码垛定位点
    } else {
        g_storage_stack.position_result =
            VisualPosition_Run(149U, 96U, 0.0f, 1U, 8000U);  //加工区定位点。
    }
    if (g_storage_stack.position_result != VISUAL_POSITION_OK) {
        /* VisualPosition_Run退出已停车；失败只收臂，不执行物料抓放。 */
        g_storage_stack.fault = second_layer != 0U ?
            STORAGE_STACK_FAULT_SECOND_POSITION : STORAGE_STACK_FAULT_FIRST_POSITION;
        ser_set(-145, 1000);
        osDelay(700U);
        return false;
    }

    if (second_layer != 0U) {
        /* 动作仍按槽1/2/3执行，目标圆环已按各槽颜色匹配第一层。 */
        Storage_Second(g_storage_stack.target_ring[0],
                       g_storage_stack.target_ring[1],
                       g_storage_stack.target_ring[2]);
    } else {
        Storage_First(g_storage_stack.first_rings[0],
                      g_storage_stack.first_rings[1],
                      g_storage_stack.first_rings[2]);
    }
    ser_set(-145, 1000);
    osDelay(700U);
    /* 完成标志表示机构动作函数已返回，不代表有传感器确认抓放成功。 */
    if (second_layer != 0U) g_storage_stack.second_layer_done = 1U;
    else g_storage_stack.first_layer_done = 1U;
    return true;
}

bool StorageStack_RunFirst(void)
{
    return StorageStack_RunLayer(0U);
}

bool StorageStack_RunSecond(void)
{
    return StorageStack_RunLayer(1U);
}

/* 物料对准的视觉外环，示教任务每次下探前重新获取目标。唯一的 DCar 发送者是当前 FreeRTOS 主任务。 */
volatile VisualDebug g_visual;

#if ARM_USE_DCAR_VISION
#define VISION_MAT_W 160U
#define VISION_MAT_H 160U
#define VISION_ODOM_START_MS 1200U
#define VISION_STOP_MPS 0.006f
#define VISION_STOP_RPS 0.05f
#define VISION_HEADING_LIMIT_RAD 0.08727f
#define VISION_KF_R 2.25f       /* 质心测量方差，px² */
#define VISION_KF_Q 40000.0f    /* 白噪声加速度方差，(px/s²)² */

typedef struct {
    float p, v, pp, pv, vv;  /* 位置、速度、对称协方差的三个元素 */
} VisionAxis;

typedef struct {
    VisionAxis x, y;
    float vx, vy, x0, y0, yaw0, commanded_m, start_error;
    uint32_t last_good, last_count, breaks, odom, last_still_ms, last_odom_ms;
    uint8_t acquired, color, consecutive, still;
} VisionLoop;

static void AxisInit(VisionAxis *k, float p)
{
    k->p = p;
    k->v = k->pv = 0.0f;
    k->pp = VISION_KF_R;
    k->vv = 400.0f;
}

/* 恒速模型。每个新画面恰好更新一次，dt 取 STM32 的收帧时间差。 */
static void AxisUpdate(VisionAxis *k, float measurement, float dt)
{
    float dt2 = dt * dt, q = VISION_KF_Q * dt2;
    float pp = k->pp + 2.0f * dt * k->pv + dt2 * (k->vv + q * 0.25f);
    float pv = k->pv + dt * (k->vv + q * 0.5f);
    float den = pp + VISION_KF_R;
    float innovation = measurement - (k->p + dt * k->v);
    k->p += dt * k->v + pp / den * innovation;
    k->v += pv / den * innovation;
    k->pp = pp * VISION_KF_R / den;
    k->pv = pv * VISION_KF_R / den;
    k->vv += q - pv * pv / den;
}

/* 物块分别向车右、车前移动时得到两个二维向量。逆矩阵同时处理旋转、镜像和比例。 */
static bool CalibrationOK(void)
{
    const ArmVisionSetup *c = &g_arm_vision;
    float a = hypotf(c->right_dx, c->right_dy);
    float b = hypotf(c->front_dx, c->front_dy);
    float det = c->right_dx * c->front_dy - c->right_dy * c->front_dx;
    return (c->mode == 1U || c->mode == 2U) &&
           c->distance_mm >= 5.0f && c->distance_mm <= 100.0f &&
           a >= 5.0f && b >= 5.0f && a <= 200.0f && b <= 200.0f &&
           fabsf(det) > 0.35f * a * b && c->target_x < VISION_MAT_W &&
           c->target_y < VISION_MAT_H;
}

static void LimitVector(float *x, float *y, float limit)
{
    float length = hypotf(*x, *y);
    if (length > limit && length > 0.0f) {
        *x *= limit / length;
        *y *= limit / length;
    }
}

/* 像素距离与上位机准星半径一致。对角线不能用方形窗口放行。 */
static bool InCircle(float dx, float dy, uint8_t radius)
{
    return dx * dx + dy * dy <= (float)radius * radius;
}

static void VisualPD(VisionLoop *s, uint16_t tx, uint16_t ty, uint8_t tol,
                     uint32_t age, float dt)
{
    const ArmVisionSetup *c = &g_arm_vision;
    float factor = 0.001f * c->distance_mm /
                   (c->right_dx * c->front_dy - c->right_dy * c->front_dx);
    float predict = (float)(age < ARM_CAMERA_PREDICT_MS ? age : ARM_CAMERA_PREDICT_MS) * 0.001f;
    float dx = s->x.p + predict * s->x.v - tx;
    float dy = s->y.p + predict * s->y.v - ty;
    float vx = 0.0f, vy = 0.0f, ax, ay;
    float alpha = dt / (dt + tune_v.smooth);
    if (age < ARM_CAMERA_PREDICT_MS && !InCircle(dx, dy, tol)) {
        float ux = tune_v.kp * dx + tune_v.kd * s->x.v;
        float uy = tune_v.kp * dy + tune_v.kd * s->y.v;
        /* 车体系 vx 向前，vy 向左。像素正方向由实测矩阵决定。 */
        vx = factor * (c->right_dx * uy - c->right_dy * ux);
        vy = factor * (c->front_dx * uy - c->front_dy * ux);
        LimitVector(&vx, &vy, tune_v.speed);
        if (age > ARM_CAMERA_SLOW_MS) {
            float scale = (float)(ARM_CAMERA_PREDICT_MS - age) /
                          (ARM_CAMERA_PREDICT_MS - ARM_CAMERA_SLOW_MS);
            vx *= scale;
            vy *= scale;
        }
    }
    ax = alpha * (vx - s->vx);
    ay = alpha * (vy - s->vy);
    LimitVector(&ax, &ay, tune_v.accel * dt);
    s->vx += ax;
    s->vy += ay;
    /* 丢帧、目标丢失和紧急停车优先于平滑。 */
    /* 进入圆内或预测时限已到，按设定加速度停车。超时/故障由上层强制停车。 */
    if (age >= ARM_CAMERA_PREDICT_MS || (vx == 0.0f && vy == 0.0f)) {
        float brake = hypotf(s->vx - ax, s->vy - ay) - tune_v.accel * dt;
        LimitVector(&s->vx, &s->vy, brake > 0.0f ? brake : 0.0f);
    }
    if (fabsf(s->vx) < 0.0002f && fabsf(s->vy) < 0.0002f)
        s->vx = s->vy = 0.0f;
}

static void ObserveFrame(const MaixFrame *f, uint16_t tx, uint16_t ty)
{
    g_visual.frame = f->count;
    g_visual.breaks = f->breaks;
    g_visual.seq = f->seq;
    g_visual.checked = f->checked;
    g_visual.detected = f->detected;
    g_visual.x = f->x;
    g_visual.y = f->y;
    g_visual.color = f->color;
    g_visual.error_x = f->detected ? (int32_t)f->x - tx : 0;
    g_visual.error_y = f->detected ? (int32_t)f->y - ty : 0;
    g_visual.missed = g_maix_rx.missing;
    g_arm_boot_test.camera_frame_count = f->count;
    g_arm_boot_test.camera_x_px = f->x;
    g_arm_boot_test.camera_y_px = f->y;
    g_arm_boot_test.camera_color = f->color;
    g_arm_boot_test.camera_error_x_px = g_visual.error_x;
    g_arm_boot_test.camera_error_y_px = g_visual.error_y;
}

/* 不混用厘米和米。发送失败也要尽力发送零速，禁止继续抓取。 */
static bool VisualVelocity(float vx, float vy)
{
    uint8_t original = g_dfcom_unit_mode;
    bool sent;
    g_dfcom_unit_mode = DFCOM_UNIT_M;
    sent = Cmd_Move_Vel(vx, vy, 0.0f);
    g_dfcom_unit_mode = original;
    g_visual.vx_mps = vx;
    g_visual.vy_mps = vy;
    return sent;
}

static bool VisualStop(void)
{
    bool first = VisualVelocity(0.0f, 0.0f);
    bool second = VisualVelocity(0.0f, 0.0f);
    return first && second;
}

static bool OdomFinite(void)
{
    return isfinite(g_odom.n_pos_x_m) && isfinite(g_odom.n_pos_y_m) &&
           isfinite(g_odom.yaw_rad) && isfinite(g_odom.b_vel_x_mps) &&
           isfinite(g_odom.b_vel_y_mps) && isfinite(g_odom.gyro_z_rps);
}

static bool ChassisStopped(void)
{
    return OdomFinite() && hypotf(g_odom.b_vel_x_mps, g_odom.b_vel_y_mps) <= VISION_STOP_MPS &&
           fabsf(g_odom.gyro_z_rps) <= VISION_STOP_RPS;
}

static bool AwaitStandstill(VisionLoop *s, uint32_t started, uint32_t timeout)
{
    uint32_t since, last_request;
    uint8_t count = 0U;
    DFCom_Poll(); /* 丢弃伸臂期间积压的反馈，不作为停稳证据。 */
    s->odom = g_odom.frame_count;
    since = HAL_GetTick();
    last_request = since - 300U;
    while (HAL_GetTick() - started < timeout && HAL_GetTick() - since < VISION_ODOM_START_MS) {
        if (!Tune_Service()) return false;
        if (HAL_GetTick() - last_request >= 300U) {
            Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, ODOM_FREQ_50HZ);
            last_request = HAL_GetTick();
        }
        DFCom_Poll();
        if (g_odom.frame_count != s->odom) {
            s->odom = g_odom.frame_count;
            if (!ChassisStopped()) count = 0U;
            else if (++count >= 3U) {
                s->x0 = g_odom.n_pos_x_m;
                s->y0 = g_odom.n_pos_y_m;
                s->yaw0 = g_odom.yaw_rad;
                s->last_odom_ms = HAL_GetTick();
                return true;
            }
        }
        osDelay(5U);
    }
    return false;
}

static bool UsableMaterial(const MaixFrame *f, uint8_t color)
{
    return f->checked && f->detected && f->command == 0xC1U &&
           f->width == VISION_MAT_W && f->height == VISION_MAT_H &&
           (!color || color == f->color);
}

/* 成功必须同时满足连续实测帧、滤波位置、零速指令和多帧实际静止。 */
static bool InWindow(const VisionLoop *s, uint16_t tx, uint16_t ty, uint8_t tol)
{
    return InCircle((float)g_visual.error_x, (float)g_visual.error_y, tol) &&
           InCircle(s->x.p - tx, s->y.p - ty, tol);
}

static VisualPosition_Result_t AlignMaterial(uint16_t tx, uint16_t ty, float yaw_deg,
                                              uint8_t tol, uint32_t timeout)
{
    VisionLoop s = {0};
    MaixFrame f;
    uint32_t started = HAL_GetTick(), last_tick, now, last_stream;
    uint8_t good = 0U;
    if (!VisualStop()) return VISUAL_TX_FAILED;
    if (!CalibrationOK()) return VISUAL_BAD_CALIBRATION;
    if (!timeout || tx >= VISION_MAT_W || ty >= VISION_MAT_H || tol > 20U ||
        tune_v.color > 6U || !isfinite(yaw_deg) ||
        (yaw_deg != VISUAL_HOLD_HEADING && fabsf(yaw_deg) > 180.0f))
        return VISUAL_POSITION_BAD_PARAMETER;
    if (!AwaitStandstill(&s, started, timeout))
        return HAL_GetTick()-started >= timeout ? VISUAL_POSITION_TIMEOUT : VISUAL_ODOM_LOST;

    /* 独立车型只做平移。指定角度时要求已处于该里程计航向附近，不主动转车。 */
    if (yaw_deg != VISUAL_HOLD_HEADING) s.yaw0 = DFCOM_DEG2RAD(yaw_deg);
    s.color = tune_v.color;
    Maixcam_setmode(s.color ? ColorToCameraMode(s.color) : 1U);
    Maixcam_GetFrame(&f);
    s.last_count = f.count;
    s.breaks = f.breaks;
    last_stream = last_tick = HAL_GetTick();
    /* 进入物料区之前的帧不能触发移动。锁定后只跟踪同色物块，跳变或失联就停。 */
    for (;;) {
        uint32_t dt_ms, gap, age;
        float dt, travel, yaw;
        bool fresh, valid, in_window;
        now = HAL_GetTick();
        if (now - started >= timeout) return VISUAL_POSITION_TIMEOUT;
        gap = timeout - (now - started);
        osDelay(gap < ARM_CAMERA_CONTROL_MS ? gap : ARM_CAMERA_CONTROL_MS);
        if (!Tune_Service()) return VISUAL_POSITION_NOT_READY;
        Maixcam_Service();
        DFCom_Poll();
        Maixcam_GetFrame(&f);
        now = HAL_GetTick();
        dt_ms = now - last_tick;
        last_tick = now;
        g_visual.elapsed_ms = now - started;
        if (now - started >= timeout) return VISUAL_POSITION_TIMEOUT;
        if (dt_ms > ARM_CAMERA_ODOM_TIMEOUT_MS || !OdomFinite()) return VISUAL_ODOM_LOST;
        dt = (float)dt_ms * 0.001f;
        s.commanded_m += hypotf(s.vx, s.vy) * dt;
        travel = hypotf(g_odom.n_pos_x_m - s.x0, g_odom.n_pos_y_m - s.y0);
        g_visual.travel_m = travel;
        if (travel >= ARM_CAMERA_MAX_TRAVEL_M || s.commanded_m >= ARM_CAMERA_MAX_TRAVEL_M)
            return VISUAL_LIMIT;
        yaw = fabsf(g_odom.yaw_rad - s.yaw0);
        if (yaw > 3.141593f) yaw = fabsf(yaw - 6.283185f);
        if (yaw > VISION_HEADING_LIMIT_RAD) return VISUAL_MOVING;
        if (now - s.last_odom_ms > ARM_CAMERA_ODOM_TIMEOUT_MS ||
            DCarTimer_NowMs() - g_odom.local_tick_ms > ARM_CAMERA_ODOM_TIMEOUT_MS)
            return VISUAL_ODOM_LOST;
        if (g_odom.frame_count != s.odom) {
            s.odom = g_odom.frame_count;
            s.last_odom_ms = now;
            if (ChassisStopped() && s.vx == 0.0f && s.vy == 0.0f) {
                if (!s.still) s.last_still_ms = now;
                if (s.still < 255U) ++s.still;
            } else s.still = 0U;
        }

        ObserveFrame(&f, tx, ty);
        fresh = f.count != s.last_count;
        age = now - f.received_ms;
        valid = UsableMaterial(&f, s.color) && age < ARM_CAMERA_FRAME_TIMEOUT_MS;
        /* 有效空帧允许在物料区等目标。串口静默、旧协议或锁定后失联禁止继续。 */
        if (now - last_stream >= ARM_CAMERA_FRAME_TIMEOUT_MS ||
            (s.acquired && now - s.last_good >= ARM_CAMERA_FRAME_TIMEOUT_MS))
            return VISUAL_CAMERA_LOST;
        if (fresh && f.checked && f.command == 0xC1U &&
            f.width == VISION_MAT_W && f.height == VISION_MAT_H)
            last_stream = f.received_ms;
        if (s.breaks != f.breaks || (fresh && f.count - s.last_count != 1U)) {
            s.consecutive = 0U;
            good = 0U;
        }
        s.breaks = f.breaks;
        s.last_count = f.count;
        if (fresh && valid) {
            gap = f.received_ms - s.last_good;
            if (!s.acquired) {
                s.color = f.color;
                s.start_error = hypotf((float)g_visual.error_x, (float)g_visual.error_y);
            } else if (fabsf((float)f.x - s.x.p) > 32.0f || fabsf((float)f.y - s.y.p) > 32.0f) {
                return VISUAL_WRONG_TARGET;
            }
            if (!s.acquired || gap > ARM_CAMERA_MAX_GAP_MS || !good) {
                AxisInit(&s.x, (float)f.x);
                AxisInit(&s.y, (float)f.y);
                s.consecutive = 0U;
                good = 1U;
            } else if (gap) {
                AxisUpdate(&s.x, (float)f.x, gap * 0.001f);
                AxisUpdate(&s.y, (float)f.y, gap * 0.001f);
                if (good < 255U) ++good;
            } else {
                s.consecutive = 0U; /* 同一毫秒的批量数据不能累积到位帧 */
                good = 0U;
                fresh = false;
            }
            s.acquired = 1U;
            s.last_good = f.received_ms;
            g_visual.filtered_x = s.x.p;
            g_visual.filtered_y = s.y.p;
            if (s.commanded_m > 0.008f &&
                hypotf(s.x.p - tx, s.y.p - ty) > s.start_error + 6.0f)
                return VISUAL_LIMIT;
        }
        age = s.acquired ? now - s.last_good : now - started;
        g_visual.age_ms = age;
        if (!valid || !s.acquired || age > ARM_CAMERA_MAX_GAP_MS) {
            s.consecutive = 0U;
            if (!valid) good = 0U;
        }
        in_window = valid && s.acquired && age <= ARM_CAMERA_MAX_GAP_MS &&
                    InWindow(&s, tx, ty, tol);
        if (!valid || good < 2U) {
            float brake = hypotf(s.vx, s.vy) - tune_v.accel * dt;
            LimitVector(&s.vx, &s.vy, brake > 0.0f ? brake : 0.0f);
        } else {
            VisualPD(&s, tx, ty, tol, age, dt);
        }
        if (s.vx != 0.0f || s.vy != 0.0f) s.still = 0U;
        if (!in_window || !s.still) s.consecutive = 0U;
        else if (fresh && s.consecutive < 255U) ++s.consecutive;
        g_visual.consecutive = s.consecutive;
        g_visual.settled_ms = s.still ? now - s.last_still_ms : 0U;
        if (!VisualVelocity(s.vx, s.vy)) return VISUAL_TX_FAILED;
        if (fresh && age < ARM_CAMERA_PREDICT_MS && in_window && s.consecutive >= tune_v.frames &&
            s.still >= 3U && g_visual.settled_ms >= ARM_CAMERA_SETTLE_MS &&
            now - s.last_odom_ms < 60U) {
            g_visual.confirmed_ms = now;
            return VISUAL_POSITION_OK;
        }
    }
}

/* 复核对准至 M2 发令之间的帧。空帧、错色、跳号、间隔过长均取消本次下降。
 * 最多允许一张可逐一核验的新帧，避免读编码器期间漏掉中间的异常帧。 */
static VisualPosition_Result_t CheckEvidence(uint16_t tx, uint16_t ty, uint8_t tol)
{
    MaixFrame f;
    uint32_t now;
    DFCom_Poll();
    Maixcam_GetFrame(&f);
    now = HAL_GetTick();
    if (!Maixcam_Ready() || !UsableMaterial(&f, g_visual.color) ||
        f.breaks != g_visual.breaks || f.count - g_visual.frame > 1U ||
        now - g_visual.confirmed_ms >= ARM_CAMERA_MAX_GAP_MS ||
        now - f.received_ms >= ARM_CAMERA_PREDICT_MS ||
        !InCircle((float)f.x - tx, (float)f.y - ty, tol))
        return VISUAL_CAMERA_LOST;
    if (!ChassisStopped() || DCarTimer_NowMs() - g_odom.local_tick_ms >= 60U)
        return VISUAL_MOVING;
    ObserveFrame(&f, tx, ty);
    return VISUAL_POSITION_OK;
}

/* 跳过抓放之前，丢弃减速期积压数据，必须看到零速之后的新里程帧连续静止。
 * 最多再等 650 ms。里程不更新、停车失败、急停和通信中断均不得进入下一轮。 */
bool VisualPosition_ConfirmStop(uint32_t *still_ms, uint32_t *samples)
{
    uint32_t begin, now, last, first, count;
    *still_ms = *samples = 0U;
    if (!VisualStop()) {
        g_visual.result = VISUAL_TX_FAILED;
        return false;
    }
    DFCom_Poll();
    count = g_odom.frame_count;
    first = last = begin = HAL_GetTick();
    do {
        if (!Tune_Service()) {
            g_visual.result = VISUAL_POSITION_NOT_READY;
            return false;
        }
        Maixcam_Service();
        DFCom_Poll();
        now = HAL_GetTick();
        if (now - last > ARM_CAMERA_ODOM_TIMEOUT_MS || !OdomFinite() ||
            DCarTimer_NowMs() - g_odom.local_tick_ms > ARM_CAMERA_ODOM_TIMEOUT_MS) {
            g_visual.result = VISUAL_ODOM_LOST;
            return false;
        }
        if (count != g_odom.frame_count) {
            if (now - last >= 60U || !ChassisStopped()) *samples = 0U;
            last = now;
            count = g_odom.frame_count;
            if (ChassisStopped() && DCarTimer_NowMs() - g_odom.local_tick_ms < 60U) {
                if (!*samples) first = now;
                ++*samples;
                *still_ms = now - first;
                if (*samples >= 3U && *still_ms >= ARM_CAMERA_SETTLE_MS) return true;
            }
        }
        osDelay(5U);
    } while (now - begin < 650U);
    g_visual.result = VISUAL_MOVING;
    return false;
}

/* 从 VJOG 路径调用，串口与急停已在 Tune_Wait 中复核。 */
bool VisualPosition_Recheck(void)
{
    if (g_visual.result != VISUAL_POSITION_OK || g_visual.consecutive < tune_v.frames ||
        g_visual.settled_ms < ARM_CAMERA_SETTLE_MS) return false;
    g_visual.result = CheckEvidence(g_arm_vision.target_x, g_arm_vision.target_y, tune_v.tol);
    return g_visual.result == VISUAL_POSITION_OK;
}
#endif

VisualPosition_Result_t VisualPosition_Run(uint16_t target_x,
                                           uint16_t target_y,
                                           float target_yaw_deg,
                                           uint8_t tolerance,
                                           uint32_t timeout_ms)
{
#if ARM_USE_DCAR_VISION
    VisualPosition_Result_t result;
    memset((void *)&g_visual, 0, sizeof(g_visual));
    g_visual.mode = g_arm_vision.mode;
    g_visual.result = VISUAL_ALIGNING;
    result = AlignMaterial(target_x, target_y, target_yaw_deg, tolerance, timeout_ms);
    if (!VisualStop()) result = VISUAL_TX_FAILED;
    if (result == VISUAL_POSITION_OK)
        result = CheckEvidence(target_x, target_y, tolerance);
    g_visual.result = result;
    return result;
#else
    /* 旧地图分支未交出队列控制权时不混发速度指令。 */
    (void)target_x; (void)target_y; (void)target_yaw_deg; (void)tolerance; (void)timeout_ms;
    return VISUAL_POSITION_NOT_READY;
#endif
}

#if ARM_USE_DCAR_VISION
bool Tune_Calibrated(void) { return CalibrationOK(); }
bool Tune_ZeroSpeed(void) { return VisualStop(); }

/* Without a working base link do not start even the approach or the PC9 cycle. */
bool Tune_CheckBase(void)
{
    VisionLoop state = {0};
    return VisualStop() && AwaitStandstill(&state, HAL_GetTick(), 1200U);
}

bool Tune_Drive(int32_t dir, int32_t speed, int32_t interval)
{
    VisionLoop state = {0};
    uint32_t t;
    float v = speed * 0.001f;
    float vx = dir == 1 ? v : dir == 2 ? -v : 0;
    float vy = dir == 3 ? v : dir == 4 ? -v : 0;
    if (!VisualStop() || !AwaitStandstill(&state,HAL_GetTick(),1200U)) return false;
    t = HAL_GetTick();
    while (HAL_GetTick()-t < (uint32_t)interval) {
        DFCom_Poll();
        if (!Tune_Service() || DCarTimer_NowMs() - g_odom.local_tick_ms > 120U ||
            fabsf(g_odom.yaw_rad - state.yaw0) > VISION_HEADING_LIMIT_RAD ||
            hypotf(g_odom.n_pos_x_m-state.x0,g_odom.n_pos_y_m-state.y0) > 0.04f ||
            !VisualVelocity(vx,vy) || !Tune_Wait(10U)) return false;
    }
    return VisualStop() && AwaitStandstill(&state,HAL_GetTick(),1200U);
}

void VisualPosition_BootTask(void)
{
    bool cam_ok = Maixcam_StartDma() != 0U;
    bool car_ok = DFCom_Init();
    g_visual.result = VISUAL_POSITION_NOT_READY;
    if (!VisualStop()) car_ok = false;
    Maixcam_setmode(1U);
    Tune_Task(cam_ok, car_ok);
}
#endif

VisualPosition_Result_t VisualPosition_RunRawMaterial(uint16_t target_x,
                                                      uint16_t target_y,
                                                      float target_yaw_deg,
                                                      uint8_t tolerance,
                                                      uint32_t timeout_ms)
{
    return VisualPosition_Run(target_x, target_y, target_yaw_deg,
                              tolerance, timeout_ms);
}

//******************************************************************************************原料区域的函数************************
/* 新原料区处理集中在action中；旧task_judge/GrabMaterialsInOrder仅保留兼容。
 * 仅最后一抓跳过robot_task.c的回中间动作；共享ZDT_set/servo_set不变。
 */
volatile uint16_t raw_grab_test_layout = 0U;

/* 按左/中/右调用用户原来封装的抓取动作，slot为车上存料槽1/2/3。
 * 电机脉冲、舵机、夹爪和动作等待均以robot_task.c里的grab_*为准。
 */
void RawGrab_GrabPosition(RawGrab_Position_t position, uint8_t slot)
{
    switch (position) {
    case RAW_GRAB_LEFT:   grab_left(slot);   break;
    case RAW_GRAB_MIDDLE: grab_middle(slot); break;
    case RAW_GRAB_RIGHT:  grab_right(slot);  break;
    default: break;
    }
}

/* 旧排列已由定位或上一抓确认，不再等物料转回旧位置。
 * 总流程传入下一120度位次中“仍可见的物料颜色和位置”。
 * 本函数只等模式切换后的新帧确认该新位置，不以颜色消失作为到位依据。
 * 无角度传感器：这是已知转盘顺序下的视觉换位推断，不是机械角度测量。
 */
void RawGrab_WaitColorAt(uint8_t color, RawGrab_Position_t position)
{
    uint16_t target_x;
    uint16_t target_y;
    int32_t tolerance = RAW_GRAB_TOLERANCE_PX;
    uint32_t baseline;

    switch (position) {
    case RAW_GRAB_LEFT:
        target_x = RAW_GRAB_LEFT_X_PX;
        target_y = RAW_GRAB_LEFT_Y_PX;
        break;
    case RAW_GRAB_MIDDLE:
        target_x = RAW_GRAB_EXTENDED_MIDDLE_X_PX;
        target_y = RAW_GRAB_EXTENDED_MIDDLE_Y_PX;
        break;
    case RAW_GRAB_RIGHT:
        target_x = RAW_GRAB_RIGHT_X_PX;
        target_y = RAW_GRAB_RIGHT_Y_PX;
        break;
    default: return;
    }
    Maixcam_setmode(ColorToCameraMode(color));
    baseline = maixcam_frame_count;
    for (;;) {
        uint32_t frame = maixcam_frame_count;
        uint8_t measured_color = *(volatile uint8_t *)&WuLiaoData;
        uint8_t command = *(volatile uint8_t *)&move_maix;
        uint16_t x = YuanData[0], y = YuanData[1];
        uint32_t update_ms = maixcam_last_update_ms;
        int32_t dx = (int32_t)x - target_x;
        int32_t dy = (int32_t)y - target_y;
        if (frame == maixcam_frame_count && frame != 0U && frame != baseline &&
            (uint32_t)(HAL_GetTick() - update_ms) <= RAW_GRAB_FRAME_TIMEOUT_MS &&
            command == 0xB1U && measured_color == color &&
            dx >= -tolerance && dx <= tolerance &&
            dy >= -tolerance && dy <= tolerance) {
            return;
        }
        osDelay(RAW_GRAB_POLL_MS);
    }
}

uint8_t RawGrab_Run(uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t colors[3] = {a, b, c};
    uint8_t position[3], layout[3];
    uint8_t i, second_position, reference_position, reference_index;
    uint8_t third_position;
    uint8_t result = 0U;

    material_last = 0U;
    raw_grab_test_layout = 0U;
    yanse1 = yanse2 = 0U;
    mat_1 = mat_2 = mat_3 = 0U;
    if (a < 1U || a > 6U || b < 1U || b > 6U || c < 1U || c > 6U ||
        a == b || a == c || b == c) goto finish;

    Maixcam_setmode(1U);
    osDelay(100U);
    ser_set(-70, 800);
    osDelay(810U);
    /* 起初只能看中间，依次记录两个不同任务颜色；判断直接写在这里。 */
    for (i = 0U; i < 2U; ++i) {
        uint32_t baseline = maixcam_frame_count;
        for (;;) {
            uint32_t frame = maixcam_frame_count;
            uint8_t color = *(volatile uint8_t *)&WuLiaoData;
            uint8_t command = *(volatile uint8_t *)&move_maix;
            uint32_t update_ms = maixcam_last_update_ms;
            if (frame == maixcam_frame_count && frame != 0U && frame != baseline &&
                (uint32_t)(HAL_GetTick() - update_ms) <= RAW_GRAB_FRAME_TIMEOUT_MS &&
                command == 0xB1U && (color == a || color == b || color == c) &&
                (i == 0U || color != yanse1)) {
                if (i == 0U) yanse1 = color;
                else yanse2 = color;
                break;
            }
            osDelay(RAW_GRAB_POLL_MS);
        }
    }
    /* 第二次看到的颜色在中间；第一次看到的已转过120度。
     * 方向由宏决定，剩余颜色的位置由二维码三个颜色直接补出。
     * position[0/1/2]分别是a/b/c的位置，不再需要六种排列查表。
     */
    for (i = 0U; i < 3U; ++i) {
        if (colors[i] == yanse2) position[i] = RAW_GRAB_MIDDLE;
        else if (colors[i] == yanse1)
            position[i] = (RAW_GRAB_MIDDLE + RAW_GRAB_ROTATION_STEP) % 3U;
        else position[i] = 2U -
            (RAW_GRAB_MIDDLE + RAW_GRAB_ROTATION_STEP) % 3U;
        layout[position[i]] = i + 1U;
    }
    raw_grab_test_layout = layout[0] * 100U + layout[1] * 10U + layout[2];

    /* 此时摄像头能看中间：定位第二次看到的颜色，再按排列抓a。 */
    Maixcam_setmode(ColorToCameraMode(yanse2));
    if (VisualPosition_RunRawMaterial(RAW_GRAB_MIDDLE_X_PX, RAW_GRAB_MIDDLE_Y_PX,
            RAW_GRAB_POSITION_YAW_DEG, RAW_GRAB_POSITION_TOLERANCE_PX,
            RAW_GRAB_POSITION_TIMEOUT_MS) != VISUAL_POSITION_OK ||
        *(volatile uint8_t *)&WuLiaoData != yanse2) goto finish;

    RawGrab_GrabPosition((RawGrab_Position_t)position[0], 1U);
    mat_1 = a;

    /* 第二抓：直接按已知排列计算下一次120度的位置，不重新等旧状态。
     * b换位后在左右就识别b；b换到中间就直接发c的模式，看c的侧边新位置。
     * 不能先发b模式去等它回旧侧，否则b已经在中间时会一直收不到坐标。
     */
    second_position = (position[1] + RAW_GRAB_ROTATION_STEP) % 3U;
    reference_index = second_position == RAW_GRAB_MIDDLE ? 2U : 1U;
    reference_position = (position[reference_index] + RAW_GRAB_ROTATION_STEP) % 3U;
    RawGrab_WaitColorAt(colors[reference_index], (RawGrab_Position_t)reference_position);
    /* 新位次已被视觉确认，同步更新仍在转盘上的b/c位置，后续不再用旧排列。 */
    position[1] = second_position;
    position[2] = (position[2] + RAW_GRAB_ROTATION_STEP) % 3U;
    RawGrab_GrabPosition((RawGrab_Position_t)position[1], 2U);
    mat_2 = b;
    /* 第三抓：从刚确认的当前排列再算一次120度，不固定要求回左或回右。
     * 312/321的c下一位在中间，识别伸长后的中点(70,148)后中抓。
     * 其它排列保留原侧边等待规则，不靠颜色消失盲抓，也不重新等旧位置。
     */
    third_position = (position[2] + RAW_GRAB_ROTATION_STEP) % 3U;
    if (third_position == RAW_GRAB_MIDDLE &&
        raw_grab_test_layout != 312U && raw_grab_test_layout != 321U)
        third_position = (third_position + RAW_GRAB_ROTATION_STEP) % 3U;
    RawGrab_WaitColorAt(c, (RawGrab_Position_t)third_position);
    position[2] = third_position;
    material_last = 1U; /* Last raw grab: skip the return-to-middle tail. */
    RawGrab_GrabPosition((RawGrab_Position_t)position[2], 3U);
    mat_3 = c;
    result = 1U;
finish:
    material_last = 0U;
    /* 不论成功或定位失败，退出原料处理前都先收臂；失败由任务锁存等待。 */
	   ZDT_set(2,1300);
    ser_set(-145, 1000);
    osDelay(700U);
    return result;
}

//********************************************************************原料区域的函数****************************


//********************************************************************暂存区域和加工区域的动作函数******************
/* 第一圈加工：槽1->圆环a、槽2->圆环b、槽3->圆环c，取回原槽。 */
void Processing_First(uint8_t a, uint8_t b, uint8_t c)
{
    material_last = 0U;
    PutMaterialFromSlot(a, 1U);
    PutMaterialFromSlot(b, 2U);
    material_last = 1U; /* Last placement: skip return to middle. */
    PutMaterialFromSlot(c, 3U);
    material_last = 0U;

    /* 用户接口：若加工需要完成信号，在此判断完成后再取回。 */
    GrabMaterialToSlot(a, 1U);
    GrabMaterialToSlot(b, 2U);
    material_last = 1U; /* Last retrieval: skip return to middle. */
    GrabMaterialToSlot(c, 3U);
    material_last = 0U;
	
	  ZDT_set(1,0);
	  osDelay(100);
}

/* 第二圈加工：与第一圈独立，方便分别调整任务。 */
void Processing_Second(uint8_t a, uint8_t b, uint8_t c)
{
    material_last = 0U;
    PutMaterialFromSlot(a, 1U);
    PutMaterialFromSlot(b, 2U);
    material_last = 1U; /* Last placement: skip return to middle. */
    PutMaterialFromSlot(c, 3U);
    material_last = 0U;

    /* 用户接口：第二圈加工完成判断放在这里。 */
    GrabMaterialToSlot(a, 1U);
    GrabMaterialToSlot(b, 2U);
    material_last = 1U; /* Last retrieval: skip return to middle. */
    GrabMaterialToSlot(c, 3U);
    material_last = 0U;
	
	  ZDT_set(1,0);
		osDelay(100);
}

/* 第一圈暂存：地面第一层放置，不能使用叠放高度。 */
void Storage_First(uint8_t a, uint8_t b, uint8_t c)
{
    material_last = 0U;
    PutStorageMaterialFromSlot(a, 1U);
    PutStorageMaterialFromSlot(b, 2U);
    material_last = 1U; /* Last placement: skip return to middle. */
    PutStorageMaterialFromSlot(c, 3U);
    material_last = 0U;
}

/* 第二圈暂存：沿用put_material2的第二层叠放动作。 */
void Storage_Second(uint8_t a, uint8_t b, uint8_t c)
{
    material_last = 0U;
    PutMaterial2FromSlot(a, 1U);
    PutMaterial2FromSlot(b, 2U);
    material_last = 1U; /* Last placement: skip return to middle. */
    PutMaterial2FromSlot(c, 3U);
    material_last = 0U;
}

void put_material(int number)
{
    /* 兼容旧接口：原先圆环号和槽号相同，调用行为保持不变。 */
    PutMaterialFromSlot(number, (uint8_t)number);
}

void PutMaterialFromSlot(int number, uint8_t slot)
{
	if(number==2)
	{
			Plate(slot);
		    ser_set(-145,750);
		    HAL_Delay(400);
	     ZDT_set(2,400);
	     HAL_Delay(100);	
		   ZDT_set(1,4500);
		   HAL_Delay(500);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(200);
		    ser_set(-69,800);
		    HAL_Delay(400);
		    ZDT_set(2,3000);
		    HAL_Delay(100);
		    ZDT_set(1,9600);
		    HAL_Delay(1150);
		
      servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
				if (material_last == 0U)
			 {
			     ser_set(-70,800);
			     HAL_Delay(600);
			 }
	}
    if(number==1)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
	     ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		
       ser_set(-101,550);
		 HAL_Delay(400);
		    ZDT_set(2,4600);
		    HAL_Delay(100);		
		    ZDT_set(1,9600);
		    HAL_Delay(1100);
      servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			
			 if (material_last == 0U)
			 {
			     ser_set(-70,800);
			     HAL_Delay(600);
			 }
	}
    if(number==3)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
		ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		    ser_set(-39,1100);
		 HAL_Delay(800);
		    ZDT_set(2,5900);
		    HAL_Delay(400);		
		    ZDT_set(1,9600);
		    HAL_Delay(1100);
		
		
    servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			 if (material_last == 0U)
			 {
			     ser_set(-70,500);
			     HAL_Delay(500);
			 }
	}

}

/* 暂存区第一层独立放置：初始参数与粗加工相同，后续只在此函数调试。 */
void PutStorageMaterialFromSlot(int number, uint8_t slot)
{
	if(number==2)
	{
			Plate(slot);
		    ser_set(-145,750);
		    HAL_Delay(400);
	     ZDT_set(2,400);
	     HAL_Delay(100);	
		   ZDT_set(1,4500);
		   HAL_Delay(500);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(200);
		    ser_set(-69,800);
		    HAL_Delay(400);
		    ZDT_set(2,3000);
		    HAL_Delay(100);
		    ZDT_set(1,9600);
		    HAL_Delay(1150);
		
      servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
				if (material_last == 0U)
			 {
			     ser_set(-70,800);
			     HAL_Delay(600);
			 }
	}
    if(number==1)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
	     ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		
       ser_set(-101,550);
		 HAL_Delay(400);
		    ZDT_set(2,4600);
		    HAL_Delay(100);		
		    ZDT_set(1,9600);
		    HAL_Delay(1100);
      servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			
			 if (material_last == 0U)
			 {
			     ser_set(-70,800);
			     HAL_Delay(600);
			 }
	}
    if(number==3)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
		ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		    ser_set(-39,1100);
		 HAL_Delay(800);
		    ZDT_set(2,5900);
		    HAL_Delay(400);		
		    ZDT_set(1,9600);
		    HAL_Delay(1100);
		
		
    servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			 if (material_last == 0U)
			 {
			     ser_set(-70,500);
			     HAL_Delay(500);
			 }
	}

}

void grab_material(int number)
{
    /* 兼容旧接口：仍将指定圆环的物料放回同号槽。 */
    GrabMaterialToSlot(number, (uint8_t)number);
}

void GrabMaterialToSlot(int number, uint8_t slot)
{
	if(number==2)
	{
		    ser_set(-69,800);
		    HAL_Delay(600);//转回圆环角度
		    Plate(slot);
		
		   ZDT_set2(1,9500);
			HAL_Delay(10);
			ZDT_set2(2,3000);
		    HAL_Delay(800);
		
				servo_set(1);
		
		   ZDT_set2(1,1000);
			HAL_Delay(10);
			ZDT_set2(2,400);
		  HAL_Delay(600);
		    ser_set(-145,800);
		    HAL_Delay(500);//回到转盘处
				
		
		   ZDT_set2(1,4200);
			HAL_Delay(10);
			ZDT_set2(2,400);
		  HAL_Delay(500);
			servo_set(2);
				
			ZDT_set2(1,2000);
			HAL_Delay(100);
			ZDT_set2(2,1300);
		  HAL_Delay(200);
			
		    if (material_last == 0U)
		    {
		        ser_set(-69,800);
		        HAL_Delay(500);
		    }
	}
    if(number==1)
	{
		    ser_set(-101,800);
		    HAL_Delay(600);//转回圆环角度
		    Plate(slot);
		
		   ZDT_set2(1,9500);
			HAL_Delay(10);
			ZDT_set2(2,4800);
		    HAL_Delay(800);
		
				servo_set(1);
		
		   ZDT_set2(1,1000);
			HAL_Delay(400);
			ZDT_set2(2,400);
		  HAL_Delay(600);
		    ser_set(-145,800);
		    HAL_Delay(500);//回到转盘处
				
		
		   ZDT_set2(1,4200);
			HAL_Delay(10);
			ZDT_set2(2,400);
		  HAL_Delay(500);
			servo_set(2);
				
			ZDT_set2(1,2000);
			HAL_Delay(100);
			ZDT_set2(2,1300);
		  HAL_Delay(200);
			
		    if (material_last == 0U)
		    {
		        ser_set(-69,800);
		        HAL_Delay(500);
		    }
	}
    if(number==3)
	{
		    ser_set(-38,800);
		    HAL_Delay(600);//转回圆环角度
		    Plate(slot);
		
		   ZDT_set2(1,9500);
			HAL_Delay(10);
			ZDT_set2(2,5800);
		    HAL_Delay(800);
		
				servo_set(1);
		
		   ZDT_set2(1,1000);
			HAL_Delay(10);
			ZDT_set2(2,400);
		  HAL_Delay(600);
		    ser_set(-145,800);
		    HAL_Delay(500);//回到转盘处
				
		
		   ZDT_set2(1,4200);
			HAL_Delay(10);
			ZDT_set2(2,400);
		  HAL_Delay(500);
			servo_set(2);
				
			ZDT_set2(1,2000);
			HAL_Delay(100);
			ZDT_set2(2,1300);
		  HAL_Delay(200);
			
		    if (material_last == 0U)
		    {
		        ser_set(-69,800);
		        HAL_Delay(500);
		    }
	}
}

void put_material2(int number)
{
    /* 兼容旧接口，第二层高度仍沿用原来的动作参数。 */
    PutMaterial2FromSlot(number, (uint8_t)number);
}

void PutMaterial2FromSlot(int number, uint8_t slot)
{
	if(number==2)
	{
			Plate(slot);
		    ser_set(-145,750);
		    HAL_Delay(400);
	     ZDT_set(2,400);
	     HAL_Delay(100);	
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(200);
		    ser_set(-69,800);
		    HAL_Delay(400);
		    ZDT_set(2,3200);
		    HAL_Delay(100);
		    ZDT_set(1,6300);
		    HAL_Delay(850);
		
            servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
	}
    if(number==1)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
	     ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		
       ser_set(-101,550);
		 HAL_Delay(400);
		    ZDT_set(2,4800);
		    HAL_Delay(300);		
		    ZDT_set(1,6300);
		    HAL_Delay(700);
       servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			
			 if (material_last == 0U)
			 {
			     ser_set(-70,800);
			     HAL_Delay(600);
			 }
	}
    if(number==3)
	{
		Plate(slot);
		ser_set(-145,800);
		HAL_Delay(500);
		
		ZDT_set(2,400);
	     HAL_Delay(200);		
		   ZDT_set(1,4500);
		   HAL_Delay(400);
		   servo_set(1);
	      ZDT_set(1,2000);
		    HAL_Delay(400);
		    ser_set(-38,1100);
		 HAL_Delay(800);
		    ZDT_set(2,6000);
		    HAL_Delay(400);		
		    ZDT_set(1,6300);
		    HAL_Delay(900);
		
		
    servo_set(2);
		
			ZDT_set(1,0);
			HAL_Delay(10);
			ZDT_set(2,1300);
			HAL_Delay(600);
			 if (material_last == 0U)
			 {
			     ser_set(-70,500);
			     HAL_Delay(500);
			 }
	}
}
//********************************************************************原料区域和加工区域的函数******************

