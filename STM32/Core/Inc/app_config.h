#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/*
 * ArmDesk 联调独占 UART5，雷达和雷达地图测试保持关闭。
 * 以下为原工程的雷达开关说明。
 * 0：底盘例程直接启动，工创主流程按固定地图规划。
 * 1：底盘例程或工创主流程使用 UART5。底盘联调上电固定选 2 区，
 *    原地停至少 3 秒，同时扫描方格并做 A* 规划，成功后才允许发车。
 */
#ifndef APP_RADAR_ENABLED
#define APP_RADAR_ENABLED 0
#endif

/* 扫码与串口屏联调。1=启动 USART2 接收 ADL625（115200、8N1），
 * 并用 USART1（115200、8N1）把实际扫到的四组任务码显示在 page0。
 * 此模式上电直接等扫码，与主流程的手动任务码开关无关。
 * 若同时启用 DCar 例程，扫码和显示在独立的 FreeRTOS 任务中运行。
 */
#ifndef APP_HMI_TEST_ENABLED
#define APP_HMI_TEST_ENABLED 1
#endif

/* DCar 底盘联调。与扫码屏开关可同时为 1，二维码只更新显示。
 * 两项均为 0 时走工创流程，地图导航适配接通前仍停在 WAIT_DCAR。
 */
#ifndef APP_DCAR_DEMO_ENABLED
#define APP_DCAR_DEMO_ENABLED 1
#endif

/* 底盘联调方式：1=从 2 区去扫码点，再按雷达 A* 跑工位并回库；
 * 车头按场地图 Y 正向摆放。直路可走时沿 Y 直行，有障碍时按 A* 绕行。
 * 原料区、加工区和暂存区在通道点停稳，用车身右侧靠近，再沿原轴离站。
 * 回库保持到达时的航向，按入库段净空决定直接或分轴平移。联调时跳过机构动作。
 * 0=恢复原来的四段固定例程。两种方式都不初始化机械臂和夹爪。
 */
#ifndef APP_DCAR_MAP_TEST_ENABLED
#define APP_DCAR_MAP_TEST_ENABLED 0
#endif

#if APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED && !APP_RADAR_ENABLED
#error APP_DCAR_MAP_TEST_ENABLED_requires_APP_RADAR_ENABLED
#endif

/* 上电机械臂总开关。关闭后跳过上电动作，按上面的底盘/扫码配置启动。 */
#ifndef APP_ARM_BOOT_TEST_ENABLED
#define APP_ARM_BOOT_TEST_ENABLED 1
#endif

/* 总开关开启时，1=执行下方的独立机械臂流程，0=恢复原自检和底盘流程。
 * 每次上电或复位都从当时位置再走一次，操作前应让三轴回到起始姿态。
 * 抓取和放置都直接用度数，正值 CW，负值 CCW。舵机 1、4 共用 PC10。
 */
#ifndef ARM_BOOT_GRAB_ENABLED
#define ARM_BOOT_GRAB_ENABLED 1
#endif

/* HTS 逻辑舵机和总线 ID 的映射。用户要求把原 ID1、ID4 指令互换。
 * 机械臂代码中的“舵机 1”现在发给总线 ID4，“舵机 4”现在发给总线 ID1。
 * 物料转盘的旧接口仍单独使用 MATERIAL_PLATE_SERVO_ID。 */
#define ARM_SERVO1_COMMAND_ID       4U
#define ARM_SERVO4_COMMAND_ID       1U

/* 只在独立三轴抓放分支使用视觉。设为 0 可恢复原固定抓放。 */
#ifndef ARM_CAMERA_CLOSED_LOOP_ENABLED
#define ARM_CAMERA_CLOSED_LOOP_ENABLED 1U
#endif
#define ARM_CAMERA_TARGET_COLOR       0U  /* 0=首次锁定的颜色，1~6=固定颜色 */
#define ARM_CAMERA_TOLERANCE_PX       6U  /* 160×160 画面中的圆形半径，RAM 可调 1~12 px */
#define ARM_CAMERA_FRAME_TIMEOUT_MS 300U  /* 超时硬停车，禁止下降 */
#define ARM_CAMERA_LOCK_TIMEOUT_MS 3000U  /* 每轮对准上限，含等待新帧和滤波 */
#define ARM_CAMERA_STABLE_FRAMES      5U
#define ARM_CAMERA_SLOW_MS           75U  /* 未及时收到下一帧时逐步降低预测指令 */
#define ARM_CAMERA_PREDICT_MS       110U  /* 限速预测，不能用预测位置确认到位 */
#define ARM_CAMERA_MAX_GAP_MS       130U  /* 允许约 10 fps，超出则重新累积 */
#define ARM_CAMERA_MAX_TRAVEL_M    0.08f  /* 微调累计指令距离与里程计位移上限 */
#define ARM_CAMERA_MAX_SPEED_MPS   0.04f
#define ARM_CAMERA_ACCEL_MPS2      0.18f
#define ARM_CAMERA_KP              2.30f  /* 位置误差 m → m/s */
#define ARM_CAMERA_KD              0.15f  /* 速度估计 m/s → m/s */
#define ARM_CAMERA_SMOOTH_S        0.05f
#define ARM_CAMERA_ODOM_TIMEOUT_MS  150U
#define ARM_CAMERA_CONTROL_MS        10U
#define ARM_CAMERA_SETTLE_MS        150U

/* 1=仅运行电机 3、1 和舵机 1，打开后停留。无地址 2 指令，无广播。
 * 0=恢复完整抓放流程（需要电机 2 回包）。 */
#ifndef ARM_BOOT_AXES_13_ONLY
#define ARM_BOOT_AXES_13_ONLY 0
#endif
#if ARM_BOOT_AXES_13_ONLY && (!APP_ARM_BOOT_TEST_ENABLED || !ARM_BOOT_GRAB_ENABLED)
#error ARM_BOOT_AXES_13_ONLY_requires_the_independent_arm_mode
#endif

#define ARM_USE_DCAR_VISION (APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED && \
                             !ARM_BOOT_AXES_13_ONLY && ARM_CAMERA_CLOSED_LOOP_ENABLED)

/* ★ Keil 的 Arm_Grab_Place 分组下修改动作和角度。
 * bsp/scr/arm_grab.c   抓取，含舵机 1 初始、打开和抓紧位置。
 * bsp/scr/arm_place.c  放置，含舵机 1 松爪和舵机 4 两个换盘位置、时间。
 * 两只总线舵机只发送指令并等待。下方的通信和到位判据用于三台步进电机。 */
#define ARM_BOOT_READY_TIMEOUT_MS     2000U  /* 上电读取全部起点的总窗口 */
#define ARM_BOOT_READY_RETRY_MS         50U
#define ARM_START_RETRY_MS             600U  /* 放置每段起点读取失败时的补查窗口 */
#define ARM_RETRY_GAP_MS                 5U  /* 失败后留出帧间隔再查 */
#define ARM_BUS_GAP_MS                   2U  /* 起点回包与位移指令间隔 */
#define ARM_AXIS_TIMEOUT_MS           4000U  /* 每段位移到位超时 */
#define ARM_POLL_MS                     20U
#define ARM_COUNTS_PER_REV           65536U
#define ARM_TOLERANCE_COUNTS            91   /* 约 ±0.5° */
#define ARM_SETTLED_SAMPLES              3U  /* 3 个有效到位样本，超差立即清零 */
#define ARM_SAMPLE_GAP_MS               85U  /* 相邻有效样本相隔太久时重新计数 */

/* 仅在关闭独立抓取时有效。1=按 SPIN1/2 开关读位置或转动，0=三轴往返自检。
 */
#ifndef ARM_BOOT_TEST_SIMPLE_SPIN
#define ARM_BOOT_TEST_SIMPLE_SPIN 1
#endif

/* 角度转脉冲的基数：驱动器默认 16 细分、1.8° 步距角 → 200*16 = 3200 脉冲/圈。
 * 脉冲数 = 3200 * 角度 / 360。细分改过就要按 200*细分 重算这个基数。
 *   120° → 1067
 *   240° → 2133
 *   360° → 3200
 */
#define ARM_BOOT_TEST_PULSES_PER_REV 3200U

/* 单轴动作开关：0=上电只读位置、不驱动电机；1=读完位置后执行动作。
 * 现在两个都设 0：上电静默记录当前位置，机构完全不动。
 * 需要看某个位置对应多少脉冲时，断电挪动机构再上电，屏幕 t2/t3 会更新。
 */
#define ARM_BOOT_TEST_SPIN1_ENABLE      0U   /* 轴1 横轴 */
#define ARM_BOOT_TEST_SPIN2_ENABLE      0U   /* 轴2 竖轴 */

/* 轴1（地址1，升降）：反转 120° */
#define ARM_BOOT_TEST_SPIN1_PULSES   1067U
#define ARM_BOOT_TEST_SPIN1_DIR         1U   /* 0=正转(CW)，1=反转(CCW) */

/* 轴2（地址2，伸缩）：正转 240° */
#define ARM_BOOT_TEST_SPIN2_PULSES   2133U
#define ARM_BOOT_TEST_SPIN2_DIR         0U   /* 0=正转(CW)，1=反转(CCW) */

/* 伸缩轴的旧版地址。v4.4 用的是地址 6，v4.6 代码改成 2。
 * 已确认实际地址是 2，这个宏暂时留作备用，不参与动作。
 */
#define ARM_BOOT_TEST_EXTEND_ALT_ADDR   6U

#define ARM_BOOT_TEST_SPIN_RPM        100U
#define ARM_BOOT_TEST_SPIN_ACC        200U
/* 100rpm ≈ 5333 脉冲/秒：1067 约 200ms、2133 约 400ms，加减速段留足余量。 */
#define ARM_BOOT_TEST_SPIN1_MS        700U
#define ARM_BOOT_TEST_SPIN2_MS       1000U

/* 以下三项仅供旧自检。抓放模式改 arm_grab.c 和 arm_place.c。
 * 驱动把角度限制在 0~240°，位置值 = 角度 × 1000 / 240。
 * 抓放模式只在松爪到位后驱动逻辑舵机 4 对应的命令 ID1。
 */
#define SERVO_ID1_BOOT_ANGLE_DEG    75.0f
#define SERVO_ID4_BOOT_ANGLE_DEG   140.0f
#define SERVO_BOOT_MOVE_TIME_MS     500U

/* 安全位：伸缩收回、升降最高。测试开始和结束都先回到这里。 */
#define ARM_BOOT_TEST_EXTEND_SAFE   1300U
#define ARM_BOOT_TEST_LIFT_SAFE        0U
/* 往返测试目标位，按实机行程调整；超出机械限位会顶死。 */
#define ARM_BOOT_TEST_LIFT_OUT      3000U
#define ARM_BOOT_TEST_EXTEND_OUT    4000U
#define ARM_BOOT_TEST_ROTATE_OUT    1600U
/* 旋转轴零点和方向都未标定，先给一个方向位；顶限位就改成 1。 */
#define ARM_BOOT_TEST_ROTATE_DIR       0U
/* 测试转速/加速度，比正式动作慢，便于观察。 */
#define ARM_BOOT_TEST_RPM            150U
#define ARM_BOOT_TEST_ACC            200U
/* 每步等待时间，按 150rpm、3200 脉冲/圈估算后留余量。 */
#define ARM_BOOT_TEST_LIFT_MS        900U
#define ARM_BOOT_TEST_EXTEND_MS      900U
#define ARM_BOOT_TEST_ROTATE_MS      700U
#define ARM_BOOT_TEST_HOME_MS       1500U

/* 上电先扫描 1~8 号地址：给每个地址发一次 0x36 读累计位置，
 * 有应答就记录到 g_arm_boot_test.found_mask。只读不动作，安全。
 * 用途是确认驱动器真实地址，避免代码假设的 1/2/3 与实际不符。
 * 部分固件默认不回复 0x36，此时 found_mask 为 0 不代表通信一定不通。
 */
#define ARM_BOOT_TEST_SCAN_MAX          8U
#define ARM_BOOT_TEST_PROBE_TIMEOUT_MS 20U

/* 波特率自动扫描：驱动器出厂常见 115200/38400，本工程原设定 921600。
 * 按这个顺序逐个尝试，第一个有应答的就固定下来，后面直接用它发运动指令。
 * 全部无应答时回到 ARM_BOOT_TEST_BAUD_DEFAULT，不影响正常流程。
 */
#define ARM_BOOT_TEST_BAUD_DEFAULT 921600U
#define ARM_BOOT_TEST_BAUD_COUNT        4U

/* DCar 平移标定 = 卷尺实测位移 / DCar 原始 Odom 位移。
 * 初值根据 2 区到扫码线的现场短走现象估计。地图点位仍以实地毫米表示。
 */
#ifndef APP_DCAR_ODOM_DISTANCE_SCALE
#define APP_DCAR_ODOM_DISTANCE_SCALE 0.82f
#endif

/* 任务数据来源：1=手动测试，不等待扫码；0=恢复实际扫码。
 * 手动模式仍会行驶到扫码区，再按下列四组任务继续完整流程。
 * 只跳过扫码等待，不跳过后续视觉定位、抓取和码垛动作。
 */
#ifndef APP_MANUAL_TASK_ENABLED
#define APP_MANUAL_TASK_ENABLED 1
#endif

/* 每组是三位十进制数，三位不能重复；修改后重新编译、烧录并复位。
 * 第1/3组：两圈取料颜色，各位范围1~6，两组必须是相同颜色的排列。
 * 第2/4组：两圈加工圆环，各位范围1~3；第一圈暂存沿用第2组，
 * 第二圈暂存自动按颜色匹配第一层，不直接使用第4组放置顺序。
 * 当前123+123+123+123：两圈均取颜色1/2/3，加工圆环均为1/2/3。
 */
#define APP_MANUAL_TASK_GROUP1 642U
#define APP_MANUAL_TASK_GROUP2 123U
#define APP_MANUAL_TASK_GROUP3 462U
#define APP_MANUAL_TASK_GROUP4 321U

/* 主流程选区/准备状态，可在Watch查看g_app_start。按键只在WAIT_KEY读取。 */
typedef enum {
    APP_START_WAIT_KEY = 0,
    APP_START_WAIT_FEEDBACK,
    APP_START_WAIT_POSE,
    APP_START_PLANNING,
    APP_START_RUNNING,
    APP_START_DONE,
    APP_START_ERROR,
    APP_START_WAIT_DCAR, /* 已按键选区，等待 DCar 与地图导航接口接通。 */
    APP_START_WAIT_QR,   /* 已到扫码点，车停稳等待本次任务的二维码。 */
    APP_START_QR_WAIT_ODOM /* 已扫到码，重新发车前等待新的 DCar 里程计。 */
} AppStart_Status_t;

typedef enum {
    APP_START_FAULT_NONE = 0,
    APP_START_FAULT_BAD_ZONE,
    APP_START_FAULT_FEEDBACK_TIMEOUT,
    APP_START_FAULT_CHASSIS,
    APP_START_FAULT_POSE_QUEUE,
    APP_START_FAULT_POSE_TIMEOUT,
    APP_START_FAULT_PLAN,
    APP_START_FAULT_FOLLOWER
} AppStart_Fault_t;

typedef struct {
    AppStart_Status_t status;
    AppStart_Fault_t fault;
    uint8_t selected_zone; /* 0=未按键；1=PC13；2=PD13，上电只选择一次。 */
    uint32_t pose_sequence; /* 必须等电机任务completed_sequence匹配才允许规划。 */
} AppStart_State_t;

extern AppStart_State_t g_app_start;

#endif /* APP_CONFIG_H */
