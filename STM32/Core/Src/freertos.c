/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_config.h"
#include "DFCom.h"
#include "AIHMI.h"
#include "chassis_runtime.h"
#include "path_follower.h"
#include "radar_startup.h"
#include "robot_task.h"
#include "action.h"
#include "QR_code.h"
#include <math.h>
#include <stdio.h>
#include "actionInit.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 雷达只在主流程启动阶段扫描一次，区域由两个启动键同步选择。 */
#define RADAR_STARTUP_NODE_ID       1U
#define RADAR_STARTUP_TIMEOUT_MS    20000U
#define RADAR_STARTUP_POLL_MS       5U
#define START_KEY_DEBOUNCE_MS       20U
#define START_FEEDBACK_TIMEOUT_MS  5000U
#define START_POSE_TIMEOUT_MS      1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
AppStart_State_t g_app_start;

/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#if !ARM_USE_DCAR_VISION
#if APP_HMI_TEST_ENABLED && APP_DCAR_DEMO_ENABLED
static void StartQrDisplayTask(void const *argument);
#endif

#if !APP_HMI_TEST_ENABLED && !APP_DCAR_DEMO_ENABLED
static uint8_t MainTask_WaitForStartZone(void);
#endif

#if APP_RADAR_ENABLED && (APP_DCAR_DEMO_ENABLED || !APP_HMI_TEST_ENABLED)
static uint8_t MainTask_ScanAndPlan(void);
#endif

#if APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED
static bool MainTask_ConfirmDCarStopped(void);
static void MainTask_RunMapTest(uint32_t run_started_ms);
static void MainTask_ShowMapTiming(void);
#endif

#if !APP_HMI_TEST_ENABLED && !APP_DCAR_DEMO_ENABLED
static uint8_t MainTask_RunStageAction(uint8_t completed_stage);
static uint8_t MainTask_PrepareStart(void);
#endif

#endif
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* 循环 DMA 在主任务中启动，协议收发和解包由同一任务负责。 */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 2048);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);
  if (defaultTaskHandle == NULL) Error_Handler();

  /* USER CODE BEGIN RTOS_THREADS */
#if !ARM_USE_DCAR_VISION && APP_HMI_TEST_ENABLED && APP_DCAR_DEMO_ENABLED
  /* 底盘主任务会等待车端回执。独立的显示任务在等待期间仍能刷新任务码，
   * DCar 的发送、DMA 数据处理和队列状态则始终归底盘主任务负责。
   */
  osThreadDef(qrDisplayTask, StartQrDisplayTask, osPriorityNormal, 0, 512);
  if (osThreadCreate(osThread(qrDisplayTask), NULL) == NULL) {
    Error_Handler();
  }
#endif
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
__weak void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;

#if ARM_USE_DCAR_VISION
  /* 独占联调和底盘串口。禁止进入地图例程或自动跑车任务。 */
  VisualPosition_BootTask();
  for (;;) osDelay(100U);
#elif APP_DCAR_DEMO_ENABLED
#if APP_DCAR_MAP_TEST_ENABLED
  uint32_t run_started_ms = HAL_GetTick();
#endif
  /* 只有循环 DMA 接收正常启动时才发跑车命令。 */
  bool dcar_ready = DFCom_Init();
#if APP_RADAR_ENABLED
  /* 即使 DMA 接收初始化失败也尝试发取消和零速，防止复位前的任务继续。 */
  DFQueue_Cancel();
#endif
  if (dcar_ready) {
#if APP_RADAR_ENABLED
    /* 底盘联调上电固定选择 2 区，按键状态不参与选区。 */
    g_app_start.selected_zone = PP_START_ZONE_2;
#if APP_DCAR_MAP_TEST_ENABLED
    path_plan_set_orthogonal(1U);
#endif
    if (!path_plan_select_start_zone(g_app_start.selected_zone)) {
      g_app_start.fault = APP_START_FAULT_BAD_ZONE;
#if APP_DCAR_MAP_TEST_ENABLED
    } else if (!MainTask_ConfirmDCarStopped()) {
      g_app_start.fault = APP_START_FAULT_CHASSIS;
      AIHMI_SetRouteMessage("E: STOP");
#endif
    } else if (!MainTask_ScanAndPlan()) {
      g_app_start.fault = APP_START_FAULT_PLAN;
    } else
#endif
    {
#if APP_DCAR_MAP_TEST_ENABLED
      MainTask_RunMapTest(run_started_ms);
#else
      g_app_start.status = APP_START_RUNNING;
      DCar_RunDemo();
#endif
    }
  }
#if APP_DCAR_MAP_TEST_ENABLED
  else {
    /* 循环 DMA 未启动时不会进入停车握手，单独显示串口故障。 */
    AIHMI_SetRouteMessage("E: CAR RX");
  }
#endif

  /* 跑完回库后保持 DONE。失败则保留具体故障，停在这里继续接收反馈。 */
  if (g_app_start.status != APP_START_DONE) {
    if (g_app_start.fault == APP_START_FAULT_NONE) {
      g_app_start.fault = APP_START_FAULT_CHASSIS;
    }
    g_app_start.status = APP_START_ERROR;
  }
  for (;;) {
    DFCom_Poll();
#if APP_DCAR_MAP_TEST_ENABLED
    if (g_app_start.status == APP_START_DONE) MainTask_ShowMapTiming();
#endif
    osDelay(5U);
  }
#elif APP_HMI_TEST_ENABLED
  /* 仅启用扫码屏时由主任务负责显示，无需额外任务。 */
  AIHMI_RunQrTest();
#else
  /* 启动 DCar 串口接收，然后沿用 KEY1/KEY2 的选区确认。 */
  if (!DFCom_Init()) {
    g_app_start.fault = APP_START_FAULT_CHASSIS;
    g_app_start.status = APP_START_ERROR;
  } else {
    Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, ODOM_FREQ_10HZ);
    if (MainTask_PrepareStart() != 0U) {
      g_app_start.status = APP_START_PLANNING;
      /* 启动阶段完成 A* 规划，结果交给原路径跟随器。 */
#if APP_RADAR_ENABLED
      (void)MainTask_ScanAndPlan();
#else
      /* 雷达关闭时按固定地图规划。 */
      (void)RadarStartup_PlanWithoutRadar();
#endif

      if (RadarStartup_IsSuccessful() && PathFollower_Start(RadarStartup_GetPath())) {
        g_app_start.status = APP_START_RUNNING;
      } else {
        g_app_start.fault = RadarStartup_IsSuccessful() ?
                           APP_START_FAULT_FOLLOWER : APP_START_FAULT_PLAN;
        g_app_start.status = APP_START_ERROR;
        (void)ChassisRuntime_Stop();
      }
    }
  }

  /* 主任务持续解析 DCar 回传。工创地图和工位依旧由原路径状态机调度。 */
  for(;;)
  {
    DFCom_Poll();
    if (g_app_start.status == APP_START_RUNNING)
    {
      PathFollower_Process();
      /*
       * 车辆到达一个任务段终点并完全停车后，才进入对应工位处理。
       * MainTask_RunStageAction 返回 1 表示工位可以离站。调试时被注释的工位动作直接放行。
       * 原料/加工/暂存区由PathFollower_Continue先自动全向离站，再转向下一段。
       */
      if (g_path_follower.status == PATH_FOLLOWER_WAIT_ACTION)
      {
        if (MainTask_RunStageAction(g_path_follower.completed_stage) != 0U)
        {
          (void)PathFollower_Continue();
        }
      }
      if (g_path_follower.status == PATH_FOLLOWER_FAULT)
      {
        g_app_start.fault = APP_START_FAULT_FOLLOWER;
        g_app_start.status = APP_START_ERROR;
      }
      else if (g_path_follower.status == PATH_FOLLOWER_DONE)
      {
        g_app_start.status = APP_START_DONE;
      }
    }
    else
    {
      /* 等待 DCar 反馈或处理启动故障时，保持当前状态并让出 CPU。 */
    }
    osDelay(10);
  }
#endif /* 模块联调模式选择 */
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#if !ARM_USE_DCAR_VISION
#if APP_HMI_TEST_ENABLED && APP_DCAR_DEMO_ENABLED
static void StartQrDisplayTask(void const *argument)
{
  (void)argument;
  AIHMI_RunQrTest();
}
#endif

#if !APP_HMI_TEST_ENABLED && !APP_DCAR_DEMO_ENABLED
/* 单独按 KEY1 或 KEY2 才选区。两键同时按或都松开时继续等待。 */
static uint8_t MainTask_ReadStartKey(void)
{
    GPIO_PinState key1 = HAL_GPIO_ReadPin(START_KEY_GPIO_Port, START_KEY_Pin);
    GPIO_PinState key2 = HAL_GPIO_ReadPin(START_KEY2_GPIO_Port, START_KEY2_Pin);
    if (key1 == GPIO_PIN_RESET && key2 == GPIO_PIN_SET) return PP_START_ZONE_1;
    if (key2 == GPIO_PIN_RESET && key1 == GPIO_PIN_SET) return PP_START_ZONE_2;
    return 0U;
}

static uint8_t MainTask_WaitForStartZone(void)
{
    g_app_start.status = APP_START_WAIT_KEY;
    for (;;) {
        uint8_t zone;
        DFCom_Poll();
        zone = MainTask_ReadStartKey();
        if (zone != 0U) {
            osDelay(START_KEY_DEBOUNCE_MS);
            if (MainTask_ReadStartKey() == zone) return zone;
        }
        osDelay(5U);
    }
}
#endif

#if APP_RADAR_ENABLED && (APP_DCAR_DEMO_ENABLED || !APP_HMI_TEST_ENABLED)
/* 同一任务轮询两路 DMA，让 DCar 回传在雷达握手和扫描期间也能及时处理。 */
static uint8_t MainTask_ScanAndPlan(void)
{
    g_app_start.status = APP_START_PLANNING;
#if APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED
    AIHMI_SetRouteMessage("WAIT RADAR");
#endif
    (void)RadarStartup_Start(RADAR_STARTUP_NODE_ID,
                             g_app_start.selected_zone,
                             RADAR_STARTUP_TIMEOUT_MS);
    while (!RadarStartup_IsFinished()) {
        RadarStartup_Process();
        DFCom_Poll();
        osDelay(RADAR_STARTUP_POLL_MS);
    }
#if APP_HMI_TEST_ENABLED && APP_DCAR_DEMO_ENABLED
    if (g_radar_startup.grid_received) {
        AIHMI_SetObstacleGrids(g_radar_startup.grid_count, g_radar_startup.grid_ids);
    }
#endif
#if APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED
    if (!RadarStartup_IsSuccessful()) {
        AIHMI_SetRouteMessage(g_radar_startup.fault == RADAR_STARTUP_FAULT_NO_PATH ?
                              "E: PLAN" : "E: RADAR");
        return 0U;
    }
    /* 完整扫描和规划就绪，直接进入底盘反馈和发车流程。 */
#endif
    return RadarStartup_IsSuccessful();
}
#endif

#if APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED
/* 图上 Y 正向是车在 2 区的实际摆法，换算到程序航向为 180 度。 */
#define MAP_TEST_ZONE2_YAW_DEG PP_SCAN_RIGHT_YAW_DEG
/* 去扫码点的前进指令按上一版再乘 2，仍用地图目标坐标停车。 */
#define MAP_TEST_SCAN_SPEED_MPS 0.45f
#define MAP_TEST_SCAN_DISTANCE_SCALE 3.0f
#define MAP_TEST_TIMING_PAGE_MS 3000U

/* 串口屏在另一个任务发送文本，计时结果存在静态缓冲，整轮结束后只切换指针。 */
static char s_map_timing_lines[6][24];
static uint32_t s_map_timing_started_ms;

static void MainTask_ShowMapTiming(void)
{
    uint32_t page = (HAL_GetTick() - s_map_timing_started_ms) / MAP_TEST_TIMING_PAGE_MS;
    AIHMI_SetRouteMessage(s_map_timing_lines[page % (sizeof(s_map_timing_lines) /
                                                   sizeof(s_map_timing_lines[0]))]);
}

static void MainTask_FormatTiming(char *line, size_t capacity, const char *label, uint32_t ms)
{
    (void)snprintf(line, capacity, "%s %u.%us", label,
                   (unsigned)(ms / 1000U), (unsigned)((ms / 100U) % 10U));
}

static bool MainTask_ConfirmDCarStopped(void)
{
    uint32_t start_ms = HAL_GetTick();
    uint32_t last_stop_ms = start_ms;
    uint32_t last_odom_ms = start_ms;
    uint32_t frame = g_odom.frame_count;
    uint8_t stationary_samples = 0U;
    float previous_yaw = 0.0f;

    /* STM32 复位不会复位车端。保持停车，先收到连续两帧静止反馈再扫描。 */
    g_app_start.status = APP_START_WAIT_FEEDBACK;
    AIHMI_SetRouteMessage("WAIT STOP");
    Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, ODOM_FREQ_10HZ);
    while (HAL_GetTick() - start_ms < START_FEEDBACK_TIMEOUT_MS) {
        uint32_t now_ms = HAL_GetTick();
        DFCom_Poll();
        if (frame != g_odom.frame_count) {
            float yaw = g_odom.yaw_rad;
            float yaw_delta = yaw - previous_yaw;

            frame = g_odom.frame_count;
            last_odom_ms = now_ms;
            previous_yaw = yaw;
            if (yaw_delta > 3.14159265f) yaw_delta -= 6.28318531f;
            if (yaw_delta < -3.14159265f) yaw_delta += 6.28318531f;

            if (isfinite(yaw) && hypotf(g_odom.b_vel_x_mps, g_odom.b_vel_y_mps) <= 0.02f) {
                if (stationary_samples != 0U && fabsf(yaw_delta) <= 0.02f &&
                    DFQueue_Begin()) return true;
                stationary_samples = 1U;
            } else {
                stationary_samples = 0U;
            }
        }
        if (now_ms - last_stop_ms >= 250U) {
            DFQueue_Cancel();
            if (now_ms - last_odom_ms >= 400U) {
                Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, ODOM_FREQ_10HZ);
            }
            last_stop_ms = now_ms;
        }
        osDelay(5U);
    }
    return false;
}

static void MainTask_ReportMapFault(void)
{
    static char route_ack_error[20];
    switch (g_chassis_runtime.fault) {
    case CHASSIS_RUNTIME_FAULT_ODOM_LOST:           AIHMI_SetRouteMessage("E: ODOM"); break;
    case CHASSIS_RUNTIME_FAULT_QUEUE_CREATE:
        (void)snprintf(route_ack_error, sizeof(route_ack_error), "Q%u.%u %s",
                       (unsigned)g_path_follower.stage_index,
                       (unsigned)g_path_follower.edge_index,
                       DFQueue_PeerBusy() ? "BUSY" : "ACK");
        AIHMI_SetRouteMessage(route_ack_error);
        break;
    case CHASSIS_RUNTIME_FAULT_TASK_REJECTED:
        /* t8 宽度有限，显示阶段、命令和车端原始 notice，例如 A1 63/22。 */
        (void)snprintf(route_ack_error, sizeof(route_ack_error), "%c%u %02X/%02X",
                       (int)g_chassis_runtime.dcar_task_ack_phase,
                       (unsigned)g_path_follower.stage_index,
                       (unsigned)g_chassis_runtime.dcar_task_command,
                       (unsigned)g_chassis_runtime.dcar_task_notice);
        AIHMI_SetRouteMessage(route_ack_error);
        break;
    case CHASSIS_RUNTIME_FAULT_TASK_TIMEOUT:
        /* I入弯直线/L普通直线/S横移的剩余量用毫米，H为相应目标的剩余航向。 */
        if (g_chassis_runtime.dcar_task_command == CMD_ROT ||
            g_chassis_runtime.dcar_task_command == CMD_ARC) {
            (void)snprintf(route_ack_error, sizeof(route_ack_error), "T%u.%u %s",
                           (unsigned)g_path_follower.stage_index,
                           (unsigned)g_path_follower.edge_index,
                           g_chassis_runtime.dcar_task_command == CMD_ARC ? "ARC" : "ROT");
        } else {
            (void)snprintf(route_ack_error, sizeof(route_ack_error), "T%u.%u %c%u H%u",
                           (unsigned)g_path_follower.stage_index,
                           (unsigned)g_path_follower.edge_index,
                           g_chassis_runtime.dcar_task_ack_phase == 'I' ? 'I' :
                               (g_path_follower.status == PATH_FOLLOWER_SCAN_CLEARANCE_MOVING ? 'S' : 'L'),
                           (unsigned)fminf(g_chassis_runtime.nav.position_error_mm + 0.5f, 9999.0f),
                           (unsigned)fminf(fabsf(g_chassis_runtime.nav.heading_error_deg) + 0.5f, 180.0f));
        }
        AIHMI_SetRouteMessage(route_ack_error);
        break;
    case CHASSIS_RUNTIME_FAULT_SETTLE_TIMEOUT:      AIHMI_SetRouteMessage("E: SETTLE"); break;
    case CHASSIS_RUNTIME_FAULT_TARGET_NOT_REACHED:
        /* 显示第几段和距目标点的剩余毫米数，用于现场调点。 */
        (void)snprintf(route_ack_error, sizeof(route_ack_error), "P%u %umm",
                       (unsigned)g_path_follower.stage_index,
                       (unsigned)fminf(g_chassis_runtime.nav.position_error_mm + 0.5f, 9999.0f));
        AIHMI_SetRouteMessage(route_ack_error);
        break;
    default:                                      AIHMI_SetRouteMessage("E: PATH"); break;
    }
}

static void MainTask_RunMapTest(uint32_t run_started_ms)
{
    const PathPlan_StartProfile_t *profile = path_plan_get_start_profile();
    const path_plan_result_t *plan = RadarStartup_GetPath();
    uint32_t start_ms = HAL_GetTick();
    uint32_t subscribe_ms = start_ms;
    uint32_t previous_odom_frame = g_odom.frame_count;
    uint32_t previous_qr_frame;
    uint32_t feedback_wait_start_ms = 0U;
    uint32_t startup_ms;
    uint32_t qr_wait_started_ms = 0U;
    uint32_t qr_wait_ms = 0U;
    float edge_x_mm, edge_y_mm, scan_x_mm, scan_y_mm, scan_yaw_deg;
    bool direct_scan;
    bool resume_queue_confirmed = false;
    bool waiting_route_feedback = false;
    bool waiting_qr = false;
    uint16_t odom_rate_hz;

    /* 无论直行还是绕行，第 0 段最后一条边的终点都是扫码点。 */
    if (plan == NULL || plan->length[0] < 1 || plan->length[0] > PP_MAX_PATH_LEN ||
        !path_plan_route_edge_points(plan, 0, plan->edge_path[0][plan->length[0] - 1],
                                    &edge_x_mm, &edge_y_mm, &scan_x_mm, &scan_y_mm)) {
        AIHMI_SetRouteMessage("E: PLAN");
        g_app_start.fault = APP_START_FAULT_PLAN;
        return;
    }
    direct_scan = plan->length[0] == 1;
    /* 2区底边直行走边2。占用1或2号格时必须采用绕行，发现规划和掩码冲突就停车。 */
    if (direct_scan && plan->start_zone == PP_START_ZONE_2 &&
        (plan->edge_path[0][0] != -2 || (plan->occupied_grid_mask & ((1UL << 1) | (1UL << 2))) != 0U)) {
        AIHMI_SetRouteMessage("E: PLAN");
        g_app_start.fault = APP_START_FAULT_PLAN;
        return;
    }
    /* 圆弧切点以及直道衔接都等新位姿。保持50 Hz，减少等待下一帧的空档。 */
    odom_rate_hz = ODOM_FREQ_50HZ;
    /* 直行时沿实车摆放的 Y 轴前进，停车线仍取地图扫码点的 Y。 */
    scan_yaw_deg = MAP_TEST_ZONE2_YAW_DEG;
    if (direct_scan) scan_x_mm = profile->initial_x_mm;

    /* 扫描完成且车身静止后开始收里程计。要收到本次订阅的新帧，
     * 才能把车端的局部坐标和现场选中的停车点绑定。
     */
    g_app_start.status = APP_START_WAIT_FEEDBACK;
    AIHMI_SetRouteMessage("WAIT ODOM");
    DFCom_MoveSessionStart();
    Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, odom_rate_hz);
    while (g_odom.frame_count == previous_odom_frame) {
        uint32_t now = HAL_GetTick();
        if (now - start_ms >= START_FEEDBACK_TIMEOUT_MS) {
            g_app_start.fault = APP_START_FAULT_FEEDBACK_TIMEOUT;
            AIHMI_SetRouteMessage("E: ODOM");
            return;
        }
        if (now - subscribe_ms >= 1000U) {
            Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, odom_rate_hz);
            subscribe_ms = now;
        }
        DFCom_Poll();
        osDelay(5U);
    }

    /* 扫描结束后重新确认底盘回传与队列，避免失败时屏幕还显示等雷达。 */
    AIHMI_SetRouteMessage("CHECK CAR");
    if (!ChassisRuntime_Create()) {
        g_app_start.fault = APP_START_FAULT_CHASSIS;
        AIHMI_SetRouteMessage("E: CAR INIT");
        return;
    }
    if (!ChassisRuntime_CorrectPoseWithSequence(profile->initial_x_mm, profile->initial_y_mm,
                                                scan_yaw_deg,
                                                &g_app_start.pose_sequence)) {
        g_app_start.fault = APP_START_FAULT_POSE_QUEUE;
        AIHMI_SetRouteMessage("E: POSE");
        (void)ChassisRuntime_Stop();
        return;
    }
    previous_qr_frame = g_qr_valid_frame_count;
    startup_ms = HAL_GetTick() - run_started_ms;
    g_app_start.status = APP_START_RUNNING;
    PathFollower_SetArcExecutor(ChassisRuntime_GotoXYViaArc);
    /* 底盘跑图时用右侧靠近工位，回库沿用末段到达航向。 */
    PathFollower_SetDriveOnly(true);
    if (direct_scan) {
        uint32_t scan_sequence;

        /* 底部道路畅通，保留直行测试参数。到点停稳后直接进入扫码。 */
        AIHMI_SetRouteMessage("GO SCAN");
        if (!ChassisRuntime_DriveStraightTo(scan_x_mm, scan_y_mm, scan_yaw_deg,
                                            MAP_TEST_SCAN_SPEED_MPS, MAP_TEST_SCAN_DISTANCE_SCALE,
                                            &scan_sequence)) {
            g_app_start.fault = APP_START_FAULT_CHASSIS;
            AIHMI_SetRouteMessage("E: START");
            (void)ChassisRuntime_Stop();
            return;
        }
        while (g_chassis_runtime.completed_sequence != scan_sequence) {
            DFCom_Poll();
            ChassisRuntime_TaskStep();
            if (g_chassis_runtime.status == CHASSIS_RUNTIME_FAULT) {
                g_app_start.fault = APP_START_FAULT_CHASSIS;
                MainTask_ReportMapFault();
                return;
            }
            osDelay(10U);
        }
        subscribe_ms = HAL_GetTick();
        if (!PathFollower_StartAtScanner(plan, scan_x_mm, scan_y_mm, scan_yaw_deg)) {
            g_app_start.fault = APP_START_FAULT_FOLLOWER;
            AIHMI_SetRouteMessage("E: PATH");
            (void)ChassisRuntime_Stop();
            return;
        }
    } else {
        /* A* 选了绕行路。先保持实车摆放的航向移到安全点，随后按路径转向。 */
        AIHMI_SetRouteMessage("DETOUR");
        if (!PathFollower_StartWithExitYaw(plan, scan_yaw_deg)) {
            g_app_start.fault = APP_START_FAULT_FOLLOWER;
            AIHMI_SetRouteMessage("E: PATH");
            (void)ChassisRuntime_Stop();
            return;
        }
    }

    while (g_path_follower.status != PATH_FOLLOWER_DONE &&
           g_path_follower.status != PATH_FOLLOWER_FAULT) {
        DFCom_Poll();
        ChassisRuntime_TaskStep();
        if (g_chassis_runtime.status == CHASSIS_RUNTIME_FAULT) {
            g_app_start.fault = APP_START_FAULT_CHASSIS;
            break;
        }
        /* 已停稳但暂时没有有效位置时，先等回传恢复，再让路径层提交下一条动作。 */
        if (g_chassis_runtime.encoder_valid_mask == CHASSIS_NAV_ENCODER_ALL_VALID) {
            PathFollower_Process();
        }
        if (waiting_qr && g_qr_valid_frame_count != previous_qr_frame) {
            qr_wait_ms = HAL_GetTick() - qr_wait_started_ms;
            waiting_qr = false;
        }
        if (g_path_follower.status == PATH_FOLLOWER_WAIT_ACTION) {
            /* 第 0 段终点等 ADL625 解出有效任务码。其余工位短移停稳后直接离站。 */
            if (g_path_follower.completed_stage == 0U &&
                g_qr_valid_frame_count == previous_qr_frame) {
                if (!waiting_qr) {
                    qr_wait_started_ms = HAL_GetTick();
                    waiting_qr = true;
                }
                g_app_start.status = APP_START_WAIT_QR;
                AIHMI_SetRouteMessage("WAIT QR");
            } else if (g_path_follower.completed_stage == 0U &&
                       g_chassis_runtime.encoder_valid_mask != CHASSIS_NAV_ENCODER_ALL_VALID) {
                g_app_start.status = APP_START_QR_WAIT_ODOM;
                AIHMI_SetRouteMessage("WAIT ODOM");
            } else if (g_path_follower.completed_stage == 0U && !resume_queue_confirmed) {
                ChassisRuntime_QueueResult_t queue;
                /* 等码期间队列一直空闲。恢复前向车端重新核对队列及下个任务 ID，
                 * 避免用停车前的 ID 直接续发。下一轮先更新里程计再放行。
                 */
                AIHMI_SetRouteMessage("CHECK CAR");
                queue = ChassisRuntime_ReopenQueueStep();
                if (queue == CHASSIS_QUEUE_ERROR) {
                    AIHMI_SetRouteMessage("Q0 QR");
                    g_app_start.fault = APP_START_FAULT_CHASSIS;
                    (void)ChassisRuntime_Stop();
                    return;
                }
                resume_queue_confirmed = queue == CHASSIS_QUEUE_READY;
            } else {
                g_app_start.status = APP_START_RUNNING;
                AIHMI_SetRouteMessage(NULL);
                (void)PathFollower_Continue();
            }
        }
        /* 等码、工位离站、回库等待时也要处理里程计断流。
         * 路径跟随的回读计数在断流时不会增长，超时需用独立的系统时间。
         */
        if (g_chassis_runtime.encoder_valid_mask == CHASSIS_NAV_ENCODER_ALL_VALID) {
            waiting_route_feedback = false;
        } else {
            uint32_t now = HAL_GetTick();
            if (now - subscribe_ms >= 1000U) {
                Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS, odom_rate_hz);
                subscribe_ms = now;
            }
            if (g_app_start.status != APP_START_WAIT_QR) {
                if (!waiting_route_feedback) {
                    waiting_route_feedback = true;
                    feedback_wait_start_ms = now;
                } else if (now - feedback_wait_start_ms >= START_FEEDBACK_TIMEOUT_MS) {
                    g_app_start.fault = APP_START_FAULT_FEEDBACK_TIMEOUT;
                    AIHMI_SetRouteMessage("E: ODOM");
                    (void)ChassisRuntime_Stop();
                    return;
                }
            }
        }
        osDelay(10U);
    }

    (void)ChassisRuntime_Stop();
    if (g_path_follower.status == PATH_FOLLOWER_DONE) {
        uint32_t elapsed_ms = HAL_GetTick() - run_started_ms;
        unsigned peak_cm_s = (unsigned)(g_chassis_runtime.dcar_straight_peak_mm_s * 0.1f);
        size_t capacity = sizeof(s_map_timing_lines[0]);
        MainTask_FormatTiming(s_map_timing_lines[0], capacity, elapsed_ms <= 90000U ? "DONE" : "OVER", elapsed_ms);
        MainTask_FormatTiming(s_map_timing_lines[1], capacity, "START", startup_ms);
        MainTask_FormatTiming(s_map_timing_lines[2], capacity, "QR", qr_wait_ms);
        MainTask_FormatTiming(s_map_timing_lines[3], capacity, "LIN", g_chassis_runtime.dcar_linear_ms);
        MainTask_FormatTiming(s_map_timing_lines[4], capacity, "ARC", g_chassis_runtime.dcar_arc_ms);
        (void)snprintf(s_map_timing_lines[5], capacity, "V %u.%02um/s", peak_cm_s / 100U, peak_cm_s % 100U);
        s_map_timing_started_ms = HAL_GetTick();
        MainTask_ShowMapTiming();
        g_app_start.status = APP_START_DONE;
    } else {
        if (g_app_start.fault == APP_START_FAULT_NONE) {
            g_app_start.fault = APP_START_FAULT_FOLLOWER;
        }
        MainTask_ReportMapFault();
    }
}
#endif

#if !APP_HMI_TEST_ENABLED && !APP_DCAR_DEMO_ENABLED

/* 确认按键选区并建立该区在地图上的初始位姿。
 * DCar 通过状态接口报告就绪后，才提交位姿校正。等待期间用 osDelay 让出 CPU。
 * 校正命令入队后还要等待完成序号和位姿反馈，随后启动路径跟随。
 */
static uint8_t MainTask_PrepareStart(void)
{
    const PathPlan_StartProfile_t *profile;
    ChassisRuntime_State_t chassis;
    uint32_t wait_start;
    uint8_t zone;
    float yaw_error;

    g_app_start.fault = APP_START_FAULT_NONE;
    g_app_start.selected_zone = 0U;
    g_app_start.pose_sequence = 0U;
    zone = MainTask_WaitForStartZone();
    if (path_plan_select_start_zone(zone) == 0) {
        g_app_start.fault = APP_START_FAULT_BAD_ZONE;
        goto start_failed;
    }
    g_app_start.selected_zone = zone;
    profile = path_plan_get_start_profile();

    // 工创地图导航尚未对接 DCar。保留选区，等待导航适配完成。
    ChassisRuntime_GetState(&chassis);
    if (chassis.command_queue_ready == 0U) {
        g_app_start.status = APP_START_WAIT_DCAR;
        return 0U;
    }
    g_app_start.status = APP_START_WAIT_FEEDBACK;
    wait_start = HAL_GetTick();
    for (;;) {
        ChassisRuntime_GetState(&chassis);
        if (chassis.status == CHASSIS_RUNTIME_FAULT) {
            g_app_start.fault = APP_START_FAULT_CHASSIS;
            goto start_failed;
        }
        // 底盘反馈通过统一状态接口读取，选区的坐标和航向仍由原地图配置提供。
        if (chassis.nav_initialized != 0U &&
            isfinite(chassis.nav.pose.x_mm) && isfinite(chassis.nav.pose.y_mm) &&
            isfinite(chassis.nav.pose.yaw_deg) &&
            (chassis.status == CHASSIS_RUNTIME_IDLE ||
             chassis.status == CHASSIS_RUNTIME_DONE)) break;
        if (HAL_GetTick() - wait_start >= START_FEEDBACK_TIMEOUT_MS) {
            g_app_start.fault = APP_START_FAULT_FEEDBACK_TIMEOUT;
            goto start_failed;
        }
        osDelay(5U);
    }
    if (!ChassisRuntime_CorrectPoseWithSequence(profile->initial_x_mm,
                                                profile->initial_y_mm,
                                                profile->initial_yaw_deg,
                                                &g_app_start.pose_sequence)) {
        g_app_start.fault = APP_START_FAULT_POSE_QUEUE;
        goto start_failed;
    }
    g_app_start.status = APP_START_WAIT_POSE;
    wait_start = HAL_GetTick();
    for (;;) {
        ChassisRuntime_GetState(&chassis);
        if (chassis.status == CHASSIS_RUNTIME_FAULT) {
            g_app_start.fault = APP_START_FAULT_CHASSIS;
            goto start_failed;
        }
        yaw_error = chassis.nav.pose.yaw_deg - profile->initial_yaw_deg;
        if (isfinite(yaw_error)) {
            while (yaw_error > 180.0f) yaw_error -= 360.0f;
            while (yaw_error < -180.0f) yaw_error += 360.0f;
        }
        if (g_app_start.pose_sequence != 0U &&
            chassis.completed_sequence == g_app_start.pose_sequence &&
            (chassis.status == CHASSIS_RUNTIME_IDLE ||
             chassis.status == CHASSIS_RUNTIME_DONE) &&
            isfinite(chassis.nav.pose.x_mm) && isfinite(chassis.nav.pose.y_mm) &&
            isfinite(yaw_error) && fabsf(yaw_error) <= 1.0f &&
            hypotf(chassis.nav.pose.x_mm - profile->initial_x_mm,
                   chassis.nav.pose.y_mm - profile->initial_y_mm) <= 2.0f) return 1U;
        if (HAL_GetTick() - wait_start >= START_POSE_TIMEOUT_MS) {
            g_app_start.fault = APP_START_FAULT_POSE_TIMEOUT;
            goto start_failed;
        }
        osDelay(5U);
    }

start_failed:
    g_app_start.status = APP_START_ERROR;
    (void)ChassisRuntime_Stop();
    return 0U;
}

/*
 * 工位右侧对接姿态的临时观察时间。
 * 正式运行设为0；需要观察对接方向时可临时改为1000毫秒。
 * 动作本身的完成状态决定何时继续路径。
 */
/* 正式动作已接入，取消旧的工位对接后额外1秒观察等待。 */
#define STAGE_DOCK_TEST_HOLD_MS 0U

/*
 * 六次工位动作各自的执行顺序，下标与completed_stage相同。
 * 每行依次是a、b、c；修改某行只影响那一次到站，不影响另一圈。
 * 原料行是颜色编号1~6：第一圈来自A1/B1/C1，第二圈来自A3/B3/C3。
 * 第一圈加工/暂存用A2/B2/C2；第二圈加工仍用A4/B4/C4。
 * 第二圈暂存按第1/2/3组扫码计算同色目标，不使用第4组加工顺序。
 * 原料按抓取先后存入槽1/2/3；加工、暂存参数a/b/c分别指定这三个槽
 * 应去的圆环位置。例：原料6/2/4、圆环3/1/2，则槽1颜色6放圆环3，
 * 槽2颜色2放圆环1，槽3颜色4放圆环2；加工取回时仍回到原槽。
 * 表在实际扫码或手动任务加载后生成，不再混用A1/A2/A3，也不把颜色号当槽号。
 */
static uint8_t s_stage_action_order[PP_MAX_STAGES][3] = {
    {0U, 0U, 0U}, /* 0：扫码，无机构顺序。 */
    {0U, 0U, 0U}, /* 1：第一圈原料，扫码第1组，颜色1~6。 */
    {0U, 0U, 0U}, /* 2：第一圈加工，扫码第2组，圆环1~3。 */
    {0U, 0U, 0U}, /* 3：第一圈暂存，扫码第2组，圆环1~3。 */
    {0U, 0U, 0U}, /* 4：第二圈原料，扫码第3组，颜色1~6。 */
    {0U, 0U, 0U}, /* 5：第二圈加工，扫码第4组，圆环1~3。 */
    {0U, 0U, 0U}, /* 6：第二圈暂存，同色匹配的目标圆环，第二层叠放。 */
    {0U, 0U, 0U}  /* 7：最终停车，无机构顺序。 */
};

/**
  * @brief  执行每个任务段终点对应的扫码、视觉定位和机构动作。
  * @param  completed_stage 已完成的任务段编号，范围0~7。
  * @retval 1=本阶段动作完成，可以继续；0=动作仍在进行，保持停车等待。
  * @note
  *   1. 阻塞式函数：在对应case中直接调用，函数返回后保持return 1U。
  *   2. 非阻塞式函数：每次推进一步，未完成返回0U，完成后返回1U。
  *   3. 视觉得到绝对位姿后可调用：
  *        ChassisRuntime_CorrectPose(x_mm, y_mm, yaw_deg);
  *      该接口用于更新路径跟随使用的地图坐标。
  *   4. 等待外设时使用 osDelay，让扫码、视觉和底盘通信继续得到调度。
  *   5. 工位动作启用后，返回 1U 前需收回机构。路径状态机随后保持
  *      工位航向低速回到离站安全点，再转向下一段。
  */
static uint8_t MainTask_RunStageAction(uint8_t completed_stage)
{
  uint8_t *order;
  uint8_t max_id;
  /* 原料抓取在现有调试流程中处于停用状态。恢复下方动作时，
   * 每圈各记录一次尝试和结果，失败后保持停车，避免连续抓取。
   */
//  static uint8_t raw_attempted[2];
//  static uint8_t raw_done[2];

  if (completed_stage >= PP_MAX_STAGES) return 0U;
  order = s_stage_action_order[completed_stage];
  max_id = (completed_stage == 1U || completed_stage == 4U) ? 6U : 3U;

  /* 避免无效编号导致原料忙等待永不退出，或抓放函数不执行却放行路径。 */
  if (completed_stage >= 1U && completed_stage <= 6U &&
      (order[0] < 1U || order[0] > max_id ||
       order[1] < 1U || order[1] > max_id ||
       order[2] < 1U || order[2] > max_id ||
       order[0] == order[1] || order[0] == order[2] || order[1] == order[2]))
  {
    return 0U; /* 顺序配置错误：保持WAIT_ACTION，不执行机构或继续路径。 */
  }

#if STAGE_DOCK_TEST_HOLD_MS > 0U
  static uint8_t hold_stage = 0xFFU;
  static uint32_t hold_start_ms = 0U;

  /* 阶段1~6都是原料/加工/暂存工位，先非阻塞保持对接姿态供观察。 */
  if (completed_stage >= 1U && completed_stage <= 6U &&
      STAGE_DOCK_TEST_HOLD_MS != 0U)
  {
    if (hold_stage != completed_stage)
    {
      hold_stage = completed_stage;
      hold_start_ms = HAL_GetTick();
      return 0U;
    }

    if ((uint32_t)(HAL_GetTick() - hold_start_ms) <
        STAGE_DOCK_TEST_HOLD_MS)
    {
      return 0U;
    }

    hold_stage = 0xFFU;
  }
#endif

  switch (completed_stage)
  {
    case 0U:
      /* 扫码区域：车身左侧朝向二维码板，底盘已经停车。 */
      if (g_storage_stack.fault != STORAGE_STACK_FAULT_NONE) return 0U;
//      raw_attempted[0] = raw_attempted[1] = 0U;
//      raw_done[0] = raw_done[1] = 0U;
#if APP_MANUAL_TASK_ENABLED
      /* 手动测试：不调用扫码等待；同样解码成A1~C4，复用后续流程。
       * 不改扫码接收标志E和中断接收缓冲，避免与实际接收互相覆盖。
       */
      openmv_shun_xu1 = APP_MANUAL_TASK_GROUP1;
      openmv_shun_xu2 = APP_MANUAL_TASK_GROUP2;
      openmv_shun_xu3 = APP_MANUAL_TASK_GROUP3;
      openmv_shun_xu4 = APP_MANUAL_TASK_GROUP4;
      if (!ShunXu_Decode(openmv_shun_xu1, 6U, &A1, &B1, &C1) ||
          !ShunXu_Decode(openmv_shun_xu2, 3U, &A2, &B2, &C2) ||
          !ShunXu_Decode(openmv_shun_xu3, 6U, &A3, &B3, &C3) ||
          !ShunXu_Decode(openmv_shun_xu4, 3U, &A4, &B4, &C4)) {
        g_storage_stack.fault = STORAGE_STACK_FAULT_BAD_SCAN;
        return 0U; /* 手动编号非法时保持停车，不能盲目执行机构。 */
      }
#else
      QRcode_print_1();
#endif
      /* 第一圈：第1组颜色取料，第2组圆环加工/暂存。 */
      s_stage_action_order[1][0] = A1;
      s_stage_action_order[1][1] = B1;
      s_stage_action_order[1][2] = C1;
      s_stage_action_order[2][0] = A2;
      s_stage_action_order[2][1] = B2;
      s_stage_action_order[2][2] = C2;
      s_stage_action_order[3][0] = A2;
      s_stage_action_order[3][1] = B2;
      s_stage_action_order[3][2] = C2;

      /* 第二圈：第3组颜色取料，第4组只用于加工区。 */
      s_stage_action_order[4][0] = A3;
      s_stage_action_order[4][1] = B3;
      s_stage_action_order[4][2] = C3;
      s_stage_action_order[5][0] = A4;
      s_stage_action_order[5][1] = B4;
      s_stage_action_order[5][2] = C4;
      /* 根据扫码快照保存第一层圆环颜色，并生成第二圈同色码垛目标。
       * 两圈颜色不同/编号非法时保持停车，Watch查看g_storage_stack.fault。
       */
      if (!StorageStack_Configure(s_stage_action_order[1],
                                   s_stage_action_order[3],
                                   s_stage_action_order[4])) return 0U;
      s_stage_action_order[6][0] = g_storage_stack.target_ring[0];
      s_stage_action_order[6][1] = g_storage_stack.target_ring[1];
      s_stage_action_order[6][2] = g_storage_stack.target_ring[2];
      return 1U;
    case 1U:
      /* 第一圈原料：第1组颜色，action.c完成排列识别、定位、左中右抓取、
       * 最后收臂。启用抓取后，失败时保持 WAIT_ACTION，避免放行路径或重复抓取。
       */
//      if (raw_attempted[0] != 0U) return raw_done[0];
//      raw_attempted[0] = 1U;
//      raw_done[0] = RawGrab_Run(order[0], order[1], order[2]);
//      return raw_done[0];
return 1U;
    case 4U:
      /* 第二圈原料：第3组颜色；直接调用同一流程，完成标志仍与第一圈独立。 */
//      if (raw_attempted[1] != 0U) return raw_done[1];
//      raw_attempted[1] = 1U;
//      raw_done[1] = RawGrab_Run(order[0], order[1], order[2]);
//      return raw_done[1];
return 1U;
    case 2U:
      /* 第一圈加工：保持原视觉模式、定位坐标及+90度工位航向。 */
//		  Maixcam_setmode(2U);
//			ser_set(-70,1000);
//	    osDelay(700);
//		  VisualPosition_Run(149U, 96U, 90.0f, 1U, 8000U);  //加工区定位点
//      Processing_First(order[0], order[1], order[2]);
//			ser_set(-145,1000);
//	    osDelay(700);
      return 1U;
		
    case 5U:
      /* 第二圈加工：定位与第一圈相同，动作顺序和入口独立。 */
//      Maixcam_setmode(2U);
//      ser_set(-70, 1000);
//      osDelay(700U);
//     VisualPosition_Run(149U, 96U, 90.0f, 1U, 8000U);  //加工区定位点
//      Processing_Second(order[0], order[1], order[2]);
//      /* 必须收回机构后返回1，之后路径状态机才允许离站。 */
//      ser_set(-145, 1000);
//      osDelay(700U);
      return 1U;

    case 3U:
      /* 第一圈暂存：原圆环模式和定位坐标不变，按第2组放第一层。
       * 定位失败不抓放、不放行；成功后记录first_layer_done。
       */
//      return StorageStack_RunFirst() ? 1U : 0U;
return 1U;
    case 6U:
      /* 第二圈暂存：识别ring_color[2]对应物料，只定位成功才同色叠放。
       * 定位仍为(78,93,0度,1像素,8000ms)，失败锁存故障，禁止盲码垛。
       */
//      return StorageStack_RunSecond() ? 1U : 0U;
return 1U;
    case 7U:
      /* TODO 用户代码：已经返回启停区1。
       * 可在这里执行比赛结束提示、蜂鸣器或最终停车动作。
       */
      return 1U;

    default:
      /* 非法阶段不放行，车辆保持停车，便于调试发现问题。 */
      return 0U;
  }
}

#endif /* 工创主流程 */
#endif /* !ARM_USE_DCAR_VISION */
/* USER CODE END Application */
