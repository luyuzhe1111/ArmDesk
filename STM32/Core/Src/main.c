/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_config.h"
#include "bsp_usart.h"
#include "Emm_V5.h"
#include "user_uart.h"
#include "actionInit.h"
#include "maixcam.h"
#include "QR_code.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */   
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED
  /* 视觉模式仅启动抓取任务用到的外设，DCar 收发需要运行中的调度器。 */
#if ARM_USE_DCAR_VISION
  MX_DMA_Init();
  MX_USART6_UART_Init();  /* DCar PC6/PC7, 460800 */
  MX_UART5_Init();        /* ArmDesk on the radar connector, PC12/PD2 */
  MX_TIM2_Init();
#endif
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* PC9 保持 TIM3_CH4，启动 PWM 的时机由 Arm_Grab 决定。 */
  MX_TIM3_Init();
#if ARM_USE_DCAR_VISION
  MX_FREERTOS_Init();
  osKernelStart();
  Error_Handler();
#else
  /* 固定抓放兼容原逐字节接收。 */
  if (HAL_UART_Receive_IT(&huart1, &RXbuf1, 1U) != HAL_OK)
  {
    Error_Handler();
  }
  Maixcam_setmode(1U);
  ArmBootGrab_Run();
#endif
#else
#if APP_DCAR_DEMO_ENABLED
  /* 跑车例程使用 USART6（PC6/PC7）和 DMA2。先使能 DMA2 时钟再配置 USART6。
   * TIM2 提供协议超时计时，循环 DMA 接收由底盘任务在调度启动后开启。
   * 扫码屏同时启用时，也只初始化一次这些底盘外设。
   */
  MX_DMA_Init();
  MX_USART6_UART_Init();
  MX_TIM2_Init();
#if APP_RADAR_ENABLED
  /* 底盘联调固定从 2 区起步。UART5 的收发使用前面已使能的 DMA1。 */
  MX_UART5_Init();
#endif
#endif

#if APP_HMI_TEST_ENABLED
  /* USART1 的 PA9 给 TJC 串口屏发显示指令。 */
  MX_USART1_UART_Init();
#endif

#if APP_HMI_TEST_ENABLED || (APP_DCAR_DEMO_ENABLED && APP_DCAR_MAP_TEST_ENABLED)
  /* USART2 的 PD6 收 ADL625 文本。跑图时即使关掉显示也需要实际扫码。
   * 这里只挂接 USART2 接收，MaixCam 保持关闭。
   */
  MX_USART2_UART_Init();
  if (HAL_UART_Receive_IT(&huart2, &RXbuf2, 1U) != HAL_OK)
  {
    Error_Handler();
  }
#elif !APP_DCAR_DEMO_ENABLED
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM4_Init();
  MX_UART4_Init();
#if APP_RADAR_ENABLED
  MX_UART5_Init();
#endif
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  /* USART6 的 DCar 循环 DMA 在 FreeRTOS 主任务启动后开启。 */
	
	//基本配置初始化
	uart_init_User();
	User_Uart_Init(&huart4);           // 物料转盘 ID 1、雷达转盘 ID 2
  /* USART3 上仅有机械臂三个步进轴。广播停止后再下发已标定的初始位置。 */
  Emm_V5_Stop_Now(0U, false);
	action_Init();                    // 初始化夹爪、转盘、机械臂和相机

#endif /* 模块联调模式选择 */

  /* USER CODE BEGIN 2 */
  /* 上电机械臂三轴自检：地址1升降、地址2伸缩、地址3旋转各往返一次。
   * 只在 APP_ARM_BOOT_TEST_ENABLED 为 1 时真正动作，架空确认后改回 0。
   * 必须在 osKernelStart 之前调用，函数内部只用 HAL_Delay。
   */
  ArmBootTest_Run();
  /* USER CODE END 2 */

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
#endif /* 独立抓取 / 原启动流程 */
  /* 动作成功或出错后均停留，防止重复执行相对位移。 */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED
    __WFI();
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
#if APP_ARM_BOOT_TEST_ENABLED && ARM_BOOT_GRAB_ENABLED
  if (htim->Instance == TIM6)
  {
    ArmPwmServo_Tick1ms();
  }
#endif
  /* TIM6 仍提供 HAL 时基。TIM2 独立计数，只供 DCar 通信与联调使用。 */
  if (htim->Instance == TIM2)
  {
    DCarTimer_OnPeriodElapsed();
  }

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
