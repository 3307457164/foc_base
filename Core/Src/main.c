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
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vofa.h"
#include "motor_driver.h"
#include "encoder.h"
#include "current_sense.h"
#include "lcd.h"

#include "fault.h"
#include "cmd.h"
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_ADC2_Init();
  MX_USART3_UART_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */
  g_foc.mode = FOC_MODE_STOP;
  g_foc.id_target = 0.0f;    
  g_foc.iq_target = 0.0f;    
  g_foc.rpm_target = 0.0f;    
  pid_init(&g_pid_id,PID_KP_ID,PID_KI_ID,0,CURRENT_LOOP_TS,PID_OUT_MIN_CURRENT,PID_OUT_MAX_CURRENT);
  pid_init(&g_pid_iq,PID_KP_IQ,PID_KI_IQ,0,CURRENT_LOOP_TS,PID_OUT_MIN_CURRENT,PID_OUT_MAX_CURRENT);
  pid_init(&g_pid_speed,PID_KP_SPEED,PID_KI_SPEED,0,SPEED_LOOP_TS,PID_OUT_MIN_SPEED,PID_OUT_MAX_SPEED);
  pid_init(&g_pid_pos,PID_KP_POS,PID_KI_POS,0,SPEED_LOOP_TS,PID_OUT_MIN_POS,PID_OUT_MAX_POS);
  profile_init(&g_profile,PROFILE_VMAX_RPM  * TWO_PI / 60.0f,PROFILE_AMAX_RPM_S * TWO_PI / 60.0f);
	emf_obs_init(&g_emf_obs);          /* 观测器：清零内部状态 */
  pll_init(&g_pll);
  hfi_init(&g_hfi); 
  current_sense_init(&g_current,&hadc2);
  fault_init();
  encoder_init(&g_kth7823,&htim3,ENCODER_CPR,MOTOR_POLE_PAIRS);
	lcd_init();
	lcd_clear(BLACK);
  motor_driver_init();
  cmd_init();
    /* ① 等母线正常：TIM1 还在跑，CH4→TRGO 照样触发 ADC，手动取一次就有真母线 */
  current_sense_update(&g_current);   /* 先读一次，冲掉 init 里写的假 12.0 */
  while (!fault_can_enable())
  {
      current_sense_update(&g_current);
      HAL_Delay(100);
  }
  current_sense_calibrate(&g_current);
    /* ② 一次性对齐：中断没开，整条 FOC 链由它自己算自己写 */
  motor_driver_enable();
  if (foc_align_rotor())
  { 
    printf("Align OK\r\n");
  } 
  else printf("Align Failed\r\n");
  motor_driver_disable();     /* 撤力+关功率级*/
  HAL_Delay(200);
  if (fault_is_active())
  {
    g_foc.mode = FOC_MODE_STOP;
    printf("Encoder Speed Mode Blocked\r\n");
  }
  else
  {
    g_foc.mode = FOC_MODE_STOP;
    g_foc.src = g_use_encoder ? SRC_ENCODER : SRC_EMF_OBS;
    printf("Encoder Speed Mode Ready\r\n");
  }

    /* ===== HFI 台架验证入口：验证完把 HFI_BENCH_TEST 改回 0 ===== */
  #define HFI_BENCH_TEST  1

  #if HFI_BENCH_TEST
    g_foc.mode       = FOC_MODE_CURRENT;   /* CURRENT 模式：给定由命令层写，mode_step 不碰 */
    g_foc.src        = SRC_HFI;            /* 角度改由 HFI 提供 */
    g_foc.id_target  = 0.0f;               /* 注入期必须为 0，否则直流会被低通漏进 err */
    g_foc.iq_target  = 0.0f;
    g_foc.rpm_target = 0.0f;
    g_foc.rpm_ramp   = 0.0f;
    pid_reset(&g_pid_id);
    pid_reset(&g_pid_iq);
    motor_driver_enable();                 /* 对齐后是 disable 的，这里重新开 */
    printf("HFI test: %.2fV @ %.0fHz, Ld=%.1fuH Lq=%.1fuH\r\n",
          HFI_VOLT, HFI_FREQ_HZ, MOTOR_LD*1e6f, MOTOR_LQ*1e6f);
  #endif
  HAL_TIM_Base_Start_IT(&htim6);
	lcd_show_string(0, 0, "HPW_FOC Running", WHITE, BLACK, FONT_8X16);
  printf("Init Succes\r\n");
  printf("HPW_Foc Running\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Vofa_Send_Task();
    cmd_task();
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
