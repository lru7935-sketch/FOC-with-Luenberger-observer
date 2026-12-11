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
#include "comp.h"
#include "cordic.h"
#include "dac.h"
#include "dma.h"
#include "hrtim.h"
#include "i2c.h"
#include "opamp.h"
#include "rgb.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mc_ctrl.h"
#include "mc_basic.h"
#include "usb.h"
#include "jf.h"
#include "drv8334.h"

extern Motor_Typedef FOC_Motor;
extern volatile float PARA_R_raw, PARA_L_raw;
#include <stdio.h>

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
  MX_ADC1_Init();
  MX_HRTIM1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_I2C1_Init();
  MX_USB_Device_Init();
  MX_CORDIC_Init();
  MX_ADC5_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_OPAMP5_Init();
  MX_SPI2_Init();
  MX_COMP3_Init();
  MX_DAC1_Init();
  MX_TIM17_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  RGB_Init();
  
  MC_Init();

  USB_Rx_Init(MC_Set_Speed);   /* USB 收到数值后直接送给速度给定 */

  RGB_Set_Green(10);

  /* USER CODE END 2 */

  /* PARAM 打印状态（发指令前暂停 JF，否则二进制流会把文本冲掉） */
  static uint8_t  P_Done = 0U;
  static uint32_t P_Ms   = 0U;

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

  MC_FindZero_Task();
  USB_Rx_Task();

  /* ---- 参数辨识结果：发指令前一直每秒打一次；raw = 未校验的原始值 ---- */
  if (P_Done == 0U)
  {
    float vf_s0, cl_s0; uint8_t ol0;
    MC_Get_Debug(&vf_s0, &cl_s0, &ol0);

    if ((vf_s0 > 0.5f) || (cl_s0 > 0.5f))
    {
      P_Done = 1U;                         /* 已经开始跑，停止打印、恢复波形 */
    }
    else if ((HAL_GetTick() - P_Ms) >= 1000U)
    {
      /* (x > lo && x < hi) 对 NaN 恒为假 → 输出 -1 */
      const int rr = (PARA_R_raw > 0.0f && PARA_R_raw < 1.0e4f) ? (int)(PARA_R_raw * 1000.0f) : -1;
      const int rl = (PARA_L_raw > 0.0f && PARA_L_raw < 1.0e0f) ? (int)(PARA_L_raw * 1.0e9f)  : -1;
      const int ur = (FOC_Motor.R  > 0.0f && FOC_Motor.R  < 1.0e4f) ? (int)(FOC_Motor.R  * 1000.0f) : -1;
      const int ul = (FOC_Motor.Ld > 0.0f && FOC_Motor.Ld < 1.0e0f) ? (int)(FOC_Motor.Ld * 1.0e9f)  : -1;

      P_Ms = HAL_GetTick();

      printf("PARAM raw R=%dmohm L=%dnH | used R=%d L=%d\r\n", rr, rl, ur, ul);
      USB_Printf_Flush(0);
    }
  }

  /* ================= 故障监控 =================
     nFAULT 一拉低：停掉 JustFloat 遥测（否则二进制帧会把故障文本冲掉），
     只输出故障码，并且每秒重发一次，防止错过。                        */
  static bool     Fault_Hold = false;
  static uint32_t Fault_Ms   = 0U;

  if (DRV_IsFaultPin())
  {
    if (!Fault_Hold)
    {
      Fault_Hold = true;
      Fault_Ms   = 0U;                  /* 0 → 立即打印 */
    }

    if ((HAL_GetTick() - Fault_Ms) >= 100U)   /* 10 Hz，跳闸后的状态变化也能看到 */
    {
      uint16_t st1 = 0U, st2 = 0U, st3 = 0U;

      Fault_Ms = HAL_GetTick();

      (void)DRV_ReadReg(0x00U, &st1);   /* IC_STAT1: OV/VDS/VGS/SNS_OCP/WARN/FAULT */
      (void)DRV_ReadReg(0x01U, &st2);   /* IC_STAT2: SNS_OCP_A/B/C, VDS_xx        */
      (void)DRV_ReadReg(0x02U, &st3);   /* IC_STAT3: VGS_xx                      */

      printf("FAULT st1=%04X st2=%04X st3=%04X\n", st1, st2, st3);
      USB_Printf_Flush(0);
    }
  }
  else
  {
    Fault_Hold = false;                 /* 故障释放后恢复遥测 */
  }

  if ((!Fault_Hold) && (P_Done != 0U))   /* 故障中 / 参数打印中都不发波形 */
  {
    float ia,ib,ic;
    MC_Get_Current(&ia, &ib, &ic);
    float vbus = MC_Get_Vbus();

    float vf_speed, cl_speed; uint8_t open_loop;
    MC_Get_Debug(&vf_speed, &cl_speed, &open_loop);
    /* ch4 = 开环给定速度(rps，闭环后停止变化)，ch5 = PLL 估计速度(rps) */
    JF_Push(ia, ib, ic, vbus, vf_speed, cl_speed);
    (void)open_loop;
    JF_Task();
  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV5;
  RCC_OscInitStruct.PLL.PLLN = 68;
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
