/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "dma.h"
#include "fdcan.h"
#include "iwdg.h"
#include "memorymap.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_dwt.h"
#include "BMI088.h"
#include "ekf_ahrs.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "RC_ctrl.h"
#include "string.h"
#include "RMmotor.h"
#include "LKmotor.h"
#include "shoot_task.h"
#include "cmd_task.h"
#include "gimbal_task.h"
#include "chassis_data.h"
#include "refereeVTM.h"
#include "serialplot.h"
#include "minipc_protocol.h"
#include "chassis_data_2.h"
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
uint32_t main_count = 0;
uint32_t main_dwt_count = 0;
float wasteT = 0; //单位秒s
INS_t ins = {0};
uint8_t motors_shut[6] = {0};
// uint8_t robot_type = 1; // siu gimbal
// uint8_t robot_type = 2; // qin gimbal
uint8_t robot_type = 3; // sao gimbal
RC_ctrl_t rc_ctrl;
src_t src = {0}; // rc data package to chassis
M3508motor_t frc[2];
M2006motor_t trigger;
MG4010motor_t pitch_motor;
MG4010motor_t yaw_motor;
to_chassis_t to_chs;
from_chassis_t from_chs;
refereeVTM_t rf_vtm;
extern minipc_t minipc;
GM6020motor_t yaw_motor_6020;
to_chassis_2_t to_chs_2;
from_chassis_2_t from_chs_2;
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
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_SPI6_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_SPI2_Init();
  MX_TIM3_Init();
  MX_UART5_Init();
  MX_USB_DEVICE_Init();
  MX_USART1_UART_Init();
  MX_UART7_Init();
  MX_USART10_UART_Init();
  MX_IWDG1_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init(480);
  bsp_can_init();
  BMI088_2_init();
  while (1)
  {
    if (bmi088_2_accel_ok == 1)
    {
      BMI088_2_read((ins.imu.gyro), (ins.imu.accel), &(ins.imu.temperature));
      INS_init(&ins);
      break;
    }
  }
  bsp_uart_init();
  // device init
  rc_ctrl_init(&rc_ctrl, 0.3, 1);
  if (robot_type != 3)
  {
    M3508_init(&frc[0], 1, 1, 0.01, 2);
    M3508_init(&frc[1], 3, 1, 0.01, 3);
  }
  else
  {
    M3508_init(&frc[0], 2, 1, 0.01, 2);
    M3508_init(&frc[1], 1, 1, 0.01, 3);
  }
  M2006_init(&trigger, 6, 1, 0.01, 4);
  if (robot_type == 3)
    GM6020_init(&yaw_motor_6020, 1, 0, 0.01, 5);
  else
    MG4010_init(&yaw_motor, &hfdcan3, 2, 2.17, 0.01, 5);
  MG4010_init(&pitch_motor, &hfdcan2, 1, 0, 0.01, 6);
  from_chassis_init(&from_chs, 0.1, 7);
  refereeVTM_init(&rf_vtm, 0.3, 8);
  if (robot_type == 2)
  {
    //
    ins.alg_var.wx_bais = 0.005;
    ins.alg_var.wy_bais = 0.002;
    ins.alg_var.wz_bais = 0.00025;
  }
  if (robot_type == 1)
  {
    ins.alg_var.wx_bais = -0.0003;
    ins.alg_var.wy_bais = -0.0008;
    ins.alg_var.wz_bais = 0.001;
  }
  if (robot_type == 3)
  {
    ins.alg_var.wx_bais = 0;
    ins.alg_var.wy_bais = 0;
    ins.alg_var.wz_bais = 0.001;
  }
  if (robot_type == 3)
  {
    // HAL_IWDG_Init(&hiwdg1);
    from_chassis_2_init(&from_chs_2, 0.1, 9);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  { // 1000HZ循环
    DWT_GetDeltaT(&main_dwt_count);
    /*tasks begin*/
    HAL_IWDG_Refresh(&hiwdg1);
    //摩擦轮开启，加大测量噪声矩阵
    if (sh_ref.is_frc_on)
    {
      ins.alg_var.R[2 + 0] = 1000000;
      ins.alg_var.R[2 + 4] = 1000000;
      ins.alg_var.R[2 + 8] = 1000000;
    }
    else
    {
      ins.alg_var.R[2 + 0] = 1000;
      ins.alg_var.R[2 + 4] = 1000;
      ins.alg_var.R[2 + 8] = 1000;
    }
    BMI088_2_read((ins.imu.gyro), (ins.imu.accel), &(ins.imu.temperature));
    INS_upgrade(&ins);
    rc_ctrl_refresh(&rc_ctrl);
    refereeVTM_refresh(&rf_vtm);
    if (main_count % 1 == 0)
    {
      if (rc_ctrl.cm.state == DEVICE_OK)
      {
        if (rc_ctrl.cm.no_data_time <= 0.001)
        {
          rc_to_src(&rc_ctrl, &src);
          uint8_t temp_tx_data[4] = {0};
          memcpy(temp_tx_data, &src, sizeof(src_t));
          can_send_data(&hfdcan3, 0x178, (uint8_t *)(&src), 4);
        }
      }
      else if (rf_vtm.cm.state == DEVICE_OK)
      {
        if (rf_vtm.cm.no_data_time <= 0.001)
        {
          vtm_to_src(&rf_vtm, &src);
          uint8_t temp_tx_data[4] = {0};
          memcpy(temp_tx_data, &src, sizeof(src_t));
          can_send_data(&hfdcan3, 0x178, (uint8_t *)(&src), 4);
        }
      }
    }
    if (main_count % 5 == 0)
    {
      if (robot_type == 2)
      {
        if (sh_ref.is_frc_on && frc[0].m.cm.state == DEVICE_OK && frc[1].m.cm.state == DEVICE_OK && motors_shut[5] == 0)
          to_chs.frc_vel = sh_ref.para.frc_vel;
        else
          to_chs.frc_vel = 0;
        to_chs.pitch = ins.ahrs.euler[1];
        to_chs.is_tracking = minipc.minipc2mcu.is_tracking;
      }
      if (robot_type == 1)
      {
        if (sh_ref.is_frc_on && frc[0].m.cm.state == DEVICE_OK && frc[1].m.cm.state == DEVICE_OK && motors_shut[5] == 0)
          to_chs.frc_vel = sh_ref.para.frc_vel;
        else
          to_chs.frc_vel = 0;
        to_chs.pitch = ins.ahrs.euler[2];
        to_chs.is_tracking = minipc.minipc2mcu.is_tracking;
      }
      if (robot_type == 3)
      {
        if (sh_ref.is_frc_on && frc[0].m.cm.state == DEVICE_OK && frc[1].m.cm.state == DEVICE_OK && motors_shut[5] == 0)
          to_chs.frc_vel = sh_ref.para.frc_vel;
        else
          to_chs.frc_vel = 0;
        to_chs.pitch = ins.ahrs.euler[2];
        to_chs.is_tracking = minipc.minipc2mcu.is_tracking;
      }
      uint8_t temp_tx_data[8] = {0};
      memcpy(temp_tx_data, &to_chs, 8);
      can_send_data(&hfdcan3, 0x278, temp_tx_data, 8);
    }
    if (main_count % 5 == 1)
    {
      if (robot_type == 3)
      {
        if (rc_ctrl.cm.state == DEVICE_OK)
        {
          to_chs_2.ch2 = rc_ctrl.rc.ch[2];
          to_chs_2.ch3 = rc_ctrl.rc.ch[3];
          to_chs_2.ch4 = rc_ctrl.rc.ch[4];
          to_chs_2.yaw1000 = ins.ahrs.euler[0] * 1000;
          uint8_t temp_tx_data[8] = {0};
          memcpy(temp_tx_data, &to_chs_2, 8);
          can_send_data(&hfdcan3, 0x288, temp_tx_data, 8);
        }
      }
    }
    from_chassis_refresh(&from_chs);
    if (robot_type == 3)
      from_chassis_2_refresh(&from_chs_2);
    get_cmd();
    ShootTask();
    GimbalTask();
    // motor refresh
    M3508_cmd_upgrade(&frc[0], sh_out.frc_out[0]);
    M3508_cmd_upgrade(&frc[1], sh_out.frc_out[1]);
    M2006_cmd_upgrade(&trigger, sh_out.trigger_out);
    yaw_motor.m.cmd.tor_set = gmb_out.yaw_out;
    yaw_motor_6020.m.cmd.cmd_signal = gmb_out.yaw_out;
    pitch_motor.m.cmd.tor_set = gmb_out.pitch_out;
    if (motors_shut[0] == 1)
      frc[0].m.cmd.cmd_signal = 0;
    if (motors_shut[1] == 1)
      frc[1].m.cmd.cmd_signal = 0;
    if (motors_shut[2] == 1)
      trigger.m.cmd.cmd_signal = 0;
    if (motors_shut[3] == 1)
    {
      yaw_motor.m.cmd.tor_set = 0;
      yaw_motor_6020.m.cmd.cmd_signal = 0;
    }
    if (motors_shut[4] == 1)
      pitch_motor.m.cmd.tor_set = 0;
    if (motors_shut[5] == 1)
    {
      frc[0].m.cmd.cmd_signal = 0;
      frc[1].m.cmd.cmd_signal = 0;
      trigger.m.cmd.cmd_signal = 0;
      yaw_motor.m.cmd.tor_set = 0;
      yaw_motor_6020.m.cmd.cmd_signal = 0;
      pitch_motor.m.cmd.tor_set = 0;
    }
    GM6020_cmd_upgrade(&yaw_motor_6020, yaw_motor_6020.m.cmd.cmd_signal);
    RMmotor_send_1to4(0x1ff, &hfdcan3, yaw_motor_6020.m.cmd.cmd_signal, trigger.m.cmd.cmd_signal, 0, 0);
    if (robot_type != 3)
      RMmotor_send_1to4(0x200, &hfdcan1, frc[0].m.cmd.cmd_signal, 0, frc[1].m.cmd.cmd_signal, 0);
    else
      RMmotor_send_1to4(0x200, &hfdcan1, frc[1].m.cmd.cmd_signal, frc[0].m.cmd.cmd_signal, 0, 0);
    if (robot_type != 3)
      MG4010_cmd_upgrade(&yaw_motor, yaw_motor.m.cmd.tor_set); //包含can发�??
    MG4010_cmd_upgrade(&pitch_motor, pitch_motor.m.cmd.tor_set);
    // debug
    // serialplot_add(gmb_ref.pitch_ref, 1);
    // serialplot_add(gmb_ref.yaw_ref, 2);
    // serialplot_add(ins.imu.gyro[2], 3);
    // serialplot_add(ins.ahrs.euler[0], 1);
    // serialplot_add(ins.ahrs.euler[1], 2);
    // serialplot_add(ins.ahrs.euler[2], 3);
    // serialplot_send(30);
    /*tasks end*/
    float Task_T = DWT_GetDeltaT(&main_dwt_count);
    wasteT = 0.001f - Task_T;
    main_count++;
    DWT_Delay(wasteT);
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

  /** Supply configuration update enable
   */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
