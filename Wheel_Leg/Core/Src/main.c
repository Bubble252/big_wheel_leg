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
#include "RMmotor.h"
#include "DMmotor.h"
#include "LKmotor.h"
#include "bsp_can.h"
#include "global_workspace.h"
#include "bsp_uart.h"
#include "dm_imu.h"
#include "cmd_task.h"
#include "superCap.h"
#include "RC_ctrl.h"
#include "serialplot.h"
#include "chassis_task.h"
#include "system_state.h"
#include "scwl_ctrl.h"
#include "pcwl_ctrl.h"
#include "math_middleware.h"
#include "client_ui.h"
#include "referee.h"
#include "robots_communication.h"
#include "gimbal_data.h"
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
uint8_t motor_shut_flag[7] = {0};
M3508motor_t wheels[2];
double last_lwra;
double last_rwra;
DM8009motor_t joints[4];
DM_imu_t ex_imu[2];
superCap_t cap;
short_rc_t src_ctrl;
DM_imu_t ex_c_imu;
MG4010motor_t yaw_motor;
M2006motor_t trigger;
referee_data_t rf_data;
referee_cm_t rf_cm;
radar_data_t radar;
to_gimbal_t to_gmb;
from_gimbal_t from_gmb;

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
  /*******************************************************************************************/
  M3508_init(&(wheels[0]), 1, 268.0 / 17, 0.02, 1);
  M3508_init(&(wheels[1]), 2, 268.0 / 17, 0.02, 2);
  if (wl_type == SCWL)
  {
    DM8009_init(&(joints[0]), &hfdcan2, TO4_MODE, 0x3fe, 0x301, -2.961711448055, 0.01, 3);
    DM8009_init(&(joints[1]), &hfdcan2, TO4_MODE, 0x3fe, 0x302, 0.694211049078, 0.01, 4);
    DM8009_init(&(joints[2]), &hfdcan2, TO4_MODE, 0x3fe, 0x303, 2.802157969372, 0.01, 5);
    DM8009_init(&(joints[3]), &hfdcan2, TO4_MODE, 0x3fe, 0x304, 0.7164564860097, 0.01, 6);
    dm_imu_init(&(ex_imu[0]), 0x09, 0x85, &hfdcan1, 0.01, 7);
    dm_imu_init(&(ex_imu[1]), 0x02, 0x11, &hfdcan1, 0.01, 8);
    MG4010_init(&yaw_motor, &hfdcan3, 2, 2.14, 0.01, 11);
  }
  if (wl_type == PCWL)
  {
    DM8009_init(&(joints[0]), &hfdcan2, TO4_MODE, 0x3fe, 0x301, -2.03814227337, 0.01, 3);
    DM8009_init(&(joints[1]), &hfdcan2, TO4_MODE, 0x3fe, 0x302, -2.144766953836, 0.01, 4);
    DM8009_init(&(joints[2]), &hfdcan2, TO4_MODE, 0x3fe, 0x303, -1.104601006268, 0.01, 5);
    DM8009_init(&(joints[3]), &hfdcan2, TO4_MODE, 0x3fe, 0x304, -2.05962062627, 0.01, 6);
    dm_imu_init(&(ex_c_imu), 0x03, 0x33, &hfdcan1, 0.01, 7);
    MG4010_init(&yaw_motor, &hfdcan3, 2, -1.94, 0.01, 11);
  }
  cap_init(&cap, 0.5, 9);
  short_rc_init(&src_ctrl, 0.3, 10);
  M2006_init(&trigger, 6, 1, 0.01, 12);
  referee_init(&rf_data, 3, &rf_cm, 13);
  radar_init(&radar, 2, 14);
  from_gimbal_init(&from_gmb, 0.1, 15);
  /*******************************************************************************************/

  cap.cap_cmd.mode = SUPERCAP_OFF;
  global_workspace_init();
  // the first time to refresh system state
  if (wl_type == SCWL)
  {
    scwl_system_state_refresh();
    UI_Init(0.3, -0.3, 23, 15, 1000, 0, -10, -50);
  }
  if (wl_type == PCWL)
  {
    pcwl_system_state_refresh();
    UI_Init(0.3, -0.3, 23, 15, 1000, 0, -10, -50);
  }
  if (wl_type == SCWL)
  {
    ins.alg_var.wz_bais = 0.0027;
    ins.alg_var.wy_bais = 0.0033;
    ins.alg_var.wx_bais = 0.0037;
  }
  if (wl_type == PCWL)
  {
    ins.alg_var.wz_bais = 0.001;
    ins.alg_var.wy_bais = -0.0047;
    ins.alg_var.wx_bais = -0.0013;
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  { // 1000HZ循环
    DWT_GetDeltaT(&main_dwt_count);
    double dt = 0.001;
    /*tasks begin*/
    //自定义裁判系统刷新
    user_rf_refresh();
    // if (wl_type == SCWL)
    // {
    //   dm_imu_refresh(&(ex_imu[0]));
    //   dm_imu_refresh(&(ex_imu[1]));
    //   if (main_count % 2 == 0)
    //     dm_imu_gyro_req(&(ex_imu[0]));
    //   if (main_count % 2 == 1)
    //     dm_imu_gyro_req(&(ex_imu[1]));
    //   // ex imu accel data request
    //   if (main_count % 10 == 0)
    //     dm_imu_accel_req(&(ex_imu[0]));
    //   if (main_count % 10 == 1)
    //     dm_imu_accel_req(&(ex_imu[1]));
    // }
    if (wl_type == PCWL)
    {
      dm_imu_accel_req(&ex_c_imu);
      dm_imu_refresh(&(ex_c_imu));
    }
    BMI088_2_read((ins.imu.gyro), (ins.imu.accel), &(ins.imu.temperature));
    if (wl_type == PCWL)
    {
      phy.c_imu.accel[0] = ex_c_imu.accel[1] * 9.762f / 10.05f; // 傻逼dm加速度计，有误差
      phy.c_imu.accel[1] = -ex_c_imu.accel[0] * 9.762f / 10.05f;
      phy.c_imu.accel[2] = ex_c_imu.accel[2] * 9.762f / 10.05f;
      if (ex_c_imu.cm.state == DEVICE_OK) //设备连接正常
      {                                   //在底盘中心安装dm的imu，防止陀螺时加速度计无法修正姿态数据
        if (fabs_u(ins.imu.gyro[0]) < 0.5)
        {
          ins.imu.accel[0] = (ins.imu.accel[0] + phy.c_imu.accel[0]) / 2;
          ins.imu.accel[1] = (ins.imu.accel[1] + phy.c_imu.accel[1]) / 2;
          ins.imu.accel[2] = (ins.imu.accel[2] + phy.c_imu.accel[2]) / 2;
        }
        else
        {
          ins.imu.accel[0] = (phy.c_imu.accel[0]);
          ins.imu.accel[1] = (phy.c_imu.accel[1]);
          ins.imu.accel[2] = (phy.c_imu.accel[2]);
        }
      }
    }
    if (wl_type == SCWL)
    {
      if (fabs(ins.imu.gyro[2]) > 0.5)
      {
        ins.alg_var.R[2 + 0] = 20000;
        ins.alg_var.R[2 + 4] = 20000;
        ins.alg_var.R[2 + 8] = 20000;
      }
      else
      {
        ins.alg_var.R[2 + 0] = 1000;
        ins.alg_var.R[2 + 4] = 1000;
        ins.alg_var.R[2 + 8] = 1000;
      }
    }
    if (wl_type == PCWL)
    {
      if (fabs(ins.imu.gyro[2]) > 0.5)
      {
        ins.alg_var.R[2 + 0] = 10000;
        ins.alg_var.R[2 + 4] = 10000;
        ins.alg_var.R[2 + 8] = 10000;
      }
      else
      {
        ins.alg_var.R[2 + 0] = 1000;
        ins.alg_var.R[2 + 4] = 1000;
        ins.alg_var.R[2 + 8] = 1000;
      }
    }
    INS_upgrade(&ins);
    // device refresh
    short_rc_refresh(&src_ctrl);
    motor_refresh(&(yaw_motor.m));
    motor_refresh(&(trigger.m));
    referee_refresh(&rf_cm);
    radar_refresh(&radar);
    from_gimbal_refresh(&from_gmb);
    /**************************************************************/
    /*******************************SCWL*******************************/
    if (wl_type == SCWL)
    {
      //获取用户命令
      scwl_get_cmd();
      // upgrade system state
      scwl_system_state_refresh();
      // upgrade data of phy
      //左腿路程计算
      double lwra = wheels[0].m.para.pos_fbk;
      double delta_lwra = lwra - last_lwra;
      //跨越编码器零点处理
      if (delta_lwra < -PI)
        delta_lwra += 2 * PI;
      else if (delta_lwra > PI)
        delta_lwra -= 2 * PI;
      double delta_ls = -delta_lwra / (wheels[0].speed_ratio) * sys_const.Rw;
      last_lwra = lwra;
      //右腿路程计算
      double rwra = wheels[1].m.para.pos_fbk;
      double delta_rwra = rwra - last_rwra;
      //跨越编码器零点处理
      if (delta_rwra < -PI)
        delta_rwra += 2 * PI;
      else if (delta_rwra > PI)
        delta_rwra -= 2 * PI;
      double delta_rs = delta_rwra / (wheels[1].speed_ratio) * sys_const.Rw;
      last_rwra = rwra;
      phy.motion_data.delta_s = (delta_ls + delta_rs) / 2;
      phy.motors_data.d_theta_w_l = -(wheels[0].m.para.vel_fbk) / (wheels[0].speed_ratio);
      phy.motors_data.d_theta_w_r = (wheels[1].m.para.vel_fbk) / (wheels[1].speed_ratio);
      phy.motors_data.angle1_l = joints[1].m.para.pos_fbk;
      phy.motors_data.angle2_l = -joints[0].m.para.pos_fbk;
      phy.motors_data.angle1_r = -joints[3].m.para.pos_fbk;
      phy.motors_data.angle2_r = joints[2].m.para.pos_fbk;
      phy.motors_data.d_angle1_l = joints[1].m.para.vel_fbk;
      phy.motors_data.d_angle2_l = -joints[0].m.para.vel_fbk;
      phy.motors_data.d_angle1_r = -joints[3].m.para.vel_fbk;
      phy.motors_data.d_angle2_r = joints[2].m.para.vel_fbk;
      phy.motors_data.dd_angle1_l = (phy.motors_data.d_angle1_l - phy.motors_data.last_d_angle1_l) / (dt); //噪声大的逆天，用不了
      phy.motors_data.dd_angle2_l = (phy.motors_data.d_angle2_l - phy.motors_data.last_d_angle2_l) / (dt);
      phy.motors_data.dd_angle1_r = (phy.motors_data.d_angle1_r - phy.motors_data.last_d_angle1_r) / (dt);
      phy.motors_data.dd_angle2_r = (phy.motors_data.d_angle2_r - phy.motors_data.last_d_angle2_r) / (dt);
      phy.motors_data.last_d_angle1_l = phy.motors_data.d_angle1_l;
      phy.motors_data.last_d_angle2_l = phy.motors_data.d_angle2_l;
      phy.motors_data.last_d_angle1_r = phy.motors_data.d_angle1_r;
      phy.motors_data.last_d_angle2_r = phy.motors_data.d_angle2_r;
      phy.leg_accel.left_accel[0] = -ex_imu[0].accel[1];
      phy.leg_accel.left_accel[1] = -ex_imu[0].accel[0];
      phy.leg_accel.right_accel[0] = ex_imu[1].accel[1];
      phy.leg_accel.right_accel[1] = -ex_imu[1].accel[0];
      phy.pos_data.euler[0] = ins.ahrs.euler[0];
      phy.pos_data.euler[1] = -ins.ahrs.euler[2];
      phy.pos_data.euler[2] = ins.ahrs.euler[1];
      phy.pos_data.gyro[0] = ins.imu.gyro[1];
      phy.pos_data.gyro[1] = -ins.imu.gyro[0];
      phy.pos_data.gyro[2] = ins.imu.gyro[2];
      phy.motion_data.accel_wc[0] = ins.ahrs.accel_wc[1];
      phy.motion_data.accel_wc[1] = -ins.ahrs.accel_wc[0];
      phy.motion_data.accel_wc[2] = ins.ahrs.accel_wc[2];
      phy.motors_data.T1_l = joints[1].m.para.tor_fbk + sss.conpensation.T1_l;
      phy.motors_data.T2_l = -joints[0].m.para.tor_fbk + sss.conpensation.T2_l;
      phy.motors_data.T1_r = -joints[3].m.para.tor_fbk + sss.conpensation.T1_r;
      phy.motors_data.T2_r = joints[2].m.para.tor_fbk + sss.conpensation.T2_r;
      // chassis observor
      scwl_obs(dt);
      if (sys_s.body_state == LEG_ERROR)
      {
        ref.L_d = 0.15;
        scwl_hander4(dt);
      }
      if (sys_s.body_state == LEG_DANGER)
      {
        ref.L_d = 0.15;
        scwl_hander3(dt);
      }
      if (sys_s.body_state == OFF_GROUND)
        scwl_hander2(dt);
      if (sys_s.body_state == BODY_OK)
        scwl_hander1(dt);
      if (sys_s.body_state == LEG_FOR_STEP)
        scwl_hander7(dt);
      if (sys_s.body_state == BODY_ERROR_1)
        scwl_hander5(dt, 1);
      if (sys_s.body_state == BODY_ERROR_2)
        scwl_hander5(dt, 2);
      joints[1].m.cmd.tor_set = ctrl_output.motors_cmd.Tbll1;
      joints[0].m.cmd.tor_set = -ctrl_output.motors_cmd.Tbll2;
      joints[3].m.cmd.tor_set = -ctrl_output.motors_cmd.Tblr1;
      joints[2].m.cmd.tor_set = ctrl_output.motors_cmd.Tblr2;
      wheels[0].m.cmd.tor_set = -ctrl_output.motors_cmd.Tlwl;
      wheels[1].m.cmd.tor_set = ctrl_output.motors_cmd.Tlwr;
      if (sys_s.body_state == BODY_DANGER)
      {
        joints[1].m.cmd.tor_set = 0;
        joints[0].m.cmd.tor_set = 0;
        joints[3].m.cmd.tor_set = 0;
        joints[2].m.cmd.tor_set = 0;
        wheels[0].m.cmd.tor_set = 0;
        wheels[1].m.cmd.tor_set = 0;
      }
    }
    /**************************************************************/
    /*******************************PCWL*******************************/
    if (wl_type == PCWL)
    {
      //获取用户命令
      pcwl_get_cmd();
      // upgrade system state
      pcwl_system_state_refresh();
      // upgrade data of phy
      //左腿路程计算
      double lwra = wheels[0].m.para.pos_fbk;
      double delta_lwra = lwra - last_lwra;
      //跨越编码器零点处理
      if (delta_lwra < -PI)
        delta_lwra += 2 * PI;
      else if (delta_lwra > PI)
        delta_lwra -= 2 * PI;
      double delta_ls = -delta_lwra / (wheels[0].speed_ratio) * sys_const.Rw;
      last_lwra = lwra;
      //右腿路程计算
      double rwra = wheels[1].m.para.pos_fbk;
      double delta_rwra = rwra - last_rwra;
      //跨越编码器零点处理
      if (delta_rwra < -PI)
        delta_rwra += 2 * PI;
      else if (delta_rwra > PI)
        delta_rwra -= 2 * PI;
      double delta_rs = delta_rwra / (wheels[1].speed_ratio) * sys_const.Rw;
      last_rwra = rwra;
      phy.motion_data.delta_s = (delta_ls + delta_rs) / 2;
      phy.motors_data.d_theta_w_l = -(wheels[0].m.para.vel_fbk) / (wheels[0].speed_ratio);
      phy.motors_data.d_theta_w_r = (wheels[1].m.para.vel_fbk) / (wheels[1].speed_ratio);
      phy.motors_data.angle1_l = -joints[0].m.para.pos_fbk + PI + PI / 4;
      phy.motors_data.angle2_l = joints[1].m.para.pos_fbk + PI + PI / 4;
      phy.motors_data.angle1_r = joints[2].m.para.pos_fbk + PI + PI / 4;
      phy.motors_data.angle2_r = -joints[3].m.para.pos_fbk + PI + PI / 4;
      phy.motors_data.d_angle1_l = -joints[0].m.para.vel_fbk;
      phy.motors_data.d_angle2_l = joints[1].m.para.vel_fbk;
      phy.motors_data.d_angle1_r = joints[2].m.para.vel_fbk;
      phy.motors_data.d_angle2_r = -joints[3].m.para.vel_fbk;
      double yaw = ins.ahrs.euler[0];
      double pitch = ins.ahrs.euler[1];
      double roll = ins.ahrs.euler[2];
      phy.pos_data.euler[0] = yaw;
      phy.pos_data.euler[1] = pitch;
      phy.pos_data.euler[2] = roll;
      phy.pos_data.gyro[0] = ins.imu.gyro[0];
      phy.pos_data.gyro[1] = ins.imu.gyro[1];
      phy.pos_data.gyro[2] = ins.imu.gyro[2];
      phy.motion_data.accel_wc[0] = ins.ahrs.accel_wc[0];
      phy.motion_data.accel_wc[1] = ins.ahrs.accel_wc[1];
      phy.motion_data.accel_wc[2] = ins.ahrs.accel_wc[2];
      phy.motors_data.T1_l = -joints[0].m.para.tor_fbk + sss.conpensation.T1_l;
      phy.motors_data.T2_l = joints[1].m.para.tor_fbk + sss.conpensation.T2_l;
      phy.motors_data.T1_r = joints[2].m.para.tor_fbk + sss.conpensation.T1_r;
      phy.motors_data.T2_r = -joints[3].m.para.tor_fbk + sss.conpensation.T2_r;
      pcwl_obs(dt);
      if (sys_s.body_state == BODY_OK)
        pcwl_hander1(dt);
      if (sys_s.body_state == LEG_DANGER)
        pcwl_hander3(dt);
      if (sys_s.body_state == OFF_GROUND)
        pcwl_hander2(dt);
      joints[0].m.cmd.tor_set = -ctrl_output.motors_cmd.Tbll1;
      joints[1].m.cmd.tor_set = ctrl_output.motors_cmd.Tbll2;
      joints[2].m.cmd.tor_set = ctrl_output.motors_cmd.Tblr1;
      joints[3].m.cmd.tor_set = -ctrl_output.motors_cmd.Tblr2;
      wheels[0].m.cmd.tor_set = -ctrl_output.motors_cmd.Tlwl;
      wheels[1].m.cmd.tor_set = ctrl_output.motors_cmd.Tlwr;
    }
    /**************************************************************/
    /**************************************************************/
    if (sys_s.device_state == CHASSIS_DEAD)
    {
      joints[0].m.cmd.tor_set = 0;
      joints[1].m.cmd.tor_set = 0;
      joints[2].m.cmd.tor_set = 0;
      joints[3].m.cmd.tor_set = 0;
    }
    if (motor_shut_flag[0] == 1)
      wheels[0].m.cmd.tor_set = 0;
    if (motor_shut_flag[1] == 1)
      wheels[1].m.cmd.tor_set = 0;
    if (motor_shut_flag[2] == 1)
      joints[0].m.cmd.tor_set = 0;
    if (motor_shut_flag[3] == 1)
      joints[1].m.cmd.tor_set = 0;
    if (motor_shut_flag[4] == 1)
      joints[2].m.cmd.tor_set = 0;
    if (motor_shut_flag[5] == 1)
      joints[3].m.cmd.tor_set = 0;
    if (motor_shut_flag[6] == 1)
    {
      wheels[0].m.cmd.tor_set = 0;
      wheels[1].m.cmd.tor_set = 0;
      joints[0].m.cmd.tor_set = 0;
      joints[1].m.cmd.tor_set = 0;
      joints[2].m.cmd.tor_set = 0;
      joints[3].m.cmd.tor_set = 0;
    }
    M3508_cmd_upgrade(&(wheels[0]), wheels[0].m.cmd.tor_set);
    M3508_cmd_upgrade(&(wheels[1]), wheels[1].m.cmd.tor_set);
    DM8009_cmd_upgrade(&(joints[0]), joints[0].m.cmd.tor_set);
    DM8009_cmd_upgrade(&(joints[1]), joints[1].m.cmd.tor_set);
    DM8009_cmd_upgrade(&(joints[2]), joints[2].m.cmd.tor_set);
    DM8009_cmd_upgrade(&(joints[3]), joints[3].m.cmd.tor_set);
    RMmotor_send_1to4(0x200, &hfdcan1, wheels[0].m.cmd.cmd_signal, wheels[1].m.cmd.cmd_signal, 0, 0);
    DMmotor_send_1to4(0x3fe, &hfdcan2, joints[0].m.cmd.cmd_signal, joints[1].m.cmd.cmd_signal, joints[2].m.cmd.cmd_signal, joints[3].m.cmd.cmd_signal);
    // to gimbal
    to_gmb.shooter_17mm_1_barrel_heat = rf_data.power_heat_data.shooter_17mm_1_barrel_heat;
    to_gmb.shooter_barrel_heat_limit = user_rf.var.shooter_barrel_heat_limit;
    to_gmb.initial_speed_1000 = (int16_t)(rf_data.shoot_data.initial_speed * 1000);
    to_gmb.shooter_barrel_cooling_value = user_rf.var.shooter_barrel_cooling_value;
    if (main_count % 10 == 0)
    {
      uint8_t temp_buf[8] = {0};
      memcpy(temp_buf, &(to_gmb), 8);
      can_send_data(&hfdcan3, 0x279, temp_buf, 8);
    }
    // cap
    cap.cap_cmd.chassis_power_limit = user_rf.var.chassis_power_limit;
    cap.cap_cmd.chassis_power_buf = 60; //超电不需要缓冲能量
    cap_cmd_buf_upgrade(&cap);
    if (main_count % 10 == 3)
      can_send_data(&hfdcan1, cap.send_id, cap.cap_cmd.cap_cmd_buf, 8);
    // UI数据区刷新
    ClientUI_user_data_add("leg length", ((sss.leg.left_l + sss.leg.right_l) / 2), 1);
    ClientUI_user_data_add("cap_vol", cap.cap_data.cap_vol, 2);
    /*******************************/
    uint8_t cap_state = 0;
    if (cap.cap_data.mode == 0x03)
      cap_state = 1;
    if (cap_state)
      ClientUI_user_data_add("cap_on", 1, 3);
    else
      ClientUI_user_data_add("cap_off", 0, 3);
    ClientUI_user_data_add("level", user_rf.level, 4);
    switch (user_rf.type)
    {
    case 0:
      ClientUI_user_data_add("blood_cool", user_rf.type, 5);
      break;
    case 1:
      ClientUI_user_data_add("power_cool", user_rf.type, 5);
      break;
    case 2:
      ClientUI_user_data_add("blood_boost", user_rf.type, 5);
      break;
    case 3:
      ClientUI_user_data_add("power_boost", user_rf.type, 5);
      break;
    default:
      break;
    }
    ClientUI_user_data_add("power_limit", user_rf.var.chassis_power_limit, 6);
    ClientUI_user_data_add("frc_vel", from_gmb.data.frc_vel, 7);
    /***********************************/
    int yaw_ui_angle = (yaw_motor.m.para.pos_fbk * 180 / PI);
    if (yaw_ui_angle < 0)
      yaw_ui_angle += 360;
    UI_upgrade(src_ctrl.key.v_flag, phy.pos_data.euler[1], from_gmb.data.is_tracking, cap_state, cap.cap_data.cap_vol, 1, from_gmb.data.frc_vel, from_gmb.data.frc_vel, 0, yaw_ui_angle);
    ClientUI_refresh();
    // serialplot
    // serialplot_add(ins.ahrs.euler[0], 1);
    // serialplot_add(ins.ahrs.euler[1], 2);
    // serialplot_add(ins.ahrs.euler[2], 3);
    // serialplot_send(30);
    /*tasks end*/
    float Task_T = DWT_GetDeltaT(&main_dwt_count);
    wasteT = dt - Task_T;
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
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
