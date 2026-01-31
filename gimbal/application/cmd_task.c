#include "cmd_task.h"
#include "RC_ctrl.h"
#include "shoot_task.h"
#include "gimbal_task.h"
#include "minipc_protocol.h"
#include "ekf_ahrs.h"
#include "usbd_cdc_if.h"
#include "chassis_data.h"
#include "LKmotor.h"
#include "refereeVTM.h"
#include "chassis_data_2.h"
#include "lpf.h"

extern uint8_t robot_type;

extern INS_t ins;
minipc_t minipc = {0};
extern RC_ctrl_t rc_ctrl;
extern from_chassis_t from_chs;
extern MG4010motor_t yaw_motor;
extern refereeVTM_t rf_vtm;
extern from_chassis_2_t from_chs_2;

double pitch_limit[2] = {0};
static uint8_t is_ctrl_by_minipc = 0;
static uint8_t tri_press_3 = 0;
extern uint8_t motors_shut[6];
// static uint8_t last_bottom_l = 0;
// static uint8_t last_ctrl_flag = 0;
// static uint8_t last_press_m = 0;
static int tri_frc_count = 0;
static uint32_t cmd_task_count = 0;
// sao 特有
static double last_temp_yaw_ref;
lpf_t lpf_ref_yaw;
lpf_t lpf_ref_pitch;
static int no_tracking_count = 0;
static int pitch_count = 0;
static int is_tracking_count = 0;

double barrel_heat = 0;

void get_cmd(void)
{
    if (cmd_task_count == 0)
    {
        if (robot_type == 2) // qin头
        {
            pitch_limit[0] = -0.8;
            pitch_limit[1] = 0.34;
        }
        if (robot_type == 1) // siu头
        {
            pitch_limit[0] = -0.27;
            pitch_limit[1] = 0.35;
        }
        if (robot_type == 3) // sao tou
        {
            pitch_limit[0] = -0.5;
            pitch_limit[1] = 0.2;
            lpf_init(&lpf_ref_yaw, 0.01);
            lpf_init(&lpf_ref_pitch, 0.005);
        }
        sh_ref.para.frc_vel = 600;
    }
    if (robot_type == 3)
    {
        from_chs.data.shooter_barrel_heat_limit = 400;
        from_chs.data.shooter_barrel_cooling_value = 80;
    }
    //自己计算热量
    if (sh_ref.tri_press)
        barrel_heat += 9 * sh_ref.para.bullet_ps * 0.001;
    if (cmd_task_count % 1000 == 0)
        barrel_heat -= from_chs.data.shooter_barrel_cooling_value;
    if (barrel_heat <= 0)
        barrel_heat = 0;
    if (barrel_heat >= 600)
        barrel_heat = 600;
    //根据冷却速度给弹频率
    if (from_chs.cm.state == DEVICE_NOT_CONNECTED || from_chs.data.shooter_barrel_cooling_value <= 0) //数据接收不正常
        sh_ref.para.bullet_ps = 16;
    else
    {
        if ((from_chs.data.shooter_barrel_heat_limit - barrel_heat) >= (from_chs.data.shooter_barrel_heat_limit / 5))
            sh_ref.para.bullet_ps = 16;
        else
            sh_ref.para.bullet_ps = from_chs.data.shooter_barrel_cooling_value / 10;
    }
    if (robot_type != 3)
    {
        if ((rc_ctrl.cm.state == DEVICE_NOT_CONNECTED && rf_vtm.cm.state == DEVICE_NOT_CONNECTED) || (rc_ctrl.cm.state == DEVICE_OK && rc_ctrl.rc.s[0] == 1) || from_chs.data.cmd == 2 || (rf_vtm.cm.state == DEVICE_OK && rf_vtm.rc.C_N_S == 0))
            motors_shut[5] = 1;
        else
            motors_shut[5] = 0;
    }
    else
    {
        if ((rc_ctrl.cm.state == DEVICE_OK && rc_ctrl.rc.s[0] == 1) || from_chs.data.cmd == 2 || (rf_vtm.cm.state == DEVICE_OK && rf_vtm.rc.C_N_S == 0))
            motors_shut[5] = 1;
        else
            motors_shut[5] = 0;
    }
    // shoot cmd
    // trigger press
    if (rc_ctrl.rc.s[1] == 1 || rc_ctrl.mouse.press_l == 1 || rf_vtm.mouse.press_l == 1 || tri_press_3 || rf_vtm.rc.trigger)
    {
        sh_ref.tri_press = 1;
        tri_frc_count = 6000;
    }
    else
    {
        sh_ref.tri_press = 0;
        tri_frc_count--;
        if (tri_frc_count <= 0)
            tri_frc_count = 0;
    }
    // frc on/off
    if (rc_ctrl.rc.s[1] == 1 || rc_ctrl.rc.s[1] == 3)
        sh_ref.is_frc_on = 1;
    if (rc_ctrl.rc.s[1] == 2)
        sh_ref.is_frc_on = 0;
    // frc switch
    if (tri_frc_count > 0)
        sh_ref.is_frc_on = 1;
    else
        sh_ref.is_frc_on = 0;

    // frc vel change
    if (rc_ctrl.key.g_flag || rf_vtm.key.g_flag)
    {
        if (rc_ctrl.mouse.z > 3)
            sh_ref.para.frc_vel += 0.05;
        else if (rc_ctrl.mouse.z < -3)
            sh_ref.para.frc_vel -= 0.05;
        if (rf_vtm.mouse.z > 3)
            sh_ref.para.frc_vel += 0.05;
        else if (rf_vtm.mouse.z < -3)
            sh_ref.para.frc_vel -= 0.05;
    }
    // yaw cmd
    // rc
    if (from_chs.data.cmd == 0)
    {
        // rc_ctrl
        if (rc_ctrl.rc.ch[0] > 20)
            gmb_ref.yaw_ref -= (rc_ctrl.rc.ch[0] - 20) * 0.01 / 660.0;
        else if (rc_ctrl.rc.ch[0] < -20)
            gmb_ref.yaw_ref -= (rc_ctrl.rc.ch[0] + 20) * 0.01 / 660.0;
        // mouse
        if (rc_ctrl.mouse.x > 1)
            gmb_ref.yaw_ref -= (rc_ctrl.mouse.x - 1) * 0.01 / 160.0;
        else if (rc_ctrl.mouse.x < -1)
            gmb_ref.yaw_ref -= (rc_ctrl.mouse.x + 1) * 0.01 / 160.0;
        // rf_vtm
        if (rf_vtm.rc.ch[0] > 2)
            gmb_ref.yaw_ref -= (rf_vtm.rc.ch[0] - 2) * 0.01 / 1660.0;
        else if (rf_vtm.rc.ch[0] < -2)
            gmb_ref.yaw_ref -= (rf_vtm.rc.ch[0] + 2) * 0.01 / 1660.0;
        // mouse
        if (rf_vtm.mouse.x > 1)
            gmb_ref.yaw_ref -= (rf_vtm.mouse.x - 1) * 0.01 / 160.0;
        else if (rf_vtm.mouse.x < -1)
            gmb_ref.yaw_ref -= (rf_vtm.mouse.x + 1) * 0.01 / 160.0;
    }
    if (from_chs.data.cmd == 1)
    {
        gmb_ref.yaw_ref = ins.ahrs.euler[0] - yaw_motor.m.para.pos_fbk;
    }
    // pitch cmd
    // rc
    if (rc_ctrl.rc.ch[1] > 20)
        gmb_ref.pitch_ref -= (rc_ctrl.rc.ch[1] - 20) * 0.005 / 660.0;
    else if (rc_ctrl.rc.ch[1] < -20)
        gmb_ref.pitch_ref -= (rc_ctrl.rc.ch[1] + 20) * 0.005 / 660.0;
    // mouse
    if (rc_ctrl.mouse.y > 1)
        gmb_ref.pitch_ref -= (rc_ctrl.mouse.y - 1) * 0.005 / 260.0;
    else if (rc_ctrl.mouse.y < -1)
        gmb_ref.pitch_ref -= (rc_ctrl.mouse.y + 1) * 0.005 / 260.0;
    // rf_vtm
    if (rf_vtm.rc.ch[1] > 2)
        gmb_ref.pitch_ref -= (rf_vtm.rc.ch[1] - 2) * 0.005 / 1660.0;
    else if (rf_vtm.rc.ch[1] < -2)
        gmb_ref.pitch_ref -= (rf_vtm.rc.ch[1] + 2) * 0.005 / 1660.0;
    // mouse
    if (rf_vtm.mouse.y > 1)
        gmb_ref.pitch_ref -= (rf_vtm.mouse.y - 1) * 0.005 / 160.0;
    else if (rf_vtm.mouse.y < -1)
        gmb_ref.pitch_ref -= (rf_vtm.mouse.y + 1) * 0.005 / 160.0;
    if (robot_type == 3 && rc_ctrl.rc.s[0] == 2 && is_tracking_count <= 0) //巡航模式 sao tou 特有
    {
        double sin_varx = ((double)(pitch_count)) / 100;
        double sin_pitch = 0.15 * sin(sin_varx);
        if (pitch_count % 30000 > 12000)
            gmb_ref.pitch_ref = sin_pitch + 0.15;
        else
            gmb_ref.pitch_ref = sin_pitch - 0.23;
        gmb_ref.yaw_ref += 0.0006;

        pitch_count++;
    }
    if (minipc.minipc2mcu.is_tracking)
        is_tracking_count = 700;
    else
    {
        is_tracking_count--;
        if (is_tracking_count <= 0)
            is_tracking_count = 0;
    }
    //是否开自瞄
    if (rc_ctrl.mouse.press_r || rf_vtm.mouse.press_r || rc_ctrl.rc.s[0] == 2 || rc_ctrl.rc.s[0] == 3)
        is_ctrl_by_minipc = 1;
    else
        is_ctrl_by_minipc = 0;
    if (robot_type == 3)
    { //底盘导航控制云台
        if (from_chs_2.cm.state == DEVICE_OK)
        {
            if (no_tracking_count == 0 && from_chs_2.data.pitch1000_cmd != 7000 && from_chs_2.data.yaw1000_cmd != 7000)
            {
                double temp_pitch_ref = -((double)(from_chs_2.data.pitch1000_cmd)) / 1000.0;
                double temp_yaw_ref = ((double)(from_chs_2.data.yaw1000_cmd)) / 1000.0;
                gmb_ref.pitch_ref = lpf_generate(&lpf_ref_pitch, temp_pitch_ref);
                if (fabs(temp_yaw_ref - last_temp_yaw_ref) > 6)
                {
                    gmb_ref.yaw_ref = temp_yaw_ref;
                    lpf_ref_yaw.inner_v.last_signal_out = gmb_ref.yaw_ref;
                }
                else
                    gmb_ref.yaw_ref = lpf_generate(&lpf_ref_yaw, temp_yaw_ref);
                last_temp_yaw_ref = temp_yaw_ref;
            }
        }
    }
    // minipc 控制云台
    if (is_ctrl_by_minipc && minipc.minipc2mcu.is_tracking && minipc.no_data_time < 0.01f)
    {
        double pc_pitch = (double)(minipc.minipc2mcu.pitch) * PI / 180.0; //°->rad
        double pc_yaw = (double)(minipc.minipc2mcu.yaw) * PI / 180.0;
        double temp_p = pc_pitch;
        //绝对转相对
        while (temp_p > PI)
            temp_p -= PI * 2;
        while (temp_p < -PI)
            temp_p += PI * 2;
        gmb_ref.pitch_ref = temp_p;
        gmb_ref.yaw_ref = pc_yaw;
        if (minipc.minipc2mcu.is_can_hit)
            tri_press_3 = 1;
        else
            tri_press_3 = 0;
        no_tracking_count = 1000;
    }
    else
    {
        tri_press_3 = 0;
        no_tracking_count--;
        if (no_tracking_count <= 0)
            no_tracking_count = 0;
    }

    // pitch限位
    if (gmb_ref.pitch_ref >= pitch_limit[1])
        gmb_ref.pitch_ref = pitch_limit[1];
    if (gmb_ref.pitch_ref <= pitch_limit[0])
        gmb_ref.pitch_ref = pitch_limit[0];
    //越界处理
    if (gmb_ref.yaw_ref > PI)
        gmb_ref.yaw_ref -= 2 * PI;
    if (gmb_ref.yaw_ref < -PI)
        gmb_ref.yaw_ref += 2 * PI;
    if (robot_type == 1)
    {
        minipc.mcu2minipc.pitch = ins.ahrs.euler_degree[2];
        minipc.mcu2minipc.yaw = ins.ahrs.euler_degree[0];
        minipc.mcu2minipc.roll = -ins.ahrs.euler_degree[1];
    }
    if (robot_type == 2)
    {
        minipc.mcu2minipc.pitch = ins.ahrs.euler_degree[1];
        minipc.mcu2minipc.yaw = ins.ahrs.euler_degree[0];
        minipc.mcu2minipc.roll = ins.ahrs.euler_degree[2];
    }
    if (robot_type == 3)
    {
        minipc.mcu2minipc.pitch = ins.ahrs.euler_degree[2];
        minipc.mcu2minipc.yaw = ins.ahrs.euler_degree[0];
        minipc.mcu2minipc.roll = -ins.ahrs.euler_degree[1];
    }
    double initial_speed = from_chs.data.initial_speed_1000;
    initial_speed *= 0.001;
    minipc.mcu2minipc.v0 = initial_speed;
    if (cmd_task_count % 1 == 0)
        minipc_upgrade(&minipc);
    minipc.mcu2minipc_buf[sizeof(minipc.mcu2minipc)] = 0xaa;
    CDC_Transmit_HS(minipc.mcu2minipc_buf, sizeof(minipc.mcu2minipc) + 1);

    cmd_task_count++;
}
