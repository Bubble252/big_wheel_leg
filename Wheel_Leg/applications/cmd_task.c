#include "cmd_task.h"
#include "global_workspace.h"
#include "RC_ctrl.h"
#include "state_restricter.h"
#include "ramping_generator.h"
#include "pid.h"
#include "LKmotor.h"
#include "referee.h"
#include "superCap.h"
#include "gimbal_data.h"
#include "math_middleware.h"
#include "lpf.h"
#include "system_state.h"

extern state_machine_t sm_leg_danger;

extern uint8_t motor_shut_flag[7];
extern short_rc_t src_ctrl;
state_restricter_t sr = {0};
ramping_generator_t rg_v = {0};
ramping_generator_t rg_w = {0};
static int spin_count = 0;
pid_type_def pid_phi = {0};
extern MG4010motor_t yaw_motor;
extern referee_data_t rf_data;
extern superCap_t cap;
extern to_gimbal_t to_gmb;
static uint32_t cmd_count = 0;

static int target_v_count = 0;
static int target_w_count = 0;
static uint8_t default_cap = SUPERCAP_OFF;
static uint8_t last_c_flag = 0;
static uint8_t last_ctrl_flag = 0;
static int z_flag_count = 0;
static double acc_off_ground = 0;
static double vel_off_ground = 0;
static BODY_POS_STATE last_body_state;
static int off_ground_count = 0;
pid_type_def pid_delta_theta;
pid_type_def pid_leg_danger_[2];
lpf_t lpf_Ld;
ramping_generator_t rg_Ld;
static double cmd_Ld;
void scwl_get_cmd(void)
{
    if (src_ctrl.cm.state == DEVICE_NOT_CONNECTED || src_ctrl.rc.s[0] == 1 || src_ctrl.rc.s[0] == 0)
        motor_shut_flag[6] = 1;
    else
        motor_shut_flag[6] = 0;
    if (cmd_count == 0)
    {
        srstr_init(&sr, 0.4, 0.4, 3.2, 0.42, 0.15);
        ramping_generator_init(&rg_v, 0.03);
        ramping_generator_init(&rg_w, 2);
        PID_init(&pid_phi, PID_POSITION, 3, 0, 1, 8, 0);
        PID_init(&pid_delta_theta, PID_POSITION, 16, 2, 0, 4, 2);
        PID_init(&pid_leg_danger_[0], PID_POSITION, 1, 0, 0, 1, 0);
        PID_init(&pid_leg_danger_[1], PID_POSITION, 1, 0, 0, 1, 0);
        lpf_init(&lpf_Ld, 0.05);
        ramping_generator_init(&rg_Ld, 0.0005);
        cmd_Ld = ref.L_d;
    }
    //自定义升级指令
    if (last_ctrl_flag == 0 && src_ctrl.key.ctrl_flag == 1)
    {
        if (user_rf.level == 10)
            user_rf.level = 1;
        else
            user_rf.level++;
    }
    last_ctrl_flag = src_ctrl.key.ctrl_flag;
    if (src_ctrl.key.z_flag)
        z_flag_count++;
    else
        z_flag_count = 0;
    if (z_flag_count >= 1500)
    {
        z_flag_count = 0;
        if (user_rf.type >= 3)
            user_rf.type = 0;
        else
            user_rf.type++;
    }
    double target_v = 0;
    double target_w = 0;
    //速度指令
    double cur_max_speed = sr.rst_const.max_speed * (((double)(user_rf.var.chassis_power_limit)) / 100.0);
    if ((src_ctrl.key.w_flag == 1 && src_ctrl.key.s_flag == 0) || src_ctrl.rc.ch[3] == 2)
        target_v = -cur_max_speed;
    if ((src_ctrl.key.s_flag == 1 && src_ctrl.key.w_flag == 0) || src_ctrl.rc.ch[3] == 1)
        target_v = cur_max_speed;
    if (target_v != 0)
        target_v_count = 1000;
    else
    {
        target_v_count--;
        if (target_v_count <= 0)
            target_v_count = 0;
    }
    if (target_v_count > 0 || motor_shut_flag[6] == 1 || sys_s.body_state == OFF_GROUND)
        ref.x_d.s_d = sss.x.s;

    //角速度指令
    ref.x_d.phi_d = sss.x.phi; //不锁
    if (src_ctrl.rc.ch[4] == 2)
        target_w = 0.9 * cur_max_speed / sys_const.Rl;
    if (src_ctrl.rc.ch[4] == 1 || src_ctrl.key.shift_flag)
        target_w = -0.9 * cur_max_speed / sys_const.Rl;
    if (ref.L_d <= 0.151)
    { //间歇性陀螺 400ms转 100ms停转
        if (target_w != 0)
            target_w_count++;
        else
            target_w_count = 0;
        if (target_w_count < 0)
            target_w = 0;
        if (target_w_count > 400)
            target_w_count = -100;
        target_w = ramping_generate(&rg_w, target_w, 1, 1);
    }

    //没有角速度指令，底盘跟随
    if (target_w == 0)
    {
        spin_count--;
        if (spin_count <= 0)
            spin_count = 0;
        if (spin_count == 0)
        {
            // double phi_set = 0;
            double phi_set = 0;
            double phi_fbk_abs = yaw_motor.m.para.pos_fbk;
            target_w = -PID_calc_angle(&pid_phi, phi_fbk_abs, phi_set, -PI, PI);
        }
        else
        { //该情况即陀螺结束后的缓冲时间段，约0.3s
            target_w = sss.x.d_phi;
            target_v = sss.x.d_s;
        }
    }
    else
    { //正在陀螺
        spin_count = 300;
        double temp_pos = yaw_motor.m.para.pos_fbk + PI / 2;
        if ((src_ctrl.key.a_flag == 1 && src_ctrl.key.d_flag == 0) || (src_ctrl.rc.ch[2] == 1))
        {
            cmd_Ld -= 0.0005; //抵消腿长变化
            target_v = cur_max_speed;
            temp_pos = yaw_motor.m.para.pos_fbk;
        }
        if ((src_ctrl.key.a_flag == 0 && src_ctrl.key.d_flag == 1) || (src_ctrl.rc.ch[2] == 2))
        {
            cmd_Ld += 0.0005; //抵消腿长变化
            target_v = -cur_max_speed;
            temp_pos = yaw_motor.m.para.pos_fbk;
        }
        if (temp_pos > PI)
            temp_pos -= 2 * PI;
        if (temp_pos < -PI)
            temp_pos += 2 * PI;
        target_v *= 0.3 * cos_u(temp_pos);
    }
    //超级电容加速指令
    if (last_c_flag == 0 && src_ctrl.key.c_flag == 1)
    {
        if (default_cap == SUPERCAP_ON)
            default_cap = SUPERCAP_OFF;
        else if (default_cap == SUPERCAP_OFF)
            default_cap = SUPERCAP_ON;
    }
    last_c_flag = src_ctrl.key.c_flag;
    cap.cap_cmd.mode = default_cap;
    if (src_ctrl.key.f_flag) //飞坡模式
    {
        cap.cap_cmd.mode = SUPERCAP_ON;
        if (target_v > 0.1)
            target_v = sr.rst_const.max_speed;
        if (target_v < -0.1)
            target_v = -sr.rst_const.max_speed;
    }
    //腿长指令
    if (src_ctrl.rc.ch[2] == 2)
        cmd_Ld -= 0.0005;
    if (src_ctrl.rc.ch[2] == 1)
        cmd_Ld += 0.0005;
    if ((src_ctrl.key.a_flag == 1 && src_ctrl.key.d_flag == 0))
        cmd_Ld += 0.0005;
    if (src_ctrl.key.d_flag == 1 && src_ctrl.key.a_flag == 0)
        cmd_Ld -= 0.0005;
    if (src_ctrl.key.q_flag == 1)
        cmd_Ld = 0.27;
    if (src_ctrl.key.e_flag == 1)
        cmd_Ld = 0.22;
    if (src_ctrl.key.r_flag == 1 || src_ctrl.rc.s[0] == 2)
        cmd_Ld = ref.step.step_L_d;
    if (sm_leg_danger.time.no_error_time <= 0.3) //刚起立
        cmd_Ld = 0.17;
    if (cmd_Ld <= sr.rst_const.leg_len_lim[0])
        cmd_Ld = sr.rst_const.leg_len_lim[0];
    if (cmd_Ld >= sr.rst_const.leg_len_lim[1])
        cmd_Ld = sr.rst_const.leg_len_lim[1];
    ref.L_d = ramping_generate(&rg_Ld, cmd_Ld, 1, 1);
    double current_x[2 + 10] = {10, 1,
                                sss.x.s,
                                sss.x.d_s,
                                sss.x.phi,
                                sss.x.d_phi,
                                sss.x.theta_l_l,
                                sss.x.d_theta_l_l,
                                sss.x.theta_l_r,
                                sss.x.d_theta_l_r,
                                sss.x.theta_b,
                                sss.x.d_theta_b};
    restrict_cmd(&sr, target_v, target_w, ref.L_d, current_x, &ref.x_d.d_s_d, &ref.L_d, &ref.x_d.d_phi_d);
    //根据状态变量收力
    double e_x[2 + 10] = {10, 1,
                          sss.e_x.s,
                          sss.e_x.d_s,
                          sss.e_x.phi,
                          sss.e_x.d_phi,
                          sss.e_x.theta_l_l,
                          sss.e_x.d_theta_l_l,
                          sss.e_x.theta_l_r,
                          sss.e_x.d_theta_l_r,
                          sss.e_x.theta_b,
                          sss.e_x.d_theta_b};
    double ex_weight[10] = {0, 0, 0, 10, 20, 0, 20, 0, 230, 0};
    double F_wd = 0;
    for (int i = 0; i < 10; i++)
        F_wd += fabs(e_x[2 + i]) * ex_weight[i];
    F_wd += fabs(phy.pos_data.euler[2]) * 500;
    if ((sss.leg.left_l + sss.leg.right_l) > 0.5)
        F_wd *= 1 + (sss.leg.left_l + sss.leg.right_l);
    ref.Fadd[0] = -F_wd;
    ref.Fadd[1] = -F_wd;
    if (ref.L_d < 0.17)
    {
        ref.Fadd[0] = 0;
        ref.Fadd[1] = 0;
    }
    //防止高速时姿态发散
    if (fabs_u(current_x[2 + 1]) > 2.5 && src_ctrl.key.f_flag == 0)
    {
        double abs_gth = fabs_u(sss.leg.general_theta[0] + sss.leg.general_theta[1]);
        if (abs_gth > 1.5 && abs_gth < 3)
            ref.x_d.d_s_d *= (4.5 - 1.5 * abs_gth) / 3.0;
        else if (abs_gth > 3)
            ref.x_d.d_s_d *= 0;
    }
    //高速状态防止roll发散
    if (fabs_u(sss.x.d_s) > 2)
    {
        double rate = (fabs_u(phy.pos_data.euler[2])) * 5;
        if (rate > 1)
            rate = 1;
        ref.x_d.d_phi_d = ref.x_d.d_phi_d * (1 - rate);
        ref.x_d.d_s_d = ref.x_d.d_s_d * (1 - rate);
    }
    // scwl 云台先回正
    if (sys_s.body_state == LEG_DANGER || sys_s.body_state == LEG_ERROR || sys_s.device_state == CHASSIS_DEAD)
        to_gmb.cmd = 1;
    else
        to_gmb.cmd = 0;
    if (sys_s.body_state == BODY_DANGER || sys_s.body_state == BODY_ERROR_1 || sys_s.body_state == BODY_ERROR_2)
        to_gmb.cmd = 2;

    //平衡点ref 0.17--(-0.1) 0.26--(-0.07) 0.32--(-0.05) 0.36--(-0.03) 0.4--(-0.01) y=kx+b   k=(-0.01+0.1)/(0.4-0.17)=0.09/0.23 b=-0.01-3.6/2.3
    // if(sss.leg.left_l<0.2)
    ref.x_d.theta_l_l_d = sss.leg.left_l * 0.09 / 0.23 - 0.01 - 0.36 / 2.3;
    ref.x_d.theta_l_r_d = sss.leg.right_l * 0.09 / 0.23 - 0.01 - 0.36 / 2.3;
    //离地检测计时，前馈，收腿
    if (sys_s.body_state == OFF_GROUND && last_body_state != OFF_GROUND)
    {
        // vel_off_ground = current_x[2 + 1];
        acc_off_ground = (ctrl_output.u.Tlwl + ctrl_output.u.Tlwr) / 2;
    }
    last_body_state = sys_s.body_state;
    if (sys_s.body_state == OFF_GROUND)
    {
        ref.x_d.theta_l_l_d = 0;
        ref.x_d.theta_l_r_d = 0;
        // if (vel_off_ground < -0.05)
        // {
        //     ref.x_d.theta_l_l_d = 0.03;
        //     ref.x_d.theta_l_r_d = 0.03;
        // }
        // if (vel_off_ground > 0.05)
        // {
        //     ref.x_d.theta_l_l_d = -0.03;
        //     ref.x_d.theta_l_r_d = -0.03;
        // }
        if (acc_off_ground < -0.3 || acc_off_ground > 0.3)
        {
            ref.forawrd_feed.Tbll = acc_off_ground * (-600);
            ref.forawrd_feed.Tblr = acc_off_ground * (-600);
        }
        else
        {
            ref.forawrd_feed.Tbll = 0;
            ref.forawrd_feed.Tblr = 0;
        }
        off_ground_count = 300; //落地约0.3s计数
    }
    else
    {
        ref.forawrd_feed.Tbll = 0;
        ref.forawrd_feed.Tblr = 0;
        off_ground_count--;
        if (off_ground_count <= 0)
            off_ground_count = 0;
    }
    if (off_ground_count == 260) //落地后某个时间点
    {
        double subs = (cmd_Ld - 0.17) / 2;
        if (subs <= 0)
            subs = 0;
        cmd_Ld -= subs;
        if (cmd_Ld < sr.rst_const.leg_len_lim[0])
            cmd_Ld = sr.rst_const.leg_len_lim[0];
    }
    //防止劈叉闭环
    double delta_th = sss.leg.left_theta - sss.leg.right_theta;
    PID_calc(&pid_delta_theta, delta_th, 0);
    ref.forawrd_feed.Tbll = pid_delta_theta.out;
    ref.forawrd_feed.Tblr = -pid_delta_theta.out;

    // //跳跃指令

    cmd_count++;
}
/*********************************************************************************************************************************************/
/*********************************************************************************************************************************************/
void pcwl_get_cmd(void)
{
    if (src_ctrl.cm.state == DEVICE_NOT_CONNECTED || src_ctrl.rc.s[0] == 1 || src_ctrl.rc.s[0] == 0)
    {
        motor_shut_flag[6] = 1;
        cmd_Ld = 0.15;
    }
    else
        motor_shut_flag[6] = 0;
    if (cmd_count == 0)
    {
        srstr_init(&sr, 0.32, 0.32, 3.2, 0.37, 0.15);
        ramping_generator_init(&rg_v, 0.13);
        ramping_generator_init(&rg_w, 0.4);
        PID_init(&pid_phi, PID_POSITION, 3, 0.4, 1, 8, 0);
        PID_init(&pid_delta_theta, PID_POSITION, 16, 0, 0, 2, 0);
        ramping_generator_init(&rg_Ld, 0.0005);
        cmd_Ld = ref.L_d;
    }
    //自定义升级指令
    if (last_ctrl_flag == 0 && src_ctrl.key.ctrl_flag == 1)
    {
        if (user_rf.level == 10)
            user_rf.level = 1;
        else
            user_rf.level++;
    }
    last_ctrl_flag = src_ctrl.key.ctrl_flag;
    if (src_ctrl.key.z_flag)
        z_flag_count++;
    else
        z_flag_count = 0;
    if (z_flag_count >= 1500)
    {
        z_flag_count = 0;
        if (user_rf.type >= 3)
            user_rf.type = 0;
        else
            user_rf.type++;
    }
    double target_v = 0;
    double target_w = 0;
    //速度指令
    double cur_max_speed = sr.rst_const.max_speed * (((double)(user_rf.var.chassis_power_limit)) / 100.0);
    if ((src_ctrl.key.w_flag == 1 && src_ctrl.key.s_flag == 0) || src_ctrl.rc.ch[3] == 2)
        target_v = cur_max_speed;
    if ((src_ctrl.key.s_flag == 1 && src_ctrl.key.w_flag == 0) || src_ctrl.rc.ch[3] == 1)
        target_v = -cur_max_speed;
    if (target_v != 0)
        target_v_count = 1000;
    else
    {
        target_v_count--;
        if (target_v_count <= 0)
            target_v_count = 0;
    }
    if (target_v_count > 0 || motor_shut_flag[6] == 1 || sys_s.body_state == OFF_GROUND)
        ref.x_d.s_d = sss.x.s;
    //角速度指令
    ref.x_d.phi_d = sss.x.phi; //不锁
    if (src_ctrl.rc.ch[4] == 2)
        target_w = 0.9 * cur_max_speed / sys_const.Rl;
    if (src_ctrl.rc.ch[4] == 1 || src_ctrl.key.shift_flag)
        target_w = -0.9 * cur_max_speed / sys_const.Rl;
    //间歇性陀螺 200ms转 200ms停转
    if (target_w != 0)
        target_w_count++;
    else
        target_w_count = 0;
    if (target_w_count < 0)
        target_w = 0;
    if (target_w_count > 200)
        target_w_count = -200;
    target_w = ramping_generate(&rg_w, target_w, 1, 1);

    //没有角速度指令，底盘跟随
    if (target_w == 0)
    {
        spin_count--;
        if (spin_count <= 0)
            spin_count = 0;
        if (spin_count == 0)
        {
            // double phi_set = 0;
            double phi_set = 0;
            double phi_fbk_abs = yaw_motor.m.para.pos_fbk;
            target_w = -PID_calc_angle(&pid_phi, phi_fbk_abs, phi_set, -PI, PI);
        }
        else
        { //该情况即陀螺结束后的缓冲时间段，约0.3s
            target_w = sss.x.d_phi;
            target_v = sss.x.d_s;
        }
    }
    else
    { //正在陀螺
        spin_count = 300;
        double temp_pos = yaw_motor.m.para.pos_fbk - PI - PI / 4;
        if (temp_pos > PI)
            temp_pos -= 2 * PI;
        if (temp_pos < -PI)
            temp_pos += 2 * PI;
        target_v *= 0.3 * cos_u(temp_pos);
    }
    //超级电容加速指令
    if (last_c_flag == 0 && src_ctrl.key.c_flag == 1)
    {
        if (default_cap == SUPERCAP_ON)
            default_cap = SUPERCAP_OFF;
        else if (default_cap == SUPERCAP_OFF)
            default_cap = SUPERCAP_ON;
    }
    last_c_flag = src_ctrl.key.c_flag;
    cap.cap_cmd.mode = default_cap;
    if (src_ctrl.key.f_flag)
    {
        cap.cap_cmd.mode = SUPERCAP_ON;
        if (target_v > 0)
            target_v = sr.rst_const.max_speed;
        if (target_v < 0)
            target_v = -sr.rst_const.max_speed;
    }

    //腿长指令
    if (src_ctrl.rc.ch[2] == 2)
        cmd_Ld -= 0.0005;
    if (src_ctrl.rc.ch[2] == 1)
        cmd_Ld += 0.0005;
    if ((src_ctrl.key.a_flag == 1 && src_ctrl.key.d_flag == 0))
        cmd_Ld += 0.0005;
    if (src_ctrl.key.d_flag == 1 && src_ctrl.key.a_flag == 0)
        cmd_Ld -= 0.0005;
    if (src_ctrl.key.q_flag == 1)
        cmd_Ld = 0.24;
    if (src_ctrl.key.e_flag == 1)
        cmd_Ld = 0.17;
    if (src_ctrl.key.r_flag == 1 || src_ctrl.rc.s[0] == 2)
        cmd_Ld = ref.step.step_L_d;
    if (cmd_Ld <= sr.rst_const.leg_len_lim[0])
        cmd_Ld = sr.rst_const.leg_len_lim[0];
    if (cmd_Ld >= sr.rst_const.leg_len_lim[1])
        cmd_Ld = sr.rst_const.leg_len_lim[1];
    ref.L_d = ramping_generate(&rg_Ld, cmd_Ld, 1, 1);
    double current_x[2 + 10] = {10, 1,
                                sss.x.s,
                                sss.x.d_s,
                                sss.x.phi,
                                sss.x.d_phi,
                                sss.x.theta_l_l,
                                sss.x.d_theta_l_l,
                                sss.x.theta_l_r,
                                sss.x.d_theta_l_r,
                                sss.x.theta_b,
                                sss.x.d_theta_b};
    restrict_cmd(&sr, target_v, target_w, ref.L_d, current_x, &ref.x_d.d_s_d, &ref.L_d, &ref.x_d.d_phi_d);
    //防止高速时姿态发散
    if (fabs_u(current_x[2 + 1]) > 2.5)
    {
        if (fabs_u(sss.leg.general_theta[0] + sss.leg.general_theta[1]) > 0.6)
            ref.x_d.d_s_d = 0;
    }
    //高速状态防止roll发散
    if (fabs_u(sss.x.d_s) > 2)
    {
        double rate = (fabs_u(phy.pos_data.euler[2])) * 5;
        if (rate > 1)
            rate = 1;
        ref.x_d.d_phi_d = ref.x_d.d_phi_d * (1 - rate);
        ref.x_d.d_s_d = ref.x_d.d_s_d * (1 - rate);
    }
    //根据状态变量收力
    double ex_weight[10] = {0, 0, 0, 0, 7, 0, 7, 0, 100, 0};
    double F_wd = 0;
    for (int i = 0; i < 10; i++)
        F_wd += fabs(current_x[2 + i]) * ex_weight[i];
    ref.Fadd[0] = -F_wd;
    ref.Fadd[1] = -F_wd;
    //离地检测计时，前馈，收腿
    if (sys_s.body_state == OFF_GROUND && last_body_state != OFF_GROUND)
    {
        vel_off_ground = current_x[2 + 1];
        acc_off_ground = (ctrl_output.u.Tlwl + ctrl_output.u.Tlwr) / 2;
    }
    last_body_state = sys_s.body_state;
    if (sys_s.body_state == OFF_GROUND)
    {
        ref.x_d.theta_l_l_d = 0;
        ref.x_d.theta_l_r_d = 0;
        if (vel_off_ground < -0.05)
        {
            ref.x_d.theta_l_l_d = 0.1;
            ref.x_d.theta_l_r_d = 0.1;
        }
        if (vel_off_ground > 0.05)
        {
            ref.x_d.theta_l_l_d = -0.1;
            ref.x_d.theta_l_r_d = -0.1;
        }
        if (acc_off_ground < -0.3 || acc_off_ground > 0.3)
        {
            ref.forawrd_feed.Tbll = acc_off_ground * (-1600);
            ref.forawrd_feed.Tblr = acc_off_ground * (-1600);
        }
        else
        {
            ref.forawrd_feed.Tbll = 0;
            ref.forawrd_feed.Tblr = 0;
        }
        off_ground_count = 300; //落地约0.3s计数
    }
    else
    {
        ref.forawrd_feed.Tbll = 0;
        ref.forawrd_feed.Tblr = 0;
        off_ground_count--;
        if (off_ground_count <= 0)
            off_ground_count = 0;
    }
    if (off_ground_count == 260) //落地后某个时间点
    {
        double subs = (cmd_Ld - 0.17) / 2;
        if (subs <= 0)
            subs = 0;
        cmd_Ld -= subs;
        if (cmd_Ld < sr.rst_const.leg_len_lim[0])
            cmd_Ld = sr.rst_const.leg_len_lim[0];
    }
    //防止劈叉闭环
    double delta_th = sss.leg.left_theta - sss.leg.right_theta;
    PID_calc(&pid_delta_theta, delta_th, 0);
    ref.forawrd_feed.Tbll = pid_delta_theta.out;
    ref.forawrd_feed.Tblr = -pid_delta_theta.out;

    // //跳跃指令

    //
    to_gmb.cmd = 0;
    cmd_count++;
}
