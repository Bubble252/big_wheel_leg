#include "pcwl_ctrl.h"
#include "global_workspace.h"
#include "leg_mechanical.h"
#include "math_middleware.h"
#include "serialplot.h"
#include "bsp_dwt.h"

//并联5连杆轮腿底盘状态变量观测与滤波
void pcwl_obs(double dt)
{
    double left_phi1 = phy.motors_data.angle1_l;
    double left_phi2 = phy.motors_data.angle2_l;
    double d_left_phi1 = phy.motors_data.d_angle1_l;
    double d_left_phi2 = phy.motors_data.d_angle2_l;
    double right_phi1 = phy.motors_data.angle1_r;
    double right_phi2 = phy.motors_data.angle2_r;
    double d_right_phi1 = phy.motors_data.d_angle1_r;
    double d_right_phi2 = phy.motors_data.d_angle2_r;
    double L1a = sys_const.p_leg.L1a;
    double L2a = sys_const.p_leg.L2a;
    double L1u = sys_const.p_leg.L1u;
    double L2u = sys_const.p_leg.L2u;
    double L1d = sys_const.p_leg.L1d;
    double L2d = sys_const.p_leg.L2d;
    double m1u = sys_const.p_leg.m1u;
    double m2u = sys_const.p_leg.m2u;
    double m1d = sys_const.p_leg.m1d;
    double m2d = sys_const.p_leg.m2d;
    double lamda_1u = sys_const.p_leg.lamda_1u;
    double lamda_2u = sys_const.p_leg.lamda_2u;
    double lamda_1d = sys_const.p_leg.lamda_1d;
    double lamda_2d = sys_const.p_leg.lamda_2d;
    //左腿运动学
    leg_kinematics(left_phi1, left_phi2, L1a, L2a, L1u, L2u, L1d, L2d, m1u, m2u, m1d, m2d, lamda_1u, lamda_2u, lamda_1d, lamda_2d,
                   &sss.leg.left_l, &sss.leg.left_theta, sss.leg.left_Jf, sss.leg.left_Ji, sss.leg.left_Jmc_phi12, sss.leg.left_Jmc_ltheta);
    sss.leg.d_left_l = d_left_phi1 * sss.leg.left_Jf[2 + 0] + d_left_phi2 * sss.leg.left_Jf[2 + 1];
    sss.leg.d_left_theta = d_left_phi1 * sss.leg.left_Jf[2 + 2] + d_left_phi2 * sss.leg.left_Jf[2 + 3];
    //静态模型，不考虑惯性力
    support_force_calc(phy.motors_data.T1_l, phy.motors_data.T2_l, sss.leg.left_Ji, sss.leg.left_Jmc_ltheta,
                       sss.leg.s_leg.left_a_M, 0, 0, sss.leg.s_leg.left_ddtheta,
                       &(sss.leg.support_force.left_Tbl), &(sss.leg.support_force.left_F));
    //右腿运动学
    leg_kinematics(right_phi1, right_phi2, L1a, L2a, L1u, L2u, L1d, L2d, m1u, m2u, m1d, m2d, lamda_1u, lamda_2u, lamda_1d, lamda_2d,
                   &sss.leg.right_l, &sss.leg.right_theta, sss.leg.right_Jf, sss.leg.right_Ji, sss.leg.right_Jmc_phi12, sss.leg.right_Jmc_ltheta);
    sss.leg.d_right_l = d_right_phi1 * sss.leg.right_Jf[2 + 0] + d_right_phi2 * sss.leg.right_Jf[2 + 1];
    sss.leg.d_right_theta = d_right_phi1 * sss.leg.right_Jf[2 + 2] + d_right_phi2 * sss.leg.right_Jf[2 + 3];
    //静态模型，不考虑惯性力
    support_force_calc(phy.motors_data.T1_r, phy.motors_data.T2_r, sss.leg.right_Ji, sss.leg.right_Jmc_ltheta,
                       sss.leg.s_leg.right_a_M, 0, 0., sss.leg.s_leg.right_ddtheta,
                       &(sss.leg.support_force.right_Tbl), &(sss.leg.support_force.right_F));
    //最小腿长 最大摆角
    sss.leg.min_l = sss.leg.left_l;
    if (sss.leg.right_l < sss.leg.min_l)
        sss.leg.min_l = sss.leg.right_l;
    sss.leg.max_theta = fabs_u(sss.leg.left_theta);
    if (fabs(sss.leg.right_theta) > sss.leg.max_theta)
        sss.leg.max_theta = fabs(sss.leg.right_theta);

    /*******************************************************************************************************/
    /******************************************kalman filter***********************************************/
    double filtered_x[10] = {0};
    //(ds滤波)加速度计积分得到的机体预测速度(对速度做kalman滤波)
    double ds_l = phy.motors_data.d_theta_w_l * sys_const.Rw;
    double ds_r = phy.motors_data.d_theta_w_r * sys_const.Rw;
    double meas_ds = (ds_l + ds_r) / 2;
    double ds_minus = sss.x.d_s + phy.motion_data.accel_wc[0] * dt;
    double r_meas = 14;
    double q_minus = 1;
    filtered_x[1] = ds_minus + (q_minus / (q_minus + r_meas)) * (meas_ds - ds_minus);
    if (fabs_u(phy.motion_data.accel_wc[0]) > 27) //加速度超过陀螺仪量程
        filtered_x[1] = meas_ds;
    double d_phi_check = (ds_r - ds_l) / (sys_const.Rl * 2);
    if (fabs_u(d_phi_check - phy.pos_data.gyro[2]) > 0.4) //打滑检测
        filtered_x[1] = ds_minus;
    sss.x.d_s = filtered_x[1];
    // s
    // if (sys_s.body_state == BODY_OK)
    //     if (fabs_u(d_phi_check - phy.pos_data.gyro[2]) <= 0.4) //打滑检测
    sss.x.s += phy.motion_data.delta_s;
    // phi
    filtered_x[2] = phy.pos_data.euler[0];
    sss.x.phi = filtered_x[2];
    // d_phi
    filtered_x[3] = phy.pos_data.gyro[2];
    sss.x.d_phi = filtered_x[3];
    // theta_l 可观测变量不滤波
    filtered_x[4] = sss.leg.left_theta;
    sss.x.theta_l_l = filtered_x[4];
    // d_theta_l
    filtered_x[5] = sss.leg.d_left_theta;
    sss.x.d_theta_l_l = filtered_x[5];
    // theta_r 可观测变量不滤波
    filtered_x[6] = sss.leg.right_theta;
    sss.x.theta_l_r = filtered_x[6];
    // d_theta_r
    filtered_x[7] = sss.leg.d_right_theta;
    sss.x.d_theta_l_r = filtered_x[7];
    // theta_b
    filtered_x[8] = phy.pos_data.euler[1];
    sss.x.theta_b = filtered_x[8];
    // d_theta_b
    filtered_x[9] = phy.pos_data.gyro[1];
    sss.x.d_theta_b = filtered_x[9];
    // dll
    sss.x.dll = sss.leg.d_left_l;
    // dlr
    sss.x.dlr = sss.leg.d_right_l;
    //广义俯仰角
    sss.leg.general_theta[0] = sss.leg.left_theta + sss.x.theta_b;
    sss.leg.general_theta[1] = sss.leg.right_theta + sss.x.theta_b;
    if (fabs_u(sss.leg.general_theta[0]) >= 0.1)
        sss.leg.general_theta_integral[0] += dt * sss.leg.general_theta[0];
    else
        sss.leg.general_theta_integral[0] = 0;
    if (fabs_u(sss.leg.general_theta[1]) >= 0.1)
        sss.leg.general_theta_integral[1] += dt * sss.leg.general_theta[1];
    else
        sss.leg.general_theta_integral[1] = 0;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
//线性模型控制的变量结构体
typedef struct
{
    pid_type_def pid_leg_average;
    pid_type_def pid_roll;
    uint32_t count;
    uint32_t dwt_count;
} pcwl_hander1_v;
pcwl_hander1_v p_h1_v = {.count = 0, .dwt_count = 0};
//线性模型控制
void pcwl_hander1(double dt)
{
    if (p_h1_v.count == 0)
    {
        PID_init(&p_h1_v.pid_leg_average, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&p_h1_v.pid_roll, PID_POSITION, 2000, 0, 60000, 600, 50);
    }
    double delta_t = DWT_GetDeltaT(&(p_h1_v.dwt_count));
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&p_h1_v.pid_leg_average);
        PID_clear(&p_h1_v.pid_roll);
    }
    /*****************************************************/
    double left_l = sss.leg.left_l;
    double right_l = sss.leg.right_l;
    // get X
    double x[2 + 10] = {10, 1,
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
    // ref set
    double x_ref[2 + 10] = {10, 1,
                            ref.x_d.s_d,
                            ref.x_d.d_s_d,
                            ref.x_d.phi_d,
                            ref.x_d.d_phi_d,
                            ref.x_d.theta_l_l_d,
                            ref.x_d.d_theta_l_l_d,
                            ref.x_d.theta_l_r_d,
                            ref.x_d.d_theta_l_r_d,
                            ref.x_d.theta_b_d,
                            ref.x_d.d_theta_b_d};
    double u[2 + 4] = {4, 1, 0, 0, 0, 0};
    double x_e[2 + 10] = {10, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    double *K = sys_const.K_p.K0;
    //根据最小腿长选择控制矩阵
    double min_l = left_l;
    if (right_l > left_l)
        min_l = right_l;
    if (min_l <= 0.2 && min_l >= 0)
        K = sys_const.K_p.K0;
    if (min_l <= 0.3 && min_l > 0.2)
        K = sys_const.K_p.K1;
    if (min_l <= 0.5 && min_l > 0.3)
        K = sys_const.K_p.K2;

    mat_subtract_u(x_ref, x, x_e);
    sss.e_x.s = x_e[2 + 0];
    sss.e_x.d_s = x_e[2 + 1];
    sss.e_x.phi = x_e[2 + 2];
    sss.e_x.d_phi = x_e[2 + 3];
    sss.e_x.theta_l_l = x_e[2 + 4];
    sss.e_x.d_theta_l_l = x_e[2 + 5];
    sss.e_x.theta_l_r = x_e[2 + 6];
    sss.e_x.d_theta_l_r = x_e[2 + 7];
    sss.e_x.theta_b = x_e[2 + 8];
    sss.e_x.d_theta_b = x_e[2 + 9];

    if (x_e[2 + 2] > PI)
        x_e[2 + 2] -= PI;
    if (x_e[2 + 2] < -PI)
        x_e[2 + 2] += PI;
    mat_multiply_u(K, x_e, u);
    ctrl_output.u.Tlwl = u[2 + 0] + ref.forawrd_feed.Tlwl;
    ctrl_output.u.Tlwr = u[2 + 1] + ref.forawrd_feed.Tlwr;
    ctrl_output.u.Tbll = u[2 + 2] + ref.forawrd_feed.Tbll;
    ctrl_output.u.Tblr = u[2 + 3] + ref.forawrd_feed.Tblr;
    //腿部力控
    double left_Fout = 0;
    double right_Fout = 0;
    double l_average = (left_l + right_l) / 2;
    double pid_leg_out = PID_calc(&p_h1_v.pid_leg_average, l_average, ref.L_d);
    double pid_roll_out = PID_calc_din(&p_h1_v.pid_roll, phy.pos_data.euler[2], phy.pos_data.gyro[0] * dt, ref.psi_d);
    double Fi = ref.Fi_k * sss.x.d_s * sss.x.d_phi;
    double Fg = ref.Fg / 2;
    double l_Fa = ref.Fadd[0];
    double r_Fa = ref.Fadd[1];
    left_Fout = Fg - Fi + pid_leg_out + pid_roll_out + l_Fa;
    right_Fout = Fg + Fi + pid_leg_out - pid_roll_out + r_Fa;
    // x轴y轴力的前馈
    double left_F_f = -cos_u(sss.leg.left_theta) * ref.forawrd_feed.Fyl - sin_u(sss.leg.left_theta) * ref.forawrd_feed.Fxl;
    double left_T_f = (sin_u(sss.leg.left_theta) * ref.forawrd_feed.Fyl - cos_u(sss.leg.left_theta) * ref.forawrd_feed.Fxl) * left_l;
    left_Fout += left_F_f;
    ctrl_output.u.Tbll += left_T_f;
    double right_F_f = -cos_u(sss.leg.right_theta) * ref.forawrd_feed.Fyr - sin_u(sss.leg.right_theta) * ref.forawrd_feed.Fxr;
    double right_T_f = (sin_u(sss.leg.right_theta) * ref.forawrd_feed.Fyr - cos_u(sss.leg.right_theta) * ref.forawrd_feed.Fxr) * right_l;
    right_Fout += right_F_f;
    ctrl_output.u.Tblr += right_T_f;
    //计算输出
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(left_Fout, ctrl_output.u.Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(right_Fout, ctrl_output.u.Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1;
    ctrl_output.motors_cmd.Tbll2 = Tbll2;
    ctrl_output.motors_cmd.Tblr1 = Tblr1;
    ctrl_output.motors_cmd.Tblr2 = Tblr2;
    ctrl_output.motors_cmd.Tlwl = ctrl_output.u.Tlwl;
    ctrl_output.motors_cmd.Tlwr = ctrl_output.u.Tlwr;
    /*****************************************************/
    p_h1_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_theta_l;
    pid_type_def pid_theta_r;
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
    double Fadd;
} pcwl_hander2_v;
pcwl_hander2_v p_h2_v = {.count = 0, .dwt_count = 0};
//离地处理
void pcwl_hander2(double dt)
{
    if (p_h2_v.count == 0)
    {
        PID_init(&p_h2_v.pid_theta_l, PID_POSITION, 32, 0, 8, 10, 1);
        PID_init(&p_h2_v.pid_theta_r, PID_POSITION, 32, 0, 8, 10, 1);
        PID_init(&p_h2_v.pid_leg_len_l, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&p_h2_v.pid_leg_len_r, PID_POSITION, 2400, 0, 72000, 500, 50);
    }
    double delta_t = DWT_GetDeltaT(&(p_h2_v.dwt_count));
    p_h2_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&p_h2_v.pid_theta_l);
        PID_clear(&p_h2_v.pid_theta_l);
        PID_clear(&p_h2_v.pid_leg_len_l);
        PID_clear(&p_h2_v.pid_leg_len_r);
        p_h2_v.sustain_time = 0;
    }
    /*****************************************************/
    double left_l = sss.leg.left_l;
    double right_l = sss.leg.right_l;
    double left_theta = sss.leg.left_theta;
    double right_theta = sss.leg.right_theta;
    double d_left_l = sss.leg.d_left_l;
    double d_right_l = sss.leg.d_right_l;
    double d_left_theta = sss.leg.d_left_theta;
    double d_right_theta = sss.leg.d_right_theta;
    double target_thetal = ref.x_d.theta_l_l_d - sss.x.theta_b;
    double target_thetar = ref.x_d.theta_l_r_d - sss.x.theta_b;
    if (target_thetal < -0.1)
        target_thetal = -0.1;
    if (target_thetal > 0.1)
        target_thetal = 0.1;
    if (target_thetar < -0.1)
        target_thetar = -0.1;
    if (target_thetar > 0.1)
        target_thetar = 0.1;
    PID_calc_angle_din(&p_h2_v.pid_theta_l, left_theta, d_left_theta * dt, target_thetal, -PI, PI);
    PID_calc_angle_din(&p_h2_v.pid_theta_r, right_theta, d_right_theta * dt, target_thetar, -PI, PI);
    double roll_conp = phy.pos_data.euler[2] * sys_const.Rl * 2;
    if (roll_conp > 0.4)
        roll_conp = 0.4;
    if (roll_conp < -0.4)
        roll_conp = -0.4;
    PID_calc_din(&p_h2_v.pid_leg_len_l, left_l, d_left_l * dt, ref.L_d - 0.5 * roll_conp);
    PID_calc_din(&p_h2_v.pid_leg_len_r, right_l, d_right_l * dt, ref.L_d + 0.5 * roll_conp);
    double Tbll = p_h2_v.pid_theta_l.out;
    double Tblr = p_h2_v.pid_theta_r.out;

    double Fout_l = p_h2_v.pid_leg_len_l.out + ref.Fg / 2 + ref.Fadd[0];
    double Fout_r = p_h2_v.pid_leg_len_r.out + ref.Fg / 2 + ref.Fadd[1];
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(Fout_l, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(Fout_r, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1;
    ctrl_output.motors_cmd.Tbll2 = Tbll2;
    ctrl_output.motors_cmd.Tblr1 = Tblr1;
    ctrl_output.motors_cmd.Tblr2 = Tblr2;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    p_h2_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
    double Fadd;
} pcwl_hander3_v;
pcwl_hander3_v p_h3_v = {.count = 0, .dwt_count = 0};
//蹲下状态启动
void pcwl_hander3(double dt)
{
    if (p_h3_v.count == 0)
    {
    }
    double delta_t = DWT_GetDeltaT(&(p_h3_v.dwt_count));
    p_h3_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        p_h3_v.sustain_time = 0;
    }
    /*****************************************************/
    /*****************************************************/
    p_h3_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_leg_len[2];
    uint32_t count;
    uint32_t dwt_count;
} pcwl_hander4_v;
pcwl_hander4_v p_h4_v = {.count = 0, .dwt_count = 0};
//无位移闭环模型控制(用于跳跃) 无roll轴闭环
void pcwl_hander4(double dt)
{
    if (p_h4_v.count == 0)
    {
        PID_init(&p_h4_v.pid_leg_len[0], PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&p_h4_v.pid_leg_len[1], PID_POSITION, 2400, 0, 72000, 500, 50);
    }
    double delta_t = DWT_GetDeltaT(&(p_h4_v.dwt_count));
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&p_h4_v.pid_leg_len[0]);
        PID_clear(&p_h4_v.pid_leg_len[1]);
    }
    /*****************************************************/
    double left_l = sss.leg.left_l;
    double right_l = sss.leg.right_l;
    // get X
    double x[2 + 10] = {10, 1,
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
    // ref set
    double x_ref[2 + 10] = {10, 1,
                            sss.x.s,
                            sss.x.d_s,
                            ref.x_d.phi_d,
                            ref.x_d.d_phi_d,
                            ref.x_d.theta_l_l_d,
                            ref.x_d.d_theta_l_l_d,
                            ref.x_d.theta_l_r_d,
                            ref.x_d.d_theta_l_r_d,
                            ref.x_d.theta_b_d,
                            ref.x_d.d_theta_b_d};
    double u[2 + 4] = {4, 1, 0, 0, 0, 0};
    double x_e[2 + 10] = {10, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    double *K = sys_const.K_p.K0;
    //根据最小腿长选择控制矩阵
    double min_l = left_l;
    if (right_l > left_l)
        min_l = right_l;
    if (min_l <= 0.2 && min_l >= 0)
        K = sys_const.K_p.K0;
    if (min_l <= 0.3 && min_l > 0.2)
        K = sys_const.K_p.K1;
    if (min_l <= 0.5 && min_l > 0.3)
        K = sys_const.K_p.K2;

    mat_subtract_u(x_ref, x, x_e);
    sss.e_x.s = x_e[2 + 0];
    sss.e_x.d_s = x_e[2 + 1];
    sss.e_x.phi = x_e[2 + 2];
    sss.e_x.d_phi = x_e[2 + 3];
    sss.e_x.theta_l_l = x_e[2 + 4];
    sss.e_x.d_theta_l_l = x_e[2 + 5];
    sss.e_x.theta_l_r = x_e[2 + 6];
    sss.e_x.d_theta_l_r = x_e[2 + 7];
    sss.e_x.theta_b = x_e[2 + 8];
    sss.e_x.d_theta_b = x_e[2 + 9];

    if (x_e[2 + 2] > PI)
        x_e[2 + 2] -= PI;
    if (x_e[2 + 2] < -PI)
        x_e[2 + 2] += PI;
    mat_multiply_u(K, x_e, u);
    ctrl_output.u.Tlwl = u[2 + 0] + ref.forawrd_feed.Tlwl;
    ctrl_output.u.Tlwr = u[2 + 1] + ref.forawrd_feed.Tlwr;
    ctrl_output.u.Tbll = u[2 + 2] + ref.forawrd_feed.Tbll;
    ctrl_output.u.Tblr = u[2 + 3] + ref.forawrd_feed.Tblr;
    //腿部力控
    double left_Fout = 0;
    double right_Fout = 0;
    double pid_leg_out[2] = {0};
    pid_leg_out[0] = PID_calc(&p_h4_v.pid_leg_len[0], left_l, ref.L_d);
    pid_leg_out[1] = PID_calc(&p_h4_v.pid_leg_len[1], right_l, ref.L_d);
    double Fi = ref.Fi_k * sss.x.d_s * sss.x.d_phi;
    double Fg = ref.Fg / 2;
    double l_Fa = ref.Fadd[0];
    double r_Fa = ref.Fadd[1];
    left_Fout = Fg - Fi + pid_leg_out[0] + l_Fa;
    right_Fout = Fg + Fi + pid_leg_out[1] + r_Fa;

    double jump_lF = 0, jump_lT = 0, jump_rF = 0, jump_rT = 0;
    if (ref.jump_flag)
    {
        jump_lF = (cos_u(sss.x.theta_l_l)) * ref.F_jump;
        jump_lT = (-sin_u(sss.x.theta_l_l)) * ref.F_jump * left_l;
        jump_rF = (cos_u(sss.x.theta_l_r)) * ref.F_jump;
        jump_rT = (-sin_u(sss.x.theta_l_r)) * ref.F_jump * right_l;
    }
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(left_Fout + jump_lF, ctrl_output.u.Tbll + jump_lT, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(right_Fout + jump_rF, ctrl_output.u.Tblr + jump_rT, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1;
    ctrl_output.motors_cmd.Tbll2 = Tbll2;
    ctrl_output.motors_cmd.Tblr1 = Tblr1;
    ctrl_output.motors_cmd.Tblr2 = Tblr2;
    ctrl_output.motors_cmd.Tlwl = ctrl_output.u.Tlwl;
    ctrl_output.motors_cmd.Tlwr = ctrl_output.u.Tlwr;
    /*****************************************************/
    p_h4_v.count++;
}
