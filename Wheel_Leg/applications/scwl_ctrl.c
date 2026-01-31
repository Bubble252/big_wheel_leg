#include "scwl_ctrl.h"
#include "global_workspace.h"
#include "leg_mechanical.h"
#include "math_middleware.h"
#include "serialplot.h"
#include "bsp_dwt.h"
void scwl_obs(double dt)
{
    double left_phi1 = phy.motors_data.angle1_l;
    double left_phi2 = phy.motors_data.angle2_l;
    double d_left_phi1 = phy.motors_data.d_angle1_l;
    double d_left_phi2 = phy.motors_data.d_angle2_l;
    double right_phi1 = phy.motors_data.angle1_r;
    double right_phi2 = phy.motors_data.angle2_r;
    double d_right_phi1 = phy.motors_data.d_angle1_r;
    double d_right_phi2 = phy.motors_data.d_angle2_r;
    double theta1 = sys_const.s_leg.theta1;
    double d2 = sys_const.s_leg.d2;
    double d3 = sys_const.s_leg.d3;
    double d4 = sys_const.s_leg.d4;
    double d5 = sys_const.s_leg.d5;
    double Lu = sys_const.s_leg.Lu;
    double Ld = sys_const.s_leg.Ld;
    double mLu = sys_const.s_leg.mLu;
    double mLd = sys_const.s_leg.mLd;
    double lamda_OB = sys_const.s_leg.lamda_OB;
    double lamda_BC = sys_const.s_leg.lamda_BC;
    double theta3 = sys_const.s_leg.theta3;
    double OS0 = sys_const.s_leg.OS0;
    double BS1 = sys_const.s_leg.BS1;
    // left leg
    leg_kinematics_2(left_phi1, left_phi2, theta1, d2, d3, d4, d5, Lu, Ld, mLu, mLd, lamda_OB, lamda_BC, theta3, OS0, BS1,
                     &sss.leg.left_l, &sss.leg.left_theta, &sss.leg.left_xmc, &sss.leg.left_ymc, sss.leg.left_Jf, sss.leg.left_Ji,
                     sss.leg.left_Jmc_phi12, sss.leg.left_Jmc_ltheta,
                     sss.leg.left_Js0_phi12, sss.leg.left_Js1_phi12, sss.leg.left_Js0_ltheta, sss.leg.left_Js1_ltheta,
                     &sss.leg.left_S0S1, &sss.leg.left_phi_s);
    sss.leg.d_left_l = d_left_phi1 * sss.leg.left_Jf[2 + 0] + d_left_phi2 * sss.leg.left_Jf[2 + 1];
    sss.leg.d_left_theta = d_left_phi1 * sss.leg.left_Jf[2 + 2] + d_left_phi2 * sss.leg.left_Jf[2 + 3];
    double ll = sss.leg.left_l;
    double BC = Ld;
    double OB = Lu;
    sss.leg.s_leg.left_phi_M = acos_u((ll * ll + BC * BC - OB * OB) / (2 * ll * BC)) - PI / 2 + sss.leg.left_theta + phy.pos_data.euler[1];
    if (sss.leg.s_leg.left_phi_M > PI)
        sss.leg.s_leg.left_phi_M -= 2 * PI;
    if (sss.leg.s_leg.left_phi_M < -PI)
        sss.leg.s_leg.left_phi_M += 2 * PI;
    double cM_l = cos_u(-sss.leg.s_leg.left_phi_M);
    double sM_l = sin_u(-sss.leg.s_leg.left_phi_M);
    // bM R=[cM,-sM;
    //       sM,cM]
    sss.leg.s_leg.left_a_M[0] = phy.leg_accel.left_accel[0] * cM_l + phy.leg_accel.left_accel[1] * (-sM_l);
    sss.leg.s_leg.left_a_M[1] = phy.leg_accel.left_accel[0] * sM_l + phy.leg_accel.left_accel[1] * (cM_l)-sys_const.g;
    sss.leg.s_leg.left_a_M[0] -= phy.motion_data.accel_wc[0];
    sss.leg.s_leg.left_a_M[1] -= phy.motion_data.accel_wc[2];
    ddtheta_ddl_calc(sss.leg.left_l, sss.leg.left_theta, sss.leg.s_leg.left_a_M, &(sss.leg.s_leg.left_ddtheta), &(sss.leg.s_leg.left_ddl));
    // support_force_calc(phy.motors_data.T1_l, phy.motors_data.T2_l, sss.leg.left_Ji, sss.leg.left_Jmc_ltheta,
    //                    sss.leg.s_leg.left_a_M, sys_const.ml, 0.01, sss.leg.s_leg.left_ddtheta,
    //                    &(sss.leg.support_force.left_Tbl), &(sss.leg.support_force.left_F));//考虑惯性力，但是不稳定
    support_force_calc(phy.motors_data.T1_l, phy.motors_data.T2_l, sss.leg.left_Ji, sss.leg.left_Jmc_ltheta,
                       sss.leg.s_leg.left_a_M, 0, 0, 0,
                       &(sss.leg.support_force.left_Tbl), &(sss.leg.support_force.left_F)); //不考虑惯性力
    //  right leg
    leg_kinematics_2(right_phi1, right_phi2, theta1, d2, d3, d4, d5, Lu, Ld, mLu, mLd, lamda_OB, lamda_BC, theta3, OS0, BS1,
                     &sss.leg.right_l, &sss.leg.right_theta, &sss.leg.right_xmc, &sss.leg.right_ymc, sss.leg.right_Jf, sss.leg.right_Ji,
                     sss.leg.right_Jmc_phi12, sss.leg.right_Jmc_ltheta,
                     sss.leg.right_Js0_phi12, sss.leg.right_Js1_phi12, sss.leg.right_Js0_ltheta, sss.leg.right_Js1_ltheta,
                     &sss.leg.right_S0S1, &sss.leg.right_phi_s);
    sss.leg.d_right_l = d_right_phi1 * sss.leg.right_Jf[2 + 0] + d_right_phi2 * sss.leg.right_Jf[2 + 1];
    sss.leg.d_right_theta = d_right_phi1 * sss.leg.right_Jf[2 + 2] + d_right_phi2 * sss.leg.right_Jf[2 + 3];
    double lr = sss.leg.right_l;
    sss.leg.s_leg.right_phi_M = acos_u((lr * lr + BC * BC - OB * OB) / (2 * lr * BC)) - PI / 2 + sss.leg.right_theta + phy.pos_data.euler[1];
    if (sss.leg.s_leg.right_phi_M > PI)
        sss.leg.s_leg.right_phi_M -= 2 * PI;
    if (sss.leg.s_leg.right_phi_M < -PI)
        sss.leg.s_leg.right_phi_M += 2 * PI;
    double cM_r = cos_u(-sss.leg.s_leg.right_phi_M);
    double sM_r = sin_u(-sss.leg.s_leg.right_phi_M);
    sss.leg.s_leg.right_a_M[0] = phy.leg_accel.right_accel[0] * cM_r + phy.leg_accel.right_accel[1] * (-sM_r);
    sss.leg.s_leg.right_a_M[1] = phy.leg_accel.right_accel[0] * sM_r + phy.leg_accel.right_accel[1] * (cM_r)-sys_const.g;
    sss.leg.s_leg.right_a_M[0] -= phy.motion_data.accel_wc[0];
    sss.leg.s_leg.right_a_M[1] -= phy.motion_data.accel_wc[2];
    ddtheta_ddl_calc(sss.leg.right_l, sss.leg.right_theta, sss.leg.s_leg.right_a_M, &(sss.leg.s_leg.right_ddtheta), &(sss.leg.s_leg.right_ddl));
    // support_force_calc(phy.motors_data.T1_r, phy.motors_data.T2_r, sss.leg.right_Ji, sss.leg.right_Jmc_ltheta,
    //                    sss.leg.s_leg.right_a_M, sys_const.ml, 0.01, sss.leg.s_leg.right_ddtheta,
    //                    &(sss.leg.support_force.right_Tbl), &(sss.leg.support_force.right_F));//考虑惯性力，但是不稳定
    support_force_calc(phy.motors_data.T1_r, phy.motors_data.T2_r, sss.leg.right_Ji, sss.leg.right_Jmc_ltheta,
                       sss.leg.s_leg.right_a_M, 0, 0, 0,
                       &(sss.leg.support_force.right_Tbl), &(sss.leg.support_force.right_F)); //不考虑惯性力
    //最小腿长 最大摆角
    sss.leg.min_l = sss.leg.left_l;
    if (sss.leg.right_l < sss.leg.min_l)
        sss.leg.min_l = sss.leg.right_l;
    sss.leg.max_theta = fabs_u(sss.leg.left_theta);
    if (fabs(sss.leg.right_theta) > sss.leg.max_theta)
        sss.leg.max_theta = fabs(sss.leg.right_theta);
    /*******************************************************************************************************/
    /*******************************two ways to get spring conpensation**************************************/
    /********************calculate with spring length(press presentage) and spring angle with x axis*******************/
    //............
    /**************************************************meassured by hand*************************************************/
    // polyfit a=272.468426176600 b=-171.549751276956 c=17.1170131896563
    double T_cpst_l = 272.4684261766 * sss.leg.left_l * sss.leg.left_l - 171.549751276956 * sss.leg.left_l + 17.1170131896563;
    double T_cpst_r = 272.4684261766 * sss.leg.right_l * sss.leg.right_l - 171.549751276956 * sss.leg.right_l + 17.1170131896563;
    //氮气弹簧的等效输出力
    sss.conpensation.T1_l = -T_cpst_l;
    sss.conpensation.T2_l = -T_cpst_l;
    sss.conpensation.T1_r = -T_cpst_r;
    sss.conpensation.T2_r = -T_cpst_r;
    // // debug 取消氮气弹簧补偿
    // sss.conpensation.T1_l = -0;
    // sss.conpensation.T2_l = -0;
    // sss.conpensation.T1_r = -0;
    // sss.conpensation.T2_r = -0;
    /*******************************************************************************************************/
    /******************************************kalman filter***********************************************/
    double filtered_x[12] = {0};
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
    if (sys_s.body_state == BODY_OK)
        if (fabs_u(d_phi_check - phy.pos_data.gyro[2]) <= 0.4) //打滑检测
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
    // double meas_dthl = sss.leg.d_left_theta;
    // double ddthl_bias = -1.8; //求解角加速度时的误差
    // double ddthl = sss.leg.s_leg.left_ddtheta - ddthl_bias;
    // double minus_dthl = sss.x.d_theta_l_l + ddthl * dt;
    // double r_meas_dthl = 10;
    // double q_minus_dthl = 1;
    // filtered_x[5] = minus_dthl + (q_minus_dthl / (q_minus_dthl + r_meas_dthl)) * (meas_dthl - minus_dthl);
    // if (fabs_u(ddthl) > 150) //角加速度太大不滤波
    //     filtered_x[5] = meas_dthl;
    // sss.x.d_theta_l_l = filtered_x[5];
    sss.x.d_theta_l_l = sss.leg.d_left_theta;
    // theta_r 可观测变量不滤波
    filtered_x[6] = sss.leg.right_theta;
    sss.x.theta_l_r = filtered_x[6];
    // d_theta_r
    // double meas_dthr = sss.leg.d_right_theta;
    // double ddthr_bias = 0.75; //求解角加速度时的误差
    // double ddthr = sss.leg.s_leg.right_ddtheta - ddthr_bias;
    // double minus_dthr = sss.x.d_theta_l_r + ddthr * dt;
    // double r_meas_dthr = 10;
    // double q_minus_dthr = 1;
    // filtered_x[7] = minus_dthr + (q_minus_dthr / (q_minus_dthr + r_meas_dthr)) * (meas_dthr - minus_dthr);
    // if (fabs_u(ddthr) > 150) //角加速度太大不滤波
    //     filtered_x[7] = meas_dthr;
    // sss.x.d_theta_l_r = filtered_x[7];
    sss.x.d_theta_l_r = sss.leg.d_right_theta;
    // theta_b
    filtered_x[8] = phy.pos_data.euler[1];
    sss.x.theta_b = filtered_x[8];
    // d_theta_b
    filtered_x[9] = phy.pos_data.gyro[1];
    sss.x.d_theta_b = filtered_x[9];
    // dll
    double meas_dll = sss.leg.d_left_l;
    double ddll_bias = -1; //求解角加速度时的误差
    double ddll = sss.leg.s_leg.left_ddl - ddll_bias;
    double minus_dll = sss.x.dll + ddll * dt;
    double r_meas_dll = 10;
    double q_minus_dll = 1;
    filtered_x[10] = minus_dll + (q_minus_dll / (q_minus_dll + r_meas_dll)) * (meas_dll - minus_dll);
    if (fabs_u(sss.leg.s_leg.left_ddl > 40))
        filtered_x[10] = meas_dll;
    sss.x.dll = filtered_x[10];
    // dlr
    double meas_dlr = sss.leg.d_right_l;
    double ddlr_bias = -1; //求解角加速度时的误差
    double ddlr = sss.leg.s_leg.right_ddl - ddlr_bias;
    double minus_dlr = sss.x.dlr + ddlr * dt;
    double r_meas_dlr = 10;
    double q_minus_dlr = 1;
    filtered_x[11] = minus_dlr + (q_minus_dlr / (q_minus_dlr + r_meas_dlr)) * (meas_dlr - minus_dlr);
    if (fabs_u(sss.leg.s_leg.right_ddl > 40))
        filtered_x[11] = meas_dlr;
    sss.x.dlr = filtered_x[11];

    //广义俯仰角
    sss.leg.general_theta[0] = sss.leg.left_theta + sss.x.theta_b;
    sss.leg.general_theta[1] = sss.leg.right_theta + sss.x.theta_b;
    //腿部xy坐标
    sss.leg.xy_l[0] = -sin_u(sss.leg.left_theta) * sss.leg.left_l;
    sss.leg.xy_l[1] = -cos_u(sss.leg.left_theta) * sss.leg.left_l;
    sss.leg.xy_r[0] = -sin_u(sss.leg.right_theta) * sss.leg.right_l;
    sss.leg.xy_r[1] = -cos_u(sss.leg.right_theta) * sss.leg.right_l;
    sss.leg.vel_xy_l[0] = -sin_u(sss.leg.left_theta) * sss.leg.d_left_l + (sss.leg.d_left_theta * sss.leg.left_l) * (-cos_u(sss.leg.left_theta));
    sss.leg.vel_xy_l[1] = -cos_u(sss.leg.left_theta) * sss.leg.d_left_l + (sss.leg.d_left_theta * sss.leg.left_l) * sin_u(sss.leg.left_theta);
    sss.leg.vel_xy_r[0] = -sin_u(sss.leg.right_theta) * sss.leg.d_right_l + (sss.leg.d_right_theta * sss.leg.right_l) * (-cos_u(sss.leg.right_theta));
    sss.leg.vel_xy_r[1] = -cos_u(sss.leg.right_theta) * sss.leg.d_right_l + (sss.leg.d_right_theta * sss.leg.right_l) * sin_u(sss.leg.right_theta);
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
} scwl_hander1_v;
scwl_hander1_v s_h1_v = {.count = 0, .dwt_count = 0};
//线性模型控制
void scwl_hander1(double dt)
{
    if (s_h1_v.count == 0)
    {
        PID_init(&s_h1_v.pid_leg_average, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h1_v.pid_roll, PID_POSITION, 2000, 0, 60000, 600, 50);
    }
    double delta_t = DWT_GetDeltaT(&(s_h1_v.dwt_count));
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&s_h1_v.pid_leg_average);
        PID_clear(&s_h1_v.pid_roll);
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
    double *K = sys_const.K_s.K0;
    //根据最小腿长选择控制矩阵
    double min_l = left_l;
    if (right_l > left_l)
        min_l = right_l;
    if (min_l <= 0.18 && min_l >= 0)
        K = sys_const.K_s.K0;
    if (min_l <= 0.24 && min_l >= 0.18)
        K = sys_const.K_s.K3;
    if (min_l <= 0.32 && min_l > 0.24)
        K = sys_const.K_s.K1;
    if (min_l <= 0.5 && min_l > 0.32)
        K = sys_const.K_s.K2;
    mat_subtract_u(x_ref, x, x_e);
    if (x_e[2 + 2] > PI)
        x_e[2 + 2] -= PI;
    if (x_e[2 + 2] < -PI)
        x_e[2 + 2] += PI;
    //根据腿长和摆角计算前馈
    if (x_e[2 + 4] < 0)
        ref.forawrd_feed.Tlwl = -fabs_u(x_e[2 + 4]) * (-3);
    else if (x_e[2 + 4] > 0)
        ref.forawrd_feed.Tlwl = fabs_u(x_e[2 + 4]) * (3);
    else
        ref.forawrd_feed.Tlwl = 0;
    if (x_e[2 + 6] < 0)
        ref.forawrd_feed.Tlwr = -fabs_u(x_e[2 + 6]) * (-3);
    else if (x_e[2 + 6] > 0)
        ref.forawrd_feed.Tlwr = fabs_u(x_e[2 + 6]) * (3);
    else
        ref.forawrd_feed.Tlwr = 0;
    mat_multiply_u(K, x_e, u);
    ctrl_output.u.Tlwl = u[2 + 0] + ref.forawrd_feed.Tlwl;
    ctrl_output.u.Tlwr = u[2 + 1] + ref.forawrd_feed.Tlwr;
    ctrl_output.u.Tbll = u[2 + 2] + ref.forawrd_feed.Tbll;
    ctrl_output.u.Tblr = u[2 + 3] + ref.forawrd_feed.Tblr;
    //腿部力控
    double left_Fout = 0;
    double right_Fout = 0;
    double l_average = (left_l + right_l) / 2;
    double pid_leg_out = PID_calc(&s_h1_v.pid_leg_average, l_average, ref.L_d);
    double pid_roll_out = PID_calc_din(&s_h1_v.pid_roll, phy.pos_data.euler[2], phy.pos_data.gyro[0] * dt, ref.psi_d);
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
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = ctrl_output.u.Tlwl;
    ctrl_output.motors_cmd.Tlwr = ctrl_output.u.Tlwr;

    /*****************************************************/
    s_h1_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_theta_l[2]; //角度环+速度环
    pid_type_def pid_theta_r[2]; //角度环+速度环
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
    double Fadd;
} scwl_hander2_v;
scwl_hander2_v s_h2_v = {.count = 0, .dwt_count = 0};
//离地处理
void scwl_hander2(double dt)
{
    if (s_h2_v.count == 0)
    {
        PID_init(&s_h2_v.pid_leg_len_l, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h2_v.pid_leg_len_r, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h2_v.pid_theta_l[0], PID_POSITION, 25, 0, 0, 400, 1);
        PID_init(&s_h2_v.pid_theta_r[0], PID_POSITION, 25, 0, 0, 400, 1);
        PID_init(&s_h2_v.pid_theta_l[1], PID_POSITION, 20, 0, 0, 90, 1);
        PID_init(&s_h2_v.pid_theta_r[1], PID_POSITION, 20, 0, 0, 90, 1);
    }
    double delta_t = DWT_GetDeltaT(&(s_h2_v.dwt_count));
    s_h2_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&s_h2_v.pid_theta_l[0]);
        PID_clear(&s_h2_v.pid_theta_l[1]);
        PID_clear(&s_h2_v.pid_theta_r[0]);
        PID_clear(&s_h2_v.pid_theta_r[1]);
        PID_clear(&s_h2_v.pid_leg_len_l);
        PID_clear(&s_h2_v.pid_leg_len_r);
        s_h2_v.sustain_time = 0;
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
    if (target_thetal < -0.15)
        target_thetal = -0.15;
    if (target_thetal > 0.15)
        target_thetal = 0.15;
    if (target_thetar < -0.15)
        target_thetar = -0.15;
    if (target_thetar > 0.15)
        target_thetar = 0.15;
    PID_calc_angle_din(&s_h2_v.pid_theta_l[0], left_theta, d_left_theta * dt, target_thetal, -PI, PI);
    PID_calc(&s_h2_v.pid_theta_l[1], d_left_theta, s_h2_v.pid_theta_l[0].out);
    PID_calc_angle_din(&s_h2_v.pid_theta_r[0], right_theta, d_right_theta * dt, target_thetar, -PI, PI);
    PID_calc(&s_h2_v.pid_theta_r[1], d_right_theta, s_h2_v.pid_theta_r[0].out);
    double roll_conp = phy.pos_data.euler[2] * sys_const.Rl * 2;
    if (roll_conp > 0.2)
        roll_conp = 0.2;
    if (roll_conp < -0.2)
        roll_conp = -0.2;
    PID_calc_din(&s_h2_v.pid_leg_len_l, left_l, d_left_l * dt, ref.L_d - 0.5 * roll_conp);
    PID_calc_din(&s_h2_v.pid_leg_len_r, right_l, d_right_l * dt, ref.L_d + 0.5 * roll_conp);
    double Tbll = s_h2_v.pid_theta_l[1].out + ref.forawrd_feed.Tbll;
    double Tblr = s_h2_v.pid_theta_r[1].out + ref.forawrd_feed.Tblr;

    double Fout_l = s_h2_v.pid_leg_len_l.out + ref.Fg / 2;
    double Fout_r = s_h2_v.pid_leg_len_r.out + ref.Fg / 2;
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(Fout_l, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(Fout_r, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    s_h2_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    pid_type_def pid_theta_l[2]; //角度环+速度环
    pid_type_def pid_theta_r[2]; //角度环+速度环
    uint32_t count;
    uint32_t dwt_count;
} scwl_hander3_v;
scwl_hander3_v s_h3_v = {.count = 0, .dwt_count = 0};
//蹲下状态启动
void scwl_hander3(double dt)
{
    if (s_h3_v.count == 0)
    {
        PID_init(&s_h3_v.pid_leg_len_l, PID_POSITION, 400, 0, 1200, 500, 50);
        PID_init(&s_h3_v.pid_leg_len_r, PID_POSITION, 400, 0, 1200, 500, 50);
        PID_init(&s_h3_v.pid_theta_l[0], PID_POSITION, 8, 0, 0, 8, 1);
        PID_init(&s_h3_v.pid_theta_r[0], PID_POSITION, 8, 0, 0, 8, 1);
        PID_init(&s_h3_v.pid_theta_l[1], PID_POSITION, 20, 0, 0, 20, 1);
        PID_init(&s_h3_v.pid_theta_r[1], PID_POSITION, 20, 0, 0, 20, 1);
    }
    double delta_t = DWT_GetDeltaT(&(s_h3_v.dwt_count));
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&s_h3_v.pid_leg_len_l);
        PID_clear(&s_h3_v.pid_leg_len_r);
    }
    /*****************************************************/
    /*****************************************************/
    double left_l = sss.leg.left_l;
    double right_l = sss.leg.right_l;
    double left_theta = sss.leg.left_theta;
    double right_theta = sss.leg.right_theta;
    double d_left_l = sss.leg.d_left_l;
    double d_right_l = sss.leg.d_right_l;
    double d_left_theta = sss.leg.d_left_theta;
    double d_right_theta = sss.leg.d_right_theta;

    PID_calc_angle_din(&s_h3_v.pid_theta_l[0], left_theta, d_left_theta * dt, 0, -PI, PI);
    PID_calc(&s_h3_v.pid_theta_l[1], d_left_theta, s_h3_v.pid_theta_l[0].out);
    PID_calc_angle_din(&s_h3_v.pid_theta_r[0], right_theta, d_right_theta * dt, 0, -PI, PI);
    PID_calc(&s_h3_v.pid_theta_r[1], d_right_theta, s_h3_v.pid_theta_r[0].out);
    PID_calc_din(&s_h3_v.pid_leg_len_l, left_l, d_left_l * dt, 0.15);
    PID_calc_din(&s_h3_v.pid_leg_len_r, right_l, d_right_l * dt, 0.15);
    double Tbll = s_h3_v.pid_theta_l[1].out;
    double Tblr = s_h3_v.pid_theta_r[1].out;
    double Fout_l = s_h3_v.pid_leg_len_l.out;
    double Fout_r = s_h3_v.pid_leg_len_r.out;

    // x轴y轴力的前馈
    double left_F_f = -cos_u(sss.leg.left_theta) * ref.forawrd_feed.Fyl - sin_u(sss.leg.left_theta) * ref.forawrd_feed.Fxl;
    double left_T_f = (sin_u(sss.leg.left_theta) * ref.forawrd_feed.Fyl - cos_u(sss.leg.left_theta) * ref.forawrd_feed.Fxl) * left_l;
    Fout_l += left_F_f;
    Tbll += left_T_f;
    double right_F_f = -cos_u(sss.leg.right_theta) * ref.forawrd_feed.Fyr - sin_u(sss.leg.right_theta) * ref.forawrd_feed.Fxr;
    double right_T_f = (sin_u(sss.leg.right_theta) * ref.forawrd_feed.Fyr - cos_u(sss.leg.right_theta) * ref.forawrd_feed.Fxr) * right_l;
    Fout_r += right_F_f;
    Tblr += right_T_f;

    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(Fout_l, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(Fout_r, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;

    /*****************************************************/
    s_h3_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_theta_l[2]; //角度环+速度环
    pid_type_def pid_theta_r[2]; //角度环+速度环
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    double target_th[2];
    double target_l[2];
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
} scwl_hander4_v;
scwl_hander4_v s_h4_v = {.count = 0, .dwt_count = 0};
//机体正常腿部摆角超过90°
void scwl_hander4(double dt)
{
    if (s_h4_v.count == 0)
    {
        PID_init(&s_h4_v.pid_theta_l[0], PID_POSITION, 6, 0, 0, 4, 1);
        PID_init(&s_h4_v.pid_theta_r[0], PID_POSITION, 6, 0, 0, 4, 1);
        PID_init(&s_h4_v.pid_theta_l[1], PID_POSITION, 16, 0, 0, 20, 1);
        PID_init(&s_h4_v.pid_theta_r[1], PID_POSITION, 16, 0, 0, 20, 1);
        PID_init(&s_h4_v.pid_leg_len_l, PID_POSITION, 1000, 0, 2000, 100, 50);
        PID_init(&s_h4_v.pid_leg_len_r, PID_POSITION, 1000, 0, 2000, 100, 50);
    }
    double delta_t = DWT_GetDeltaT(&(s_h4_v.dwt_count));
    s_h4_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&s_h4_v.pid_theta_l[0]);
        PID_clear(&s_h4_v.pid_theta_l[1]);
        PID_clear(&s_h4_v.pid_theta_r[0]);
        PID_clear(&s_h4_v.pid_theta_r[1]);
        PID_clear(&s_h4_v.pid_leg_len_l);
        PID_clear(&s_h4_v.pid_leg_len_r);
        s_h4_v.sustain_time = 0;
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
    double e_th_l = sys_const.x_range_2.theta_l_l[0] - left_theta;
    if (left_theta > 0)
        e_th_l += 2 * PI;
    double e_th_r = sys_const.x_range_2.theta_l_r[0] - right_theta;
    if (right_theta > 0)
        e_th_r += 2 * PI;
    double ethl_ratio = e_th_l / (sys_const.x_range_2.theta_l_r[1] - sys_const.x_range_2.theta_l_r[0]);
    double ethr_ratio = e_th_r / (sys_const.x_range_2.theta_l_r[1] - sys_const.x_range_2.theta_l_r[0]);
    if ((e_th_l - e_th_r) > 0.2)
    {
        s_h4_v.target_th[0] = right_theta;
        s_h4_v.target_th[1] = right_theta;
    }
    else if ((e_th_l - e_th_r) < -0.2)
    {
        s_h4_v.target_th[0] = left_theta;
        s_h4_v.target_th[1] = left_theta;
    }
    else
    {
        s_h4_v.target_th[0] = sys_const.x_range_2.theta_l_l[0];
        s_h4_v.target_th[1] = sys_const.x_range_2.theta_l_l[0];
    }
    if (s_h4_v.target_th[0] > sys_const.x_range_2.theta_l_l[0])
        s_h4_v.target_th[0] = sys_const.x_range_2.theta_l_l[0];
    if (s_h4_v.target_th[1] > sys_const.x_range_2.theta_l_l[0])
        s_h4_v.target_th[1] = sys_const.x_range_2.theta_l_l[0];
    s_h4_v.target_l[0] = 0.15 + ethl_ratio * 0.1;
    s_h4_v.target_l[1] = 0.15 + ethr_ratio * 0.1;
    if (s_h4_v.target_l[0] <= 0.15)
        s_h4_v.target_l[0] = 0.15;
    if (s_h4_v.target_l[1] <= 0.15)
        s_h4_v.target_l[1] = 0.15;
    double e_pid_l = s_h4_v.target_th[0] - left_theta;
    if (left_theta > 0)
        e_pid_l += 2 * PI;
    double e_pid_r = s_h4_v.target_th[1] - right_theta;
    if (right_theta > 0)
        e_pid_r += 2 * PI;

    PID_calc_din_e_in(&s_h4_v.pid_theta_l[0], left_theta, d_left_theta * dt, s_h4_v.target_th[0], e_pid_l);
    PID_calc(&s_h4_v.pid_theta_l[1], d_left_theta, s_h4_v.pid_theta_l[0].out);
    PID_calc_din_e_in(&s_h4_v.pid_theta_r[0], right_theta, d_right_theta * dt, s_h4_v.target_th[1], e_pid_r);
    PID_calc(&s_h4_v.pid_theta_r[1], d_right_theta, s_h4_v.pid_theta_r[0].out);
    PID_calc_din(&s_h4_v.pid_leg_len_l, left_l, d_left_l * dt, s_h4_v.target_l[0]);
    PID_calc_din(&s_h4_v.pid_leg_len_r, right_l, d_right_l * dt, s_h4_v.target_l[1]);
    double Tbll = s_h4_v.pid_theta_l[1].out;
    double Tblr = s_h4_v.pid_theta_r[1].out;
    double Fout_l = s_h4_v.pid_leg_len_l.out;
    double Fout_r = s_h4_v.pid_leg_len_r.out;
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(Fout_l, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(Fout_r, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    s_h4_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_theta_l[2]; //角度环+速度环
    pid_type_def pid_theta_r[2]; //角度环+速度环
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    double target_theta_l;
    double target_theta_r;
    double step;
    double unit_eth;
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
} scwl_hander5_v;
scwl_hander5_v s_h5_v = {.count = 0, .dwt_count = 0};
//平地机体翻转
void scwl_hander5(double dt, uint8_t direction)
{
    if (s_h5_v.count == 0)
    {
        s_h5_v.unit_eth = 0.1;
        s_h5_v.step = 1;
        PID_init(&s_h5_v.pid_leg_len_l, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h5_v.pid_leg_len_r, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h5_v.pid_theta_l[0], PID_POSITION, 40, 0, 0, 5, 1);
        PID_init(&s_h5_v.pid_theta_r[0], PID_POSITION, 40, 0, 0, 5, 1);
        PID_init(&s_h5_v.pid_theta_l[1], PID_POSITION, 15, 0, 0, 180, 1);
        PID_init(&s_h5_v.pid_theta_r[1], PID_POSITION, 15, 0, 0, 180, 1);
    }
    double delta_t = DWT_GetDeltaT(&(s_h5_v.dwt_count));
    s_h5_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据

        PID_clear(&s_h5_v.pid_theta_l[0]);
        PID_clear(&s_h5_v.pid_theta_l[1]);
        PID_clear(&s_h5_v.pid_theta_r[0]);
        PID_clear(&s_h5_v.pid_theta_r[1]);
        PID_clear(&s_h5_v.pid_leg_len_l);
        PID_clear(&s_h5_v.pid_leg_len_r);
        s_h5_v.sustain_time = 0;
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
    double e_th_l = 0;
    double e_th_r = 0;
    if (direction == 1)
    {
        if (s_h5_v.step == 1)
        {
            // compare
            double left_th_ = left_theta;
            if (left_th_ >= PI / 2 - 0.3 && left_th_ <= PI)
                left_th_ -= 2 * PI;
            double right_th_ = right_theta;
            if (right_th_ >= PI / 2 - 0.3 && right_th_ <= PI)
                right_th_ -= 2 * PI;
            if (fabs_u(left_th_ - right_th_) < 0.2)
                s_h5_v.step = 2;
            else
            {
                if (left_th_ > right_th_)
                {
                    s_h5_v.target_theta_l = right_theta;
                    s_h5_v.target_theta_r = right_theta;
                }
                else
                {
                    s_h5_v.target_theta_l = left_theta;
                    s_h5_v.target_theta_r = left_theta;
                }
            }
        }
        if (s_h5_v.step == 2)
        {
            s_h5_v.target_theta_l = 1.5;
            s_h5_v.target_theta_r = 1.5;
        }
        e_th_l = s_h5_v.target_theta_l - left_theta;
        e_th_r = s_h5_v.target_theta_r - right_theta;
        //配置误差，规定收敛方向
        if (e_th_l > 0.3)
            e_th_l -= 2 * PI;
        if (e_th_r > 0.3)
            e_th_r -= 2 * PI;
    }
    if (direction == 2)
    {
        if (s_h5_v.step == 1)
        {
            // compare
            double left_th_ = left_theta;
            if (left_th_ >= -PI && left_th_ <= -PI + 0.3)
                left_th_ += 2 * PI;
            double right_th_ = right_theta;
            if (right_th_ >= -PI && right_th_ <= -PI + 0.3)
                right_th_ += 2 * PI;
            if (fabs_u(left_th_ - right_th_) < 0.2)
                s_h5_v.step = 2;
            else
            {
                if (left_th_ > right_th_)
                {
                    s_h5_v.target_theta_l = left_theta;
                    s_h5_v.target_theta_r = left_theta;
                }
                else
                {
                    s_h5_v.target_theta_l = right_theta;
                    s_h5_v.target_theta_r = right_theta;
                }
            }
        }
        if (s_h5_v.step == 2)
        {
            s_h5_v.target_theta_l = -1.5;
            s_h5_v.target_theta_r = -1.5;
        }
        e_th_l = s_h5_v.target_theta_l - left_theta;
        e_th_r = s_h5_v.target_theta_r - right_theta;
        //配置误差，规定收敛方向
        if (e_th_l < -0.3)
            e_th_l += 2 * PI;
        if (e_th_r < -0.3)
            e_th_r += 2 * PI;
    }
    if (s_h5_v.target_theta_l > PI)
        s_h5_v.target_theta_l -= 2 * PI;
    if (s_h5_v.target_theta_l < -PI)
        s_h5_v.target_theta_l += 2 * PI;
    if (s_h5_v.target_theta_r > PI)
        s_h5_v.target_theta_r -= 2 * PI;
    if (s_h5_v.target_theta_r < -PI)
        s_h5_v.target_theta_r += 2 * PI;
    // PID_calc_angle_din(&s_h5_v.pid_theta_l[0], left_theta, d_left_theta * dt, s_h5_v.target_theta_l, -PI, PI);
    PID_calc_din_e_in(&s_h5_v.pid_theta_l[0], left_theta, d_left_theta * dt, s_h5_v.target_theta_l, e_th_l);
    PID_calc(&s_h5_v.pid_theta_l[1], d_left_theta, s_h5_v.pid_theta_l[0].out);
    // PID_calc_angle_din(&s_h5_v.pid_theta_r[0], right_theta, d_right_theta * dt, s_h5_v.target_theta_r, -PI, PI);
    PID_calc_din_e_in(&s_h5_v.pid_theta_r[0], right_theta, d_right_theta * dt, s_h5_v.target_theta_r, e_th_r);
    PID_calc(&s_h5_v.pid_theta_r[1], d_right_theta, s_h5_v.pid_theta_r[0].out);
    PID_calc_din(&s_h5_v.pid_leg_len_l, left_l, d_left_l * dt, 0.4);
    PID_calc_din(&s_h5_v.pid_leg_len_r, right_l, d_right_l * dt, 0.4);
    double left_Fout = 0, right_Fout = 0, Tbll = 0, Tblr = 0;
    left_Fout = s_h5_v.pid_leg_len_l.out;
    right_Fout = s_h5_v.pid_leg_len_r.out;
    Tbll = s_h5_v.pid_theta_l[1].out;
    Tblr = s_h5_v.pid_theta_r[1].out;
    //计算输出
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(left_Fout, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(right_Fout, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    s_h5_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_theta_l[2]; //角度环+速度环
    pid_type_def pid_theta_r[2]; //角度环+速度环
    pid_type_def pid_leg_len_l;
    pid_type_def pid_leg_len_r;
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
} scwl_hander6_v;
scwl_hander6_v s_h6_v = {.count = 0, .dwt_count = 0};
void scwl_hander6(double dt)
{
    if (s_h6_v.count == 0)
    {
        PID_init(&s_h6_v.pid_leg_len_l, PID_POSITION, 2400, 0, 72000, 500, 50);
        PID_init(&s_h6_v.pid_leg_len_r, PID_POSITION, 2400, 0, 72000, 500, 50);
    }
    double delta_t = DWT_GetDeltaT(&(s_h6_v.dwt_count));
    s_h6_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据

        PID_clear(&s_h6_v.pid_theta_l[0]);
        PID_clear(&s_h6_v.pid_theta_l[1]);
        PID_clear(&s_h6_v.pid_theta_r[0]);
        PID_clear(&s_h6_v.pid_theta_r[1]);
        PID_clear(&s_h6_v.pid_leg_len_l);
        PID_clear(&s_h6_v.pid_leg_len_r);
        s_h6_v.sustain_time = 0;
    }
    /*****************************************************/
    double left_l = sss.leg.left_l;
    double right_l = sss.leg.right_l;
    double d_left_l = sss.leg.d_left_l;
    double d_right_l = sss.leg.d_right_l;
    PID_calc_din(&s_h6_v.pid_leg_len_l, left_l, d_left_l * dt, 0.34);
    PID_calc_din(&s_h6_v.pid_leg_len_r, right_l, d_right_l * dt, 0.34);
    double left_Fout = 0, right_Fout = 0;
    left_Fout = s_h6_v.pid_leg_len_l.out;
    right_Fout = s_h6_v.pid_leg_len_r.out;
    //计算输出
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(left_Fout, 0, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(right_Fout, 0, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    s_h6_v.count++;
}
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
/*****************************************************/ /*****************************************************/
typedef struct
{
    pid_type_def pid_x_l[2]; //双环
    pid_type_def pid_x_r[2];
    pid_type_def pid_y_l[2]; //双环
    pid_type_def pid_y_r[2];
    double target_x_l;
    double target_x_r;
    double target_y_l;
    double target_y_r;
    uint32_t count;
    uint32_t dwt_count;
    double sustain_time;
} scwl_hander7_v;
scwl_hander7_v s_h7_v = {.count = 0, .dwt_count = 0};
//上台阶 y轴方向向上收敛 x轴上无力
void scwl_hander7(double dt)
{
    if (s_h7_v.count == 0)
    {
        PID_init(&s_h7_v.pid_y_l[0], PID_POSITION, 10, 0, 1, 5, 0);
        PID_init(&s_h7_v.pid_y_r[0], PID_POSITION, 10, 0, 1, 5, 0);
        PID_init(&s_h7_v.pid_y_l[1], PID_POSITION, 120, 0, 10, 100, 0);
        PID_init(&s_h7_v.pid_y_r[1], PID_POSITION, 120, 0, 10, 100, 0);
        PID_init(&s_h7_v.pid_x_l[0], PID_POSITION, 10, 0, 1, 5, 0);
        PID_init(&s_h7_v.pid_x_r[0], PID_POSITION, 10, 0, 1, 5, 0);
        PID_init(&s_h7_v.pid_x_l[1], PID_POSITION, 120, 0, 10, 100, 0);
        PID_init(&s_h7_v.pid_x_r[1], PID_POSITION, 120, 0, 10, 100, 0);
    }
    double delta_t = DWT_GetDeltaT(&(s_h7_v.dwt_count));
    s_h7_v.sustain_time += delta_t;
    if (delta_t - dt > dt * 5)
    { //两次调用时间过长，清除pid内部数据
        PID_clear(&s_h7_v.pid_y_l[0]);
        PID_clear(&s_h7_v.pid_y_r[0]);
        PID_clear(&s_h7_v.pid_y_l[1]);
        PID_clear(&s_h7_v.pid_y_r[1]);
        PID_clear(&s_h7_v.pid_x_l[0]);
        PID_clear(&s_h7_v.pid_x_r[0]);
        PID_clear(&s_h7_v.pid_x_l[1]);
        PID_clear(&s_h7_v.pid_x_r[1]);
        s_h7_v.sustain_time = 0;
    }
    /*****************************************************/
    if (s_h7_v.sustain_time <= 0.2)
    {
        s_h7_v.target_y_l = 0.05;
        s_h7_v.target_y_r = 0.05;
    }
    else
    {
        s_h7_v.target_y_l = -0.1;
        s_h7_v.target_y_r = -0.1;
    }
    PID_calc(&s_h7_v.pid_y_l[0], sss.leg.xy_l[1], s_h7_v.target_y_l);
    PID_calc(&s_h7_v.pid_y_r[0], sss.leg.xy_r[1], s_h7_v.target_y_r);
    PID_calc(&s_h7_v.pid_y_l[1], sss.leg.vel_xy_l[1], s_h7_v.pid_y_l[0].out);
    PID_calc(&s_h7_v.pid_y_r[1], sss.leg.vel_xy_r[1], s_h7_v.pid_y_r[0].out);
    double Fyl = s_h7_v.pid_y_l[1].out;
    double Fyr = s_h7_v.pid_y_r[1].out;
    double Fxl = 0, Fxr = 0;
    if (s_h7_v.sustain_time >= 0.2)
    {
        s_h7_v.target_x_l = -0.031;
        s_h7_v.target_x_r = -0.031;
        PID_calc(&s_h7_v.pid_x_l[0], sss.leg.xy_l[0], s_h7_v.target_x_l);
        PID_calc(&s_h7_v.pid_x_r[0], sss.leg.xy_r[0], s_h7_v.target_x_r);
        PID_calc(&s_h7_v.pid_x_l[1], sss.leg.vel_xy_l[0], s_h7_v.pid_x_l[0].out);
        PID_calc(&s_h7_v.pid_x_r[1], sss.leg.vel_xy_r[0], s_h7_v.pid_x_r[0].out);
        Fxl = s_h7_v.pid_x_l[1].out;
        Fxr = s_h7_v.pid_x_r[1].out;
    }
    double left_Fout = 0, right_Fout = 0, Tbll = 0, Tblr = 0;
    // x轴y轴力
    double left_F_f = -cos_u(sss.leg.left_theta) * Fyl - sin_u(sss.leg.left_theta) * Fxl;
    double left_T_f = (sin_u(sss.leg.left_theta) * Fyl - cos_u(sss.leg.left_theta) * Fxl) * sss.leg.left_l;
    left_Fout += left_F_f;
    Tbll += left_T_f;
    double right_F_f = -cos_u(sss.leg.right_theta) * Fyr - sin_u(sss.leg.right_theta) * Fxr;
    double right_T_f = (sin_u(sss.leg.right_theta) * Fyr - cos_u(sss.leg.right_theta) * Fxr) * sss.leg.right_l;
    right_Fout += right_F_f;
    Tblr += right_T_f;
    //计算输出
    double Tbll1 = 0, Tbll2 = 0, Tblr1 = 0, Tblr2 = 0;
    getTout(left_Fout, Tbll, 0, sys_const.g, sss.leg.left_Jf, sss.leg.left_Jmc_phi12, &Tbll1, &Tbll2);
    getTout(right_Fout, Tblr, 0, sys_const.g, sss.leg.right_Jf, sss.leg.right_Jmc_phi12, &Tblr1, &Tblr2);
    // 输出控制量
    ctrl_output.motors_cmd.Tbll1 = Tbll1 - sss.conpensation.T1_l;
    ctrl_output.motors_cmd.Tbll2 = Tbll2 - sss.conpensation.T2_l;
    ctrl_output.motors_cmd.Tblr1 = Tblr1 - sss.conpensation.T1_r;
    ctrl_output.motors_cmd.Tblr2 = Tblr2 - sss.conpensation.T2_r;
    ctrl_output.motors_cmd.Tlwl = 0;
    ctrl_output.motors_cmd.Tlwr = 0;
    /*****************************************************/
    s_h7_v.count++;
}
