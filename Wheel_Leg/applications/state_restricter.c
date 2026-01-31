#include "state_restricter.h"

// hll  highest_leg_length
// lll  lowest_leg_length
void srstr_init(state_restricter_t *srstr, double cc_th_1, double cc_th_2, double max_speed, double hll, double lll)
{
    srstr->rst_const.max_speed = max_speed;
    srstr->rst_const.leg_len_lim[0] = lll;
    srstr->rst_const.leg_len_lim[1] = hll;
    PID_init(&srstr->vel_rstr.pid_ev_lim[0], PID_POSITION, 7, 0, 0, 5, 0);
    PID_init(&srstr->vel_rstr.pid_ev_lim[1], PID_POSITION, 7, 0, 0, 5, 0);
    PID_init(&srstr->w_rstr.pid_ew_lim[0], PID_POSITION, 13, 0, 0, 15, 0);
    PID_init(&srstr->w_rstr.pid_ew_lim[1], PID_POSITION, 13, 0, 0, 15, 0);
    srstr->rst_const.cc_th[0] = cc_th_1;
    srstr->rst_const.cc_th[1] = cc_th_2;
    srstr->init_flag = 1;
    srstr->w_rstr.ew_sum_lim = 200;
}

// current_x 是user_mat中的矩阵类型数组
// target_v 目标速度 v_cmd输出的速度ref指令
void restrict_cmd(state_restricter_t *srstr, double target_v, double target_w, double target_l, double current_x[12], double *v_cmd, double *l_cmd, double *w_cmd)
{
    memcpy((void *)srstr->current_x, (const void *)&current_x[2], sizeof(double) * 10);
    double hll = srstr->rst_const.leg_len_lim[1];
    double lll = srstr->rst_const.leg_len_lim[0];
    double lcmd = *l_cmd;
    /*********角速度限制部分*******/
    double max_w = (srstr->rst_const.max_speed - 1.6) / 0.225;
    if (target_w > max_w)
        target_w = max_w;
    if (target_w < -max_w)
        target_w = -max_w;
    double thetal_diff = (current_x[2 + 4] - current_x[2 + 6]) / 2; //角加速度为正，该值为正，限制该值防止摆杆角度发散
    double thetal_abs = fabs(current_x[2 + 4]) + fabs(current_x[2 + 6]);
    double e_w = target_w - current_x[2 + 3];
    srstr->w_rstr.accel_theta[0] = 1.2 * srstr->rst_const.cc_th[0] * (max_w - current_x[2 + 3]) / max_w; //限制加速
    srstr->w_rstr.accel_theta[1] = 1.2 * srstr->rst_const.cc_th[1] * (-max_w - current_x[2 + 3]) / max_w;
    if (lcmd > 0.17)
    { //关于腿长
        srstr->w_rstr.accel_theta[0] *= (hll + 0.2 - lcmd) / (hll + 0.2 - 0.17);
        srstr->w_rstr.accel_theta[1] *= (hll + 0.2 - lcmd) / (hll + 0.2 - 0.17);
    }
    srstr->w_rstr.ew_lim[0] = PID_calc(&srstr->w_rstr.pid_ew_lim[0], thetal_diff, srstr->w_rstr.accel_theta[0]);
    srstr->w_rstr.ew_lim[1] = PID_calc(&srstr->w_rstr.pid_ew_lim[1], thetal_diff, srstr->w_rstr.accel_theta[1]);
    double gain_e_w_lim = 1;
    if (thetal_abs > 0.1)
        gain_e_w_lim *= 1 + 0.1 - thetal_abs;
    if (gain_e_w_lim < 0)
        gain_e_w_lim = 0;
    srstr->w_rstr.ew_lim[0] *= gain_e_w_lim;
    srstr->w_rstr.ew_lim[1] *= gain_e_w_lim;
    if (e_w >= srstr->w_rstr.ew_lim[0])
        e_w = srstr->w_rstr.ew_lim[0];
    else if (e_w < srstr->w_rstr.ew_lim[1])
        e_w = srstr->w_rstr.ew_lim[1];
    for (int i = 0; i < 99; i++)
        srstr->w_rstr.ew_array[99 - i] = srstr->w_rstr.ew_array[98 - i];
    srstr->w_rstr.ew_array[0] = e_w;
    double sum_100ew = 0;
    for (int i = 0; i < 100; i++)
        sum_100ew += srstr->w_rstr.ew_array[i];
    if (current_x[2 + 3] * e_w > 0.01)
        sum_100ew *= 0.3;
    if (fabs(sum_100ew) > srstr->w_rstr.ew_sum_lim)
        srstr->w_rstr.count = 300;
    if (srstr->w_rstr.count > 0)
    {
        *w_cmd = current_x[2 + 3] + e_w * 0.05;
        for (int i = 0; i < 100; i++)
            srstr->w_rstr.ew_array[i] = 0;
        srstr->w_rstr.count--;
    }
    else
    {
        srstr->w_rstr.count = 0;
        *w_cmd = current_x[2 + 3] + e_w;
    }
    /*********速度限制部分*******/
    double max_vel = srstr->rst_const.max_speed - fabs(current_x[2 + 3]) * 0.225; //两轮距离的一半
    if (target_v > max_vel)
        target_v = max_vel;
    if (target_v < -max_vel)
        target_v = -max_vel;
    double thetal_ag = (current_x[2 + 4] + current_x[2 + 6]) / 2; //加速过程，即利用摆杆角角度差收敛时的前进驱动力
    double e_v = target_v - current_x[2 + 1];
    srstr->vel_rstr.accel_theta[0] = srstr->rst_const.cc_th[0] * (max_vel - current_x[2 + 1]) / max_vel;  //关于速度
    srstr->vel_rstr.accel_theta[1] = srstr->rst_const.cc_th[1] * (-max_vel - current_x[2 + 1]) / max_vel; //关于速度
    if (lcmd > 0.17)
    { //关于腿长
        srstr->vel_rstr.accel_theta[0] *= (hll + 0.2 - lcmd) / (hll + 0.2 - 0.17);
        srstr->vel_rstr.accel_theta[1] *= (hll + 0.2 - lcmd) / (hll + 0.2 - 0.17);
    }
    srstr->vel_rstr.ev_lim[0] = PID_calc(&srstr->vel_rstr.pid_ev_lim[0], thetal_ag, srstr->vel_rstr.accel_theta[0]); //+上界
    srstr->vel_rstr.ev_lim[1] = PID_calc(&srstr->vel_rstr.pid_ev_lim[1], thetal_ag, srstr->vel_rstr.accel_theta[1]); //-下界
    if (e_v >= srstr->vel_rstr.ev_lim[0])
        e_v = srstr->vel_rstr.ev_lim[0];
    else if (e_v < srstr->vel_rstr.ev_lim[1])
        e_v = srstr->vel_rstr.ev_lim[1];
    *v_cmd = current_x[2 + 1] + e_v;
    /*********腿长限制部分*******/
    if (target_l > hll - 0.01)
        target_l = hll - 0.01;
    if (target_l < lll)
        target_l = lll;
    *l_cmd = target_l;
}
