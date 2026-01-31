#ifndef STATE_RESTRICTER_H
#define STATE_RESTRICTER_H

#include "pid.h"
#include "string.h"

typedef struct
{
    double current_x[10]; //状态变量
    struct
    {
        double max_speed;      //单边腿最大可以跑到2.7m/s
        double leg_len_lim[2]; // 0最低处腿长 1最高处腿长
        double cc_th[2];
    } rst_const;
    struct
    {
        pid_type_def pid_ev_lim[2];
        double accel_theta[2];
        double ev_lim[2];
    } vel_rstr;
    struct
    {
        pid_type_def pid_ew_lim[2];
        double accel_theta[2];
        double ew_lim[2];
        double ew_array[100];
        int count;
        double ew_sum_lim;
    } w_rstr;

    uint8_t init_flag;
} state_restricter_t;

void restrict_cmd(state_restricter_t *srstr, double target_v, double target_w, double target_l, double current_x[12], double *v_cmd, double *l_cmd, double *w_cmd);
void srstr_init(state_restricter_t *srstr, double cc_th_1, double cc_th_2, double max_speed, double hll, double lll);

#endif // STATE_RESTRICTER_H
