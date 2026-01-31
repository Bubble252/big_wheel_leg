#ifndef PID_H
#define PID_H
#include "main.h"

// two mode of pid controller
enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA = 10
};

typedef struct
{
    uint8_t mode;
    float Kp;
    float Ki;
    float Kd;

    float max_out;
    float max_iout;

    float set;
    float last_set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3]; // used in Delta mode
    float error[3];
    char init_flag;
} pid_type_def;

void PID_init(pid_type_def *pid, uint8_t mode, float Kp, float Ki, float Kd, float max_out, float max_iout);
void PID_clear(pid_type_def *pid);
float PID_calc(pid_type_def *pid, float fbk, float set);
float PID_calc_angle(pid_type_def *pid, float fbk, float set, float critical_val1, float critical_val2);
float PID_calc_din(pid_type_def *pid, float fbk, float d_fbk, float set);
float PID_calc_angle_din(pid_type_def *pid, float fbk, float d_fbk, float set, float critical_val1, float critical_val2);
float PID_calc_din_e_in(pid_type_def *pid, float fbk, float d_fbk, float set, float e);
double get_abs_delta_angle(double set, double fbk, float critical_val1, float critical_val2);
#endif
