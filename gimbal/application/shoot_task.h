#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include "pid.h"

typedef struct
{
    uint8_t tri_press;
    uint8_t is_frc_on; // 0无力，1开转
    struct
    {
        double frc_vel;   //摩擦轮速度rad/s
        double bullet_ps; //速度环发弹频率
    } para;
    struct
    {
        //内部变量
        uint8_t tri_mode; // 0无力,1角度,2速度
        double bullet_unit;
        double target_tri_angle;
        int count;
    } inner_v;
} shoot_ref_t;

typedef struct
{
    double frc_out[2];
    double trigger_out;
} shoot_output_t;

typedef struct
{
    pid_type_def pid_left_fm;
    pid_type_def pid_right_fm;
    pid_type_def pid_tri_angle;
    pid_type_def pid_tri_speed;
} shoot_pids_t;

extern shoot_ref_t sh_ref;
extern shoot_pids_t sh_pids;
extern shoot_output_t sh_out;

void ShootTask(void);

#endif // SHOOT_TASK_H
