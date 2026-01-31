#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "pid.h"

typedef struct
{
    double yaw_ref;
    double pitch_ref;
} gimbal_ref_t;

typedef struct
{
    double yaw_out;
    double pitch_out;
} gimbal_output_t;

typedef struct
{
    pid_type_def pid_yaw_angle;
    pid_type_def pid_pitch_angle;
    pid_type_def pid_yaw_speed;
    pid_type_def pid_pitch_speed;
} gimbal_pids_t;

extern gimbal_ref_t gmb_ref;
extern gimbal_pids_t gmb_pids;
extern gimbal_output_t gmb_out;

void GimbalTask(void);

#endif // GIMBAL_TASK_H
