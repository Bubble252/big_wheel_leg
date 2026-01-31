#include "gimbal_task.h"
#include "LKmotor.h"
#include "ekf_ahrs.h"

extern uint8_t robot_type;

extern MG4010motor_t pitch_motor;
extern MG4010motor_t yaw_motor;
extern INS_t ins;

gimbal_ref_t gmb_ref = {0};
gimbal_pids_t gmb_pids = {0};
gimbal_output_t gmb_out = {0};
uint32_t gimbal_task_count = 0;

void GimbalTask(void)
{
    if (gimbal_task_count == 0)
    { // siu头
        if (robot_type == 1)
        { // yaw
            PID_init(&gmb_pids.pid_yaw_angle, PID_POSITION, 40, 0, 3000, 800, 1);
            PID_init(&gmb_pids.pid_yaw_speed, PID_POSITION, 0.08, 0.004, 0, 3, 1);
            // pitch
            PID_init(&gmb_pids.pid_pitch_angle, PID_POSITION, 60, 0, 700, 800, 1);
            PID_init(&gmb_pids.pid_pitch_speed, PID_POSITION, 0.1, 0.001, 0, 3, 1);
        }
        // qin头
        if (robot_type == 2)
        { // yaw
            PID_init(&gmb_pids.pid_yaw_angle, PID_POSITION, 40, 0, 3000, 800, 1);
            PID_init(&gmb_pids.pid_yaw_speed, PID_POSITION, 0.08, 0.004, 0, 3, 1);
            // pitch
            PID_init(&gmb_pids.pid_pitch_angle, PID_POSITION, 60, 0, 700, 800, 1);
            PID_init(&gmb_pids.pid_pitch_speed, PID_POSITION, 0.1, 0.001, 0, 3, 1);
        }
        // sao 头
        if (robot_type == 3)
        {
            PID_init(&gmb_pids.pid_yaw_angle, PID_POSITION, 60, 0, 3000, 10000, 50);
            PID_init(&gmb_pids.pid_yaw_speed, PID_POSITION, 7700, 70, 0, 16384, 5000);
            // pitch
            PID_init(&gmb_pids.pid_pitch_angle, PID_POSITION, 45, 0, 700, 800, 1);
            PID_init(&gmb_pids.pid_pitch_speed, PID_POSITION, 0.1, 0.001, 0, 3, 1);
        }
    }
    if (robot_type == 1)
    {
        PID_calc_angle(&gmb_pids.pid_yaw_angle, ins.ahrs.euler[0], gmb_ref.yaw_ref, -PI, PI);
        PID_calc(&gmb_pids.pid_yaw_speed, ins.imu.gyro[2], gmb_pids.pid_yaw_angle.out);
        PID_calc(&gmb_pids.pid_pitch_angle, ins.ahrs.euler[2], gmb_ref.pitch_ref); //单位：rad
        PID_calc(&gmb_pids.pid_pitch_speed, ins.imu.gyro[0], gmb_pids.pid_pitch_angle.out);
    }
    if (robot_type == 2)
    {
        PID_calc_angle(&gmb_pids.pid_yaw_angle, ins.ahrs.euler[0], gmb_ref.yaw_ref, -PI, PI);
        PID_calc(&gmb_pids.pid_yaw_speed, ins.imu.gyro[2], gmb_pids.pid_yaw_angle.out);
        PID_calc(&gmb_pids.pid_pitch_angle, ins.ahrs.euler[1], gmb_ref.pitch_ref); //单位：rad
        PID_calc(&gmb_pids.pid_pitch_speed, ins.imu.gyro[1], gmb_pids.pid_pitch_angle.out);
    }
    if (robot_type == 3)
    {
        PID_calc_angle(&gmb_pids.pid_yaw_angle, ins.ahrs.euler[0], gmb_ref.yaw_ref, -PI, PI);
        PID_calc(&gmb_pids.pid_yaw_speed, ins.imu.gyro[2], gmb_pids.pid_yaw_angle.out);
        PID_calc(&gmb_pids.pid_pitch_angle, ins.ahrs.euler[2], gmb_ref.pitch_ref); //单位：rad
        PID_calc(&gmb_pids.pid_pitch_speed, ins.imu.gyro[0], gmb_pids.pid_pitch_angle.out);
    }
    gmb_out.yaw_out = gmb_pids.pid_yaw_speed.out;
    gmb_out.pitch_out = -gmb_pids.pid_pitch_speed.out;
    gimbal_task_count++;
}
