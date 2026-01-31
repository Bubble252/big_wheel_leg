#include "shoot_task.h"
#include "RMmotor.h"

extern M3508motor_t frc[2];
extern M2006motor_t trigger;

shoot_ref_t sh_ref = {0};
shoot_pids_t sh_pids = {0};
shoot_output_t sh_out = {0};
uint32_t shoot_task_count = 0;
void ShootTask(void)
{
    if (shoot_task_count == 0)
    {
        PID_init(&sh_pids.pid_left_fm, PID_POSITION, 0.007, 0, 0, 1, 0.01);
        PID_init(&sh_pids.pid_right_fm, PID_POSITION, 0.007, 0, 0, 1, 0.01);
        PID_init(&sh_pids.pid_tri_angle, PID_POSITION, 50, 0, 0, 3000, 400);
        PID_init(&sh_pids.pid_tri_speed, PID_POSITION, 0.001, 0.0001, 0, 0.7, 0.1);
        sh_ref.inner_v.bullet_unit = 2 * PI * (1.0 / 9) * 2.2 * 36;
    }
    /**********************************friction***************************************/
    if (sh_ref.is_frc_on)
    { // friction motor outpur
        PID_calc(&sh_pids.pid_left_fm, frc[0].m.para.vel_fbk, -sh_ref.para.frc_vel);
        PID_calc(&sh_pids.pid_right_fm, frc[1].m.para.vel_fbk, sh_ref.para.frc_vel);
    }
    else
    { // friction motor outpur
        PID_calc(&sh_pids.pid_left_fm, frc[0].m.para.vel_fbk, 0);
        PID_calc(&sh_pids.pid_right_fm, frc[1].m.para.vel_fbk, 0);
    }
    sh_out.frc_out[0] = sh_pids.pid_left_fm.out;
    sh_out.frc_out[1] = sh_pids.pid_right_fm.out;
    /**********************************trigger***************************************/
    if (sh_ref.tri_press)
    {
        sh_ref.inner_v.count++;
        if (sh_ref.inner_v.count == 3)
        {
            sh_ref.inner_v.target_tri_angle += sh_ref.inner_v.bullet_unit;
            sh_ref.inner_v.tri_mode = 1;
        }
        if (sh_ref.inner_v.count >= 270)
            sh_ref.inner_v.tri_mode = 2;
    }
    else
    {
        if (sh_ref.inner_v.count > 3 && sh_ref.inner_v.count < 270)
        {
            sh_ref.inner_v.count += 3;
        }
        else
        {
            sh_ref.inner_v.count = 0;
            sh_ref.inner_v.tri_mode = 0;
        }
    }
    if (sh_ref.inner_v.tri_mode == 0)
    {
        sh_out.trigger_out = 0;
        sh_ref.inner_v.target_tri_angle = trigger.m.ad.total_angle;
    }
    if (sh_ref.inner_v.tri_mode == 1)
    {
        PID_calc(&sh_pids.pid_tri_angle, trigger.m.ad.total_angle, sh_ref.inner_v.target_tri_angle);
        PID_calc(&sh_pids.pid_tri_speed, trigger.m.para.vel_fbk, sh_pids.pid_tri_angle.out);
        sh_out.trigger_out = sh_pids.pid_tri_speed.out;
    }
    if (sh_ref.inner_v.tri_mode == 2)
    {
        sh_ref.inner_v.target_tri_angle = trigger.m.ad.total_angle;
        double target_tri_speed = sh_ref.para.bullet_ps * sh_ref.inner_v.bullet_unit;
        PID_calc(&sh_pids.pid_tri_speed, trigger.m.para.vel_fbk, target_tri_speed);
        sh_out.trigger_out = sh_pids.pid_tri_speed.out;
    }
    shoot_task_count++;
}
