#include "system_state.h"
#include "RMmotor.h"
#include "DMmotor.h"
#include "dm_imu.h"
#include "superCap.h"
#include "RC_ctrl.h"
#include "client_ui.h" //print states in client UI
#include "ekf_ahrs.h"
extern INS_t ins;
#include "serialplot.h"
static uint32_t ss_count = 0;
// essential devices
extern M3508motor_t wheels[2];  // 1 2
extern DM8009motor_t joints[4]; // 3 4 5 6
extern DM_imu_t ex_imu[2];      // 7 8
extern superCap_t cap;          // 9
extern short_rc_t src_ctrl;     // 10
extern uint8_t motor_shut_flag[7];

state_machine_t sm_leg_error = {.th.threshold[0] = 0.1, .th.threshold[1] = 0.1, .th.arbitrary_low = 0, .th.arbitrary_upper = 0};
state_machine_t sm_leg_danger = {.th.threshold[0] = 0.1, .th.threshold[1] = 0.1, .th.arbitrary_low = 0, .th.arbitrary_upper = 0};
state_machine_t sm_off_ground = {.th.threshold[0] = 0.01, .th.threshold[1] = 0.01, .th.arbitrary_low = 0, .th.arbitrary_upper = 0};
//触发后强制存在0.5s,存在0.5s后强制不存在0.5s
state_machine_t sm_leg_for_step = {.th.threshold[0] = 0.05, .th.threshold[1] = 0.001, .th.arbitrary_low = 0.5, .th.arbitrary_upper = 0.8, .th.time_out_no_error = 300};
state_machine_t sm_body = {.th.threshold[0] = 1.5, .th.threshold[1] = 0.7, .th.arbitrary_low = 0, .th.arbitrary_upper = 0};
static uint8_t body_error_type = 0;
/**************************************************************/
/*******************************SCWL*******************************/
void scwl_system_state_refresh(void)
{
    if (ss_count == 0) // the first time
    {
        sm_off_ground.th.threshold[0] = 0.002;
        sm_off_ground.th.threshold[1] = 0.002;
        sys_s.device_state = DEVICES_INIT;
        sys_s.cmd_state = NORMAL;
        ss_count++;
        return;
    }
    /*******************************************device layer check*****************************************/
    if (wheels[0].m.cm.state == DEVICE_NOT_CONNECTED || wheels[1].m.cm.state == DEVICE_NOT_CONNECTED)
    {
        sys_s.device_state = CHASSIS_DEAD;
        ss_count++;
        return;
    }
    else
        sys_s.device_state = DEVICES_OK;

    // no return due to error
    /*******************************************robot position layer check*****************************************/
    //-PI---error-----(range_2[0]-0.3)---danger----range[0]----ok----range[1]----danger------range_2[1]---error-----PI
    if (sss.x.theta_l_l <= (sys_const.x_range_2.theta_l_l[0] - 0.3) || sss.x.theta_l_l >= sys_const.x_range_2.theta_l_l[1] ||
        sss.x.theta_l_r <= (sys_const.x_range_2.theta_l_r[0] - 0.3) || sss.x.theta_l_r >= sys_const.x_range_2.theta_l_r[1])
    {
        sm_leg_error.is_warning = 1;
        sm_leg_danger.is_warning = 0;
    }
    else if (sss.x.theta_l_l <= sys_const.x_range.theta_l_l[0] || sss.x.theta_l_l >= sys_const.x_range.theta_l_l[1] ||
             sss.x.theta_l_r <= sys_const.x_range.theta_l_r[0] || sss.x.theta_l_r >= sys_const.x_range.theta_l_r[1])
    {
        sm_leg_error.is_warning = 0;
        sm_leg_danger.is_warning = 1;
    }
    else
    {
        sm_leg_error.is_warning = 0;
        sm_leg_danger.is_warning = 0;
    }
    state_machine_upgrade(&sm_leg_error);
    state_machine_upgrade(&sm_leg_danger);
    sm_off_ground.is_warning = 0;
    if ((sss.leg.support_force.left_F >= -7) || (sss.leg.support_force.right_F >= -7))
    {
        if (sm_leg_error.time.no_error_time > 0.3)
        {
            if (sm_leg_danger.time.no_error_time > 0.3)
            {
                sm_off_ground.is_warning = 1;
            }
        }
    }
    state_machine_upgrade(&sm_off_ground);
    if ((src_ctrl.rc.s[0] == 2 || src_ctrl.key.r_flag)) //可以开启上台阶模式
    {
        if ((sss.leg.general_theta[0] + sss.leg.general_theta[1]) < -0.54)
            sm_leg_for_step.is_warning = 1;
        else
            sm_leg_for_step.is_warning = 0;
    }
    else
        sm_leg_for_step.is_warning = 0;
    state_machine_upgrade(&sm_leg_for_step);
    if (ins.imu.accel[2] < -2)
        sm_body.is_warning = 1;
    else
        sm_body.is_warning = 0;
    state_machine_upgrade(&sm_body);
    // /*************************************************************************************************************/
    //第一层 线性控制系统工作层
    sys_s.body_state = BODY_OK;
    //第二层 特殊情况恢复层 可以将第一层覆盖
    if (sm_off_ground.is_error)
        sys_s.body_state = OFF_GROUND;
    if (sm_leg_danger.is_error)
        sys_s.body_state = LEG_DANGER;
    if (sm_leg_error.is_error)
        sys_s.body_state = LEG_ERROR;
    if (sm_leg_for_step.is_error)
        sys_s.body_state = LEG_FOR_STEP;
    if (sm_body.is_warning)
        sys_s.body_state = BODY_DANGER;
    if (sm_body.is_error == 0 && sm_body.time.no_error_time < 2.2) //刚解除倒地状态
        sys_s.body_state = BODY_DANGER;
    if (sm_body.time.error_time < 0.002 && sm_body.time.error_time > 0 && sm_body.is_error) //记录方向
    {
        if (ins.imu.accel[1] > 0)
            body_error_type = 1;
        else
            body_error_type = 2;
    }
    if (sm_body.is_error)
    {
        if (body_error_type == 1)
            sys_s.body_state = BODY_ERROR_1;
        else if (body_error_type == 2)
            sys_s.body_state = BODY_ERROR_2;
        else
            sys_s.body_state = BODY_ERROR_2;
    }
}
/**************************************************************/
/*******************************PCWL*******************************/
static int motor_shut_count = 0;
void pcwl_system_state_refresh(void)
{
    if (ss_count == 0) // the first time
    {
        sm_off_ground.th.threshold[0] = 0.002;
        sm_off_ground.th.threshold[1] = 0.002;
        sys_s.device_state = DEVICES_INIT;
        sys_s.cmd_state = NORMAL;
        ss_count++;
        return;
    }
    /*******************************************device layer check*****************************************/
    if (wheels[0].m.cm.state == DEVICE_NOT_CONNECTED || wheels[1].m.cm.state == DEVICE_NOT_CONNECTED)
    {
        sys_s.device_state = CHASSIS_DEAD;
        ss_count++;
        return;
    }
    else
        sys_s.device_state = DEVICES_OK;

    // no return due to error
    /*******************************************robot position layer check*****************************************/
    if ((sss.leg.support_force.left_F >= -7) || (sss.leg.support_force.right_F >= -7))
        sm_off_ground.is_warning = 1;
    else
        sm_off_ground.is_warning = 0;
    state_machine_upgrade(&sm_off_ground);
    // /*************************************************************************************************************/
    //第一层 线性控制系统工作层
    if (ref.L_d >= 0.1 && ref.L_d <= 0.4)
        sys_s.body_state = BODY_OK;
    else
        sys_s.body_state = LEG_DANGER;
    //第二层 特殊情况恢复层 可以将第一层覆盖
    if (sm_off_ground.is_error && motor_shut_count == 0)
        sys_s.body_state = OFF_GROUND;
    /*************************************************/
    if (motor_shut_flag[6] == 1)
        motor_shut_count = 1500;
    else
    {
        motor_shut_count--;
        if (motor_shut_count <= 0)
            motor_shut_count = 0;
    }
}

void state_machine_upgrade(state_machine_t *sm)
{
    double dt = DWT_GetDeltaT(&sm->time.dwt_count);
    if (sm->is_error)
    {
        sm->time.error_time += dt;
        sm->time.no_error_time = 0;
    }
    else
    {
        sm->time.no_error_time += dt;
        sm->time.error_time = 0;
    }
    if (sm->is_warning)
    {
        sm->time.warning_time += dt;
        sm->time.no_warning_time = 0;
    }
    else
    {
        sm->time.no_warning_time += dt;
        sm->time.warning_time = 0;
    }
    if ((sm->time.warning_time) > (sm->th.threshold[0]))
    {
        sm->is_error = 1;
        sm->count.error_num++;
    }
    if ((sm->time.no_warning_time) > (sm->th.threshold[1]))
        sm->is_error = 0;
    if (sm->th.arbitrary_low != 0)
    {
        if (sm->time.error_time < sm->th.arbitrary_low && sm->time.error_time > 0.003)
            sm->is_error = 1; //小于时间强制状态
    }
    if (sm->th.arbitrary_upper != 0)
    {
        if (sm->time.error_time > sm->th.arbitrary_upper)
        {
            sm->is_error = 0; //状态超时
            sm->count.time_out_count = sm->th.time_out_no_error;
        }
        sm->count.time_out_count--;
        if (sm->count.time_out_count > 0)
            sm->is_error = 0; //状态超时
        else
            sm->count.time_out_count = 0;
    }
}
