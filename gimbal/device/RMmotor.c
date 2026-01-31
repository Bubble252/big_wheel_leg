#include "RMmotor.h"
// can句柄类型定义
/*****************************************************************************/
/***********************************M3508电机**********************************/
//定义3508电机转子的转矩常数 (0.3*187/3591) N*m/A 原装减速箱减速比为3591/187
// id 电调灯闪次数 speed_ratio速比
void M3508_init(M3508motor_t *m3508, uint8_t id, double speed_ratio, double rec_time_out, uint16_t device_index)
{
    memset((void *)m3508, 0, sizeof(M3508motor_t));
    if (id <= 4 && id > 0)
        m3508->send_id = 0x200;
    else if (id > 4 && id <= 8)
        m3508->send_id = 0x1ff;
    else
        return;
    m3508->rec_id = 0x200 + id;
    m3508->speed_ratio = speed_ratio;
    m3508->Ct = (0.3 * 187 / 3591) * speed_ratio;
    motor_init(&(m3508->m), 2 * PI, rec_time_out, device_index);
}
void M3508_fbkdata(M3508motor_t *m3508, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk, temperature;
    pos_fbk = ((((short)data[0]) << 8) + data[1]) * (360.0 / 8191) * (PI / 180) - PI;            //->degree->rad
    vel_fbk = (double)((short)((((short)data[2]) << 8) + data[3])) * (2 * PI) / 60;              // rpm->rad/s
    tor_fbk = (double)((short)((((short)data[4]) << 8) + data[5])) * (20.0 / 16384) * m3508->Ct; //->A->N*m
    temperature = data[6];
    motor_fbkdata(&(m3508->m), temperature, tor_fbk, vel_fbk, pos_fbk);
}
// m3508输出轴力矩目标值更新，刷新电机计数
void M3508_cmd_upgrade(M3508motor_t *m3508, double torque)
{
    m3508->m.cmd.tor_set = torque;
    double I_cmd = torque / m3508->Ct;
    if (I_cmd > 20)
        I_cmd = 20;
    if (I_cmd < -20)
        I_cmd = -20;
    int16_t temp_cmd = (I_cmd / 20) * 16384;
    if (temp_cmd > 16384)
        temp_cmd = 16384;
    if (temp_cmd < -16384)
        temp_cmd = -16384;
    m3508->m.cmd.cmd_signal = temp_cmd;
    motor_refresh(&(m3508->m));
}

/*****************************************************************************/
/***********************************GM6020电机**********************************/
void GM6020_init(GM6020motor_t *GM6020, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index)
{
    memset((void *)GM6020, 0, sizeof(GM6020motor_t));
    if (id <= 4 && id > 0)
        GM6020->send_id = 0x1ff;
    else if (id > 4 && id <= 8)
        GM6020->send_id = 0x2ff;
    else
        return;
    GM6020->rec_id = 0x204 + id;
    GM6020->speed_ratio = 1;
    GM6020->Ct = 0.741 * 1;
    motor_init(&(GM6020->m), zero_pos, rec_time_out, device_index);
}
void GM6020_fbkdata(GM6020motor_t *GM6020, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk, temperature;
    pos_fbk = ((((short)data[0]) << 8) + data[1]) * (360.0 / 8191) * (PI / 180) - PI;             //->degree->rad
    vel_fbk = (double)((short)((((short)data[2]) << 8) + data[3])) * (2 * PI) / 60;               // rpm->rad/s
    tor_fbk = (double)((short)((((short)data[4]) << 8) + data[5])) * (20.0 / 16384) * GM6020->Ct; //->A->N*m
    temperature = data[6];
    motor_fbkdata(&(GM6020->m), temperature, tor_fbk, vel_fbk, pos_fbk);
}
// 6020电压信号输出更新
void GM6020_cmd_upgrade(GM6020motor_t *GM6020, double cmd_signal)
{
    if (cmd_signal > 16384)
        cmd_signal = 16384;
    if (cmd_signal < -16384)
        cmd_signal = -16384;
    GM6020->m.cmd.cmd_signal = cmd_signal;
    motor_refresh(&(GM6020->m));
}
/*****************************************************************************/
/***********************************M2006电机**********************************/
void M2006_init(M2006motor_t *m2006, uint8_t id, double speed_ratio, double rec_time_out, uint16_t device_index)
{
    memset((void *)m2006, 0, sizeof(M2006motor_t));
    if (id <= 4 && id > 0)
        m2006->send_id = 0x200;
    else if (id > 4 && id <= 8)
        m2006->send_id = 0x1ff;
    else
        return;
    m2006->rec_id = 0x200 + id;
    m2006->speed_ratio = speed_ratio;
    m2006->Ct = (0.18 * 1 / 36) * speed_ratio;
    motor_init(&(m2006->m), 2 * PI, rec_time_out, device_index);
}
void M2006_fbkdata(M2006motor_t *m2006, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk;
    pos_fbk = ((((short)data[0]) << 8) + data[1]) * (360.0 / 8191) * (PI / 180) - PI;            //->degree->rad
    vel_fbk = (double)((short)((((short)data[2]) << 8) + data[3])) * (2 * PI) / 60;              // rpm->rad/s
    tor_fbk = (double)((short)((((short)data[4]) << 8) + data[5])) * (10.0 / 10000) * m2006->Ct; //->A->N*m
    motor_fbkdata(&(m2006->m), 0, tor_fbk, vel_fbk, pos_fbk);
}
void M2006_cmd_upgrade(M2006motor_t *m2006, double torque)
{
    m2006->m.cmd.tor_set = torque;
    double I_cmd = torque / m2006->Ct;
    if (I_cmd > 10)
        I_cmd = 10;
    if (I_cmd < -10)
        I_cmd = -10;
    int16_t temp_cmd = (I_cmd / 10) * 10000;
    if (temp_cmd > 10000)
        temp_cmd = 10000;
    if (temp_cmd < -10000)
        temp_cmd = -10000;
    m2006->m.cmd.cmd_signal = temp_cmd;
    motor_refresh(&(m2006->m));
}
/*****************************************************************************/
/*********************************1to4协议发送**********************************/
static unsigned char RMmotors_tx_buf[8] = {0};
void RMmotor_send_1to4(unsigned short id, hcan_t *hcan, short cmd1, short cmd2, short cmd3, short cmd4)
{
    RMmotors_tx_buf[0] = (cmd1 >> 8);
    RMmotors_tx_buf[1] = cmd1;
    RMmotors_tx_buf[2] = (cmd2 >> 8);
    RMmotors_tx_buf[3] = cmd2;
    RMmotors_tx_buf[4] = (cmd3 >> 8);
    RMmotors_tx_buf[5] = cmd3;
    RMmotors_tx_buf[6] = (cmd4 >> 8);
    RMmotors_tx_buf[7] = cmd4;
    // can发送
    can_send_data(hcan, id, RMmotors_tx_buf, 8);
}
