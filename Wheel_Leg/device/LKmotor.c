#include "LKmotor.h"
/*****************************************************************************/
/***********************************MG4010E-i10v3电机**********************************/
/*
LK MG4010E-i10v3
电势常数 (1/108.3) V/rpm
转矩常数 0.07 N*m/A
减速比   10:1
*/
// id拨码开关设定的id 1~32
void MG4010_init(MG4010motor_t *MG4010, hcan_t *hcan, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index)
{
    memset((void *)MG4010, 0, sizeof(MG4010motor_t));
    MG4010->send_id = 0x140 + id;
    MG4010->rec_id = 0x140 + id;
    MG4010->Ct = 0.07;
    MG4010->hcan = hcan;
    motor_init(&(MG4010->m), zero_pos, rec_time_out, device_index);
}
void MG4010_fbkdata(MG4010motor_t *MG4010, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk, temperature;
    temperature = (char)data[1];                                                            // get temperature
    tor_fbk = (double)((int16_t)((data[2]) | data[3] << 8)) * (33 / 2048.0) * (MG4010->Ct); //电流
    vel_fbk = (double)((int16_t)((data[4]) | data[5] << 8)) / 57.295779513 / 10;            //速度 rad/s 不知道为什么需要多除以一个10才对
    pos_fbk = (double)((uint16_t)((data[7] << 8) + data[6])) * PI * 2 / 65535 - PI;         //位置 rad
    motor_fbkdata(&(MG4010->m), temperature, tor_fbk, vel_fbk, pos_fbk);
}
// LK电机不用1to4模式，直接在该函数发送
void MG4010_cmd_upgrade(MG4010motor_t *MG4010, double torque)
{
    MG4010->m.cmd.tor_set = torque;
    double I_cmd = torque / MG4010->Ct;
    if (I_cmd > 33)
        I_cmd = 33;
    if (I_cmd < -33)
        I_cmd = -33;
    double proportion = I_cmd / 33;
    short iqControl = 2048 * proportion;
    MG4010->m.cmd.cmd_signal = iqControl;
    uint8_t data[8] = {0};
    data[0] = 0xA1;
    data[4] = *(uint8_t *)(&iqControl);
    data[5] = *((uint8_t *)(&iqControl) + 1);
    can_send_data(MG4010->hcan, MG4010->send_id, data, 8);
    motor_refresh(&(MG4010->m));
}
/*****************************************************************************/
/***********************************MF9025v2电机**********************************/
/*
LK MF9025v2
电势常数 0.05 V/rpm
转矩常数 0.32 N*m/A
线电阻   0.5 Ohm
*/
// id拨码开关设定的id 1~32
void MF9025v2_init(MF9025v2motor_t *MF9025v2, hcan_t *hcan, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index)
{
    memset((void *)MF9025v2, 0, sizeof(MF9025v2motor_t));
    MF9025v2->send_id = 140 + id;
    MF9025v2->rec_id = 140 + id;
    MF9025v2->Ct = 0.32;
    MF9025v2->hcan = hcan;
    motor_init(&(MF9025v2->m), zero_pos, rec_time_out, device_index);
}
void MF9025v2_fbkdata(MF9025v2motor_t *MF9025v2, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk, temperature;
    temperature = (char)data[1];                                                                // get temperature
    tor_fbk = (double)((int16_t)((data[2]) | data[3] << 8)) * (16.5 / 2048.0) * (MF9025v2->Ct); //电流
    vel_fbk = (double)((int16_t)((data[4]) | data[5] << 8)) / 57.295779513 / 10;                //速度 rad/s
    pos_fbk = (double)((uint16_t)((data[7] << 8) + data[6])) * 3.1415926 * 2 / 65535 - PI;      //位置 rad
    motor_fbkdata(&(MF9025v2->m), temperature, tor_fbk, vel_fbk, pos_fbk);
}
void MF9025v2_cmd_upgrade(MF9025v2motor_t *MF9025v2, double torque)
{
    MF9025v2->m.cmd.tor_set = torque;
    double I_cmd = torque / MF9025v2->Ct;
    if (I_cmd > 16.5)
        I_cmd = 16.5;
    if (I_cmd < -16.5)
        I_cmd = -16.5;
    double proportion = I_cmd / 16.5;
    short iqControl = 2048 * proportion;
    MF9025v2->m.cmd.cmd_signal = iqControl;
    uint8_t data[8] = {0};
    data[0] = 0xA1;
    data[4] = *(uint8_t *)(&iqControl);
    data[5] = *((uint8_t *)(&iqControl) + 1);
    can_send_data(MF9025v2->hcan, MF9025v2->send_id, data, 8);
    motor_refresh(&(MF9025v2->m));
}
