#ifndef RMMOTOR_H
#define RMMOTOR_H

#include "motor_device.h"
#include "bsp_can.h"
/***********************************M3508电机**********************************/
typedef struct
{
    uint16_t send_id;
    uint16_t rec_id;
    double speed_ratio; //速比，电机转子与输出轴的传动速比
    //  3508转子的转矩常数,每个电机体质可能不同,Ct也可能不同,速比不同也不同
    double Ct;
    motor_t m;
} M3508motor_t; //电机的速度和位置数据是减速前的
void M3508_init(M3508motor_t *m3508, uint8_t id, double speed_ratio, double rec_time_out, uint16_t device_index);
void M3508_fbkdata(M3508motor_t *m3508, unsigned char data[]);
void M3508_cmd_upgrade(M3508motor_t *m3508, double torque);
/***********************************GM6020电机**********************************/
typedef struct
{
    uint16_t send_id;
    uint16_t rec_id;
    double speed_ratio; //速比，电机转子与输出轴的传动速比 6020一般为1
    //转矩常数,每个电机体质可能不同,Ct也可能不同,速比不同也不同
    double Ct;
    motor_t m;
} GM6020motor_t;
void GM6020_init(GM6020motor_t *GM6020, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index);
void GM6020_fbkdata(GM6020motor_t *GM6020, unsigned char data[]);
void GM6020_cmd_upgrade(GM6020motor_t *GM6020, double cmd_signal);
/***********************************M2006电机**********************************/
typedef struct
{
    uint16_t send_id;
    uint16_t rec_id;
    double speed_ratio; //速比，电机转子与输出轴的传动速比
    //  2006转子的转矩常数,每个电机体质可能不同,Ct也可能不同,速比不同也不同
    double Ct;
    motor_t m;
} M2006motor_t;
void M2006_init(M2006motor_t *m2006, uint8_t id, double speed_ratio, double rec_time_out, uint16_t device_index);
void M2006_fbkdata(M2006motor_t *m2006, unsigned char data[]);
void M2006_cmd_upgrade(M2006motor_t *m2006, double torque);

void RMmotor_send_1to4(unsigned short id, hcan_t *hcan, short cmd1, short cmd2, short cmd3, short cmd4);
#endif // RMMOTOR_H
