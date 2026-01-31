#ifndef DMMOTOR_H
#define DMMOTOR_H

#include "motor_device.h"
#include "bsp_can.h"

typedef enum
{
    MIT_MODE = 0x000,
    POS_MODE = 0x100,
    SPEED_MODE = 0x200,
    TO4_MODE = 0x300
} DMmotor_Mode;
/*
8——超压；
9——欠压；
A——过电流；
B——MOS 过温；
C——电机线圈过温；
D——通讯丢失；
E——过载；
*/
typedef enum
{
    OVER_VOL = 0x08,
    UNDER_VOL = 0x09,
    OVER_CURRENT = 0x0a,
    MOS_TOO_HOT = 0x0b,
    WIRE_TOO_HOT = 0x0c,
    COMUNICATION_LOSS = 0x0d,
    OVER_LOAD = 0x0e
} DMerror_type;
typedef struct
{
    float p_min;
    float p_max;
    float v_min;
    float v_max;
    float kp_min;
    float kp_max;
    float kd_min;
    float kd_max;
    float t_min;
    float t_max;
} lim_para;

//不太喜欢用达妙电机的零点设置方式，直接与其他电机统一用户设置零点
/***********************************DM8009电机**********************************/
typedef struct
{
    DMmotor_Mode mode;
    uint16_t send_id;
    uint16_t rec_id;
    double Ct;
    motor_t m;
    lim_para lp;
    hcan_t *hcan;
    int state; //达妙电机的状态码
} DM8009motor_t;
void DM8009_init(DM8009motor_t *DM8009, hcan_t *hcan, DMmotor_Mode mode, uint16_t send_id, uint16_t rec_id, double zero_pos,
                 double rec_time_out, uint16_t device_index);
void DM8009_fbkdata(DM8009motor_t *DM8009, unsigned char data[]);
void DM8009_cmd_upgrade(DM8009motor_t *DM8009, double torque);

void DMmotor_send_1to4(uint16_t id, hcan_t *hcan, short cmd1, short cmd2, short cmd3, short cmd4);
#endif // DMMOTOR_H
