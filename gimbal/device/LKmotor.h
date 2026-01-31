#ifndef LK_MOTOR_H
#define LK_MOTOR_H

#include "motor_device.h"
#include "bsp_can.h"
/***********************************MG4010电机**********************************/
typedef struct
{
    uint16_t send_id; // LK电机一般发送和接收id一致
    uint16_t rec_id;
    double Ct;
    motor_t m;
    hcan_t *hcan;
} MG4010motor_t;
void MG4010_init(MG4010motor_t *MG4010, hcan_t *hcan, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index);
void MG4010_fbkdata(MG4010motor_t *MG4010, unsigned char data[]);
void MG4010_cmd_upgrade(MG4010motor_t *MG4010, double torque);
/***********************************MF9025v2电机**********************************/
typedef struct
{
    uint16_t send_id; // LK电机一般发送和接收id一致
    uint16_t rec_id;
    double Ct;
    motor_t m;
    hcan_t *hcan;
} MF9025v2motor_t;
void MF9025v2_init(MF9025v2motor_t *MF9025v2, hcan_t *hcan, uint8_t id, double zero_pos, double rec_time_out, uint16_t device_index);
void MF9025v2_fbkdata(MF9025v2motor_t *MF9025v2, unsigned char data[]);
void MF9025v2_cmd_upgrade(MF9025v2motor_t *MF9025v2, double torque);
#endif // LK_MOTOR_H
