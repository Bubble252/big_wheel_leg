#ifndef ROBOTS_COMMUNICATION_H
#define ROBOTS_COMMUNICATION_H

#include "stdint.h"
#include "cm_device.h"

#pragma pack(1)
typedef struct
{
    uint16_t Data_ID;     //内容ID ，自定义
    uint16_t Sender_ID;   //发送者ID
    uint16_t Receiver_ID; //接收者ID
    uint8_t user_data[112];
} robots_communication_data_t;

typedef struct
{
    CM_t cm;
} radar_data_t;
#pragma pack()

//在裁判系统接收数据中调用
void robot_data_fbk(uint8_t data[], int len);

//在robots_communication.c中调用
void radar_init(radar_data_t *radar, double rec_time_out, uint16_t device_index);
void radar_fbkdata(radar_data_t *radar, uint8_t data[]);
void radar_refresh(radar_data_t *radar);

#endif // ROBOTS_COMMUNICATION_H
