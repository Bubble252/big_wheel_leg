#ifndef GIMBAL_DATA_H
#define GIMBAL_DATA_H

#include "stdint.h"
#include "cm_device.h"

#pragma pack(1)
typedef struct
{
    uint16_t shooter_barrel_heat_limit;
    uint16_t shooter_17mm_1_barrel_heat;
    int16_t initial_speed_1000;
    uint8_t cmd; // 0正常 1回正云台 2无力
    uint8_t shooter_barrel_cooling_value;
} to_gimbal_t;
typedef struct
{
    struct
    {
        float pitch;
        int16_t frc_vel;
        uint8_t is_tracking;
        uint8_t reserved;
    } data;
    CM_t cm;
} from_gimbal_t;
#pragma pack()

void from_gimbal_init(from_gimbal_t *gmb, double rec_time_out, uint16_t device_index);
void from_gimbal_fbkdata(from_gimbal_t *gmb, uint8_t data[]);
void from_gimbal_refresh(from_gimbal_t *gmb);

#endif // GIMBAL_DATA_H
