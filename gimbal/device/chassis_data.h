#ifndef CHASSIS_DATA_H
#define CHASSIS_DATA_H

#include "stdint.h"
#include "cm_device.h"

#pragma pack(1)
typedef struct
{
    struct
    {
        uint16_t shooter_barrel_heat_limit;
        uint16_t shooter_17mm_1_barrel_heat;
        int16_t initial_speed_1000;
        uint8_t cmd; // 0正常 1回正云台 2无力
        uint8_t shooter_barrel_cooling_value;
    } data;
    CM_t cm;
} from_chassis_t;
typedef struct
{
    float pitch;
    int16_t frc_vel;
    uint8_t is_tracking;
    uint8_t reserved;
} to_chassis_t;
#pragma pack()

void from_chassis_init(from_chassis_t *chs, double rec_time_out, uint16_t device_index);
void from_chassis_fbkdata(from_chassis_t *chs, uint8_t data[]);
void from_chassis_refresh(from_chassis_t *chs);

#endif // CHASSIS_DATA_H
