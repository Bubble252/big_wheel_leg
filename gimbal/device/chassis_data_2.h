#ifndef CHASSIS_DATA_2_H
#define CHASSIS_DATA_2_H

#include "stdint.h"
#include "cm_device.h"

#pragma pack(1)
typedef struct
{
    struct
    {
        int16_t yaw1000_cmd;
        int16_t pitch1000_cmd;
        uint8_t reserved[4];
    } data;
    CM_t cm;
} from_chassis_2_t;
typedef struct
{
    int16_t ch2;
    int16_t ch3;
    int16_t ch4;
    int16_t yaw1000;
} to_chassis_2_t;
#pragma pack()

void from_chassis_2_init(from_chassis_2_t *chs, double rec_time_out, uint16_t device_index);
void from_chassis_2_fbkdata(from_chassis_2_t *chs, uint8_t data[]);
void from_chassis_2_refresh(from_chassis_2_t *chs);

#endif // CHASSIS_DATA_2_H
