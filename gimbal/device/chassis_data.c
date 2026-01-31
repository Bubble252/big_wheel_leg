#include "chassis_data.h"
#include "string.h"

void from_chassis_init(from_chassis_t *chs, double rec_time_out, uint16_t device_index)
{
    memset(chs, 0, sizeof(from_chassis_t));
    device_init(&(chs->cm), rec_time_out, device_index);
}
void from_chassis_fbkdata(from_chassis_t *chs, uint8_t data[])
{
    memcpy(&(chs->data), data, 8);
    device_fbk(&(chs->cm));
}
void from_chassis_refresh(from_chassis_t *chs)
{

    device_refresh(&(chs->cm));
}
