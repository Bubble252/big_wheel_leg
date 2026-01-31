#include "gimbal_data.h"
#include "string.h"

void from_gimbal_init(from_gimbal_t *gmb, double rec_time_out, uint16_t device_index)
{
    memset(gmb, 0, sizeof(from_gimbal_t));
    device_init(&(gmb->cm), rec_time_out, device_index);
}
void from_gimbal_fbkdata(from_gimbal_t *gmb, uint8_t data[])
{
    memcpy(&(gmb->data), data, 8);
    device_fbk(&(gmb->cm));
}
void from_gimbal_refresh(from_gimbal_t *gmb)
{
    device_refresh(&(gmb->cm));
}
