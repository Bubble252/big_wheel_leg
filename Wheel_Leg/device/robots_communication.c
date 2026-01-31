#include "robots_communication.h"
#include "string.h"
/*user data struct start*/
extern radar_data_t radar;
/*user data struct end*/

robots_communication_data_t robot_data;
//在裁判系统接收数据中调用
void robot_data_fbk(uint8_t data[], int len)
{
    memcpy(&robot_data, data, len);
    switch (robot_data.Data_ID)
    {
    case 0x201:
        radar_fbkdata(&radar, robot_data.user_data);
        break;

    default:
        break;
    }
}

void radar_init(radar_data_t *radar, double rec_time_out, uint16_t device_index)
{
    device_init(&(radar->cm), rec_time_out, device_index);
}
void radar_fbkdata(radar_data_t *radar, uint8_t data[])
{
    device_fbk(&(radar->cm));
}
void radar_refresh(radar_data_t *radar)
{
    device_refresh(&(radar->cm));
}
