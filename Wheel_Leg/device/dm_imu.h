#ifndef DM_IMU_H
#define DM_IMU_H

#include "stdint.h"
#include "bsp_can.h"
#include "cm_device.h"

typedef struct dm_imu
{
    // 0 1 2 x轴 y轴 z轴
    float accel[3];
    float gyro[3];
    float temperature;
    float euler[3];
    uint8_t send_id;
    uint8_t rec_id;
    hcan_t *hcan;
    CM_t cm;
} DM_imu_t;

void dm_imu_init(DM_imu_t *dm, uint8_t send_id, uint8_t rec_id, hcan_t *hcan, double rec_time_out, uint16_t device_index);
void dm_imu_fbkdata(DM_imu_t *dm, uint8_t data[]);
void dm_imu_refresh(DM_imu_t *dm);
void dm_imu_accel_req(DM_imu_t *dm);
void dm_imu_gyro_req(DM_imu_t *dm);
void dm_imu_euler_req(DM_imu_t *dm);

#endif // DM_IMU_H
