#ifndef EKF_AHRS_H
#define EKF_AHRS_H

#ifndef PI
#define PI (3.14159265358979311599796346854418516159057617)
#endif

#include "stdint.h"

typedef struct
{
    // 0 1 2 x轴 y轴 z轴
    float accel[3];
    float gyro[3];
    float temperature;
} IMU_data_t;

typedef struct
{
    float euler[3];
    float euler_degree[3];
    float yawTotal;    //从启动开始计算yaw轴总角度
    int yaw_ring_num;  //从启动开始计算总圈数
    float accel_wc[3]; // world coordination
} AHRS_data_t;

typedef struct
{
    IMU_data_t imu;
    AHRS_data_t ahrs;
    struct
    {
        uint32_t dwt_count;
        double dt;
        float wz_bais;
        float wy_bais;
        float wx_bais;
        double euler_vector[2 + 3];
        double last_euler_vector[2 + 3];
        double mea_euler_vector[2 + 3];
        double minus_euler_vector[2 + 3];
        double P[2 + 9];
        double P_minus[2 + 9];
        double last_P[2 + 9];
        double Q[2 + 9];
        double R[2 + 9];
        double H[2 + 9];
        double K[2 + 9];
        double last_yaw;
    } alg_var;
} INS_t;

void INS_init(INS_t *ins);
void INS_upgrade(INS_t *ins);

#endif // EKF_AHRS_H
