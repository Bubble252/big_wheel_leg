#include "ekf_ahrs.h"
#include "math_middleware.h"
#include "kalman_filter.h"
#include "bsp_dwt.h"
#include "string.h"

#ifndef gravity
#define gravity 9.78984
#endif
#ifndef BAIS_stable
#define BAIS_stable 0.8
#endif
//加速度计估计pitch和roll，欧拉角变换顺序z-y-x,加速度a1-3 ax ay az
static void accel2euler(double a[3], double euler[3])
{
    double r = sqrt_u(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    euler[1] = asin_u(-a[0] / r);
    euler[2] = atan2_u(a[1], a[2]);
}
//欧拉角变换顺序为z-y-x
static void quaternion2euler(double q[4], double euler[3])
{
    /*
    Yaw = atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 2.0 * (q[0] * q[0] + q[1] * q[1]) - 1.0) * 57.295779513;
    Pitch = atan2(2.0 * (q[0] * q[1] + q[2] * q[3]), 2.0 * (q[0] * q[0] + q[3] * q[3]) - 1.0) * 57.295779513;
    Roll = asin(-2.0 * (q[1] * q[3] - q[0] * q[2])) * 57.295779513;
    */
    euler[0] = atan2_u(2 * (q[0] * q[3] + q[1] * q[2]), q[0] * q[0] + q[1] * q[1] - q[2] * q[2] - q[3] * q[3]);
    if ((2 * (q[0] * q[2] - q[3] * q[1]) > 1) || (2 * (q[0] * q[2] - q[3] * q[1]) < -1))
    {
        return;
    }
    euler[1] = asin_u(2 * (q[0] * q[2] - q[3] * q[1]));
    euler[2] = atan2_u(2 * (q[0] * q[1] + q[2] * q[3]), q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]);
}
//欧拉角转四元数 欧拉角变换顺序为z-y-x
static void euler2quaternion(double euler[3], double q[4])
{
    double c1 = cos_u(euler[0] / 2);
    double s1 = sin_u(euler[0] / 2);
    double c2 = cos_u(euler[1] / 2);
    double s2 = sin_u(euler[1] / 2);
    double c3 = cos_u(euler[2] / 2);
    double s3 = sin_u(euler[2] / 2);
    q[0] = c1 * c2 * c3 + s1 * s2 * s3;
    q[1] = c1 * c2 * s3 - s1 * s2 * c3;
    q[2] = c1 * s2 * c3 + s1 * c2 * s3;
    q[3] = s1 * c2 * c3 - c1 * s2 * s3;
}
static void get_x_minus(double last_euler_vector[], double dt, double wz, double wy, double wx, double x_minus[])
{
    double temp_euler[3] = {0};
    double temp_q[4] = {0};
    double temp_q_v[2 + 4] = {4, 1, 0, 0, 0, 0};
    temp_euler[0] = last_euler_vector[0 + 2];
    temp_euler[1] = last_euler_vector[1 + 2];
    temp_euler[2] = last_euler_vector[2 + 2];
    euler2quaternion(temp_euler, temp_q);
    temp_q_v[2] = temp_q[0];
    temp_q_v[3] = temp_q[1];
    temp_q_v[4] = temp_q[2];
    temp_q_v[5] = temp_q[3];
    double state_transmit[2 + 4 * 4] = {4, 4,
                                        1, -0.5 * wx * dt, -0.5 * wy * dt, -0.5 * wz * dt,
                                        0.5 * wx * dt, 1, 0.5 * wz * dt, -0.5 * wy * dt,
                                        0.5 * wy * dt, -0.5 * wz * dt, 1, 0.5 * wx * dt,
                                        0.5 * wz * dt, 0.5 * wy * dt, -0.5 * wx * dt, 1};
    mat_multiply_u(state_transmit, temp_q_v, temp_q_v);
    //四元数迭代后做归一化处理
    double q_norm = sqrt_u(temp_q_v[0 + 2] * temp_q_v[0 + 2] + temp_q_v[1 + 2] * temp_q_v[1 + 2] + temp_q_v[2 + 2] * temp_q_v[2 + 2] + temp_q_v[3 + 2] * temp_q_v[3 + 2]);
    temp_q[0] = temp_q_v[2] / q_norm;
    temp_q[1] = temp_q_v[3] / q_norm;
    temp_q[2] = temp_q_v[4] / q_norm;
    temp_q[3] = temp_q_v[5] / q_norm;
    quaternion2euler(temp_q, temp_euler);
    x_minus[2] = temp_euler[0];
    x_minus[3] = temp_euler[1];
    x_minus[4] = temp_euler[2];
}
// get world coordinate acceleration
static void get_wc_accel(float euler[3], float accel[3], float accel_wc[3])
{
    //求解世界坐标系的加速度
    double cur_euler[3] = {0, euler[1], euler[2]}; // yaw为0,希望得到机体坐标前进方向的加速度
    double cur_q[4] = {0};
    double imu_accel_v[2 + 3] = {3, 1, accel[0], accel[1], accel[2]};
    double wor_accel_v[2 + 3] = {3, 1, 0, 0, 0};
    euler2quaternion(cur_euler, cur_q);
    double Rotate_M[2 + 9] = {3, 3,
                              1 - 2 * cur_q[2] * cur_q[2] - 2 * cur_q[3] * cur_q[3], 2 * (cur_q[1] * cur_q[2] - cur_q[3] * cur_q[0]), 2 * (cur_q[1] * cur_q[3] + cur_q[2] * cur_q[0]),
                              2 * (cur_q[1] * cur_q[2] + cur_q[3] * cur_q[0]), 1 - 2 * cur_q[1] * cur_q[1] - 2 * cur_q[3] * cur_q[3], 2 * (cur_q[2] * cur_q[3] - cur_q[1] * cur_q[0]),
                              2 * (cur_q[1] * cur_q[3] - cur_q[2] * cur_q[0]), 2 * (cur_q[2] * cur_q[3] + cur_q[1] * cur_q[0]), 1 - 2 * cur_q[1] * cur_q[1] - 2 * cur_q[2] * cur_q[2]};
    mat_multiply_u(Rotate_M, imu_accel_v, wor_accel_v);
    accel_wc[0] = wor_accel_v[2 + 0];
    accel_wc[1] = wor_accel_v[2 + 1];
    accel_wc[2] = wor_accel_v[2 + 2] - gravity;
}
//调用之前记得读数据
void INS_init(INS_t *ins)
{
    //矩阵数据初始化
    double euler_vector[2 + 3] = {3, 1, 0, 0, 0};
    double last_euler_vector[2 + 3] = {3, 1, 0, 0, 0};
    double mea_euler_vector[2 + 3] = {3, 1, 0, 0, 0};
    double minus_euler_vector[2 + 3] = {3, 1, 0, 0, 0};
    double P[2 + 9] = {3, 3,
                       0, 0, 0,
                       0, 0, 0,
                       0, 0, 0};
    double P_minus[2 + 9] = {3, 3,
                             0, 0, 0,
                             0, 0, 0,
                             0, 0, 0};
    double last_P[2 + 9] = {3, 3,
                            0, 0, 0,
                            0, 0, 0,
                            0, 0, 0};
    double Q[2 + 9] = {3, 3,
                       1, 0, 0,
                       0, 1, 0,
                       0, 0, 1};
    double R[2 + 9] = {3, 3,
                       1000, 0, 0,
                       0, 1000, 0,
                       0, 0, 1000};
    double H[2 + 9] = {3, 3,
                       1, 0, 0,
                       0, 1, 0,
                       0, 0, 1};
    double K[2 + 9] = {3, 3,
                       0, 0, 0,
                       0, 0, 0,
                       0, 0, 0};
    int sd = sizeof(double);
    memcpy(ins->alg_var.euler_vector, euler_vector, sd * (2 + 3));
    memcpy(ins->alg_var.last_euler_vector, last_euler_vector, sd * (2 + 3));
    memcpy(ins->alg_var.mea_euler_vector, mea_euler_vector, sd * (2 + 3));
    memcpy(ins->alg_var.minus_euler_vector, minus_euler_vector, sd * (2 + 3));
    memcpy(ins->alg_var.P, P, sd * (2 + 9));
    memcpy(ins->alg_var.P_minus, P_minus, sd * (2 + 9));
    memcpy(ins->alg_var.last_P, last_P, sd * (2 + 9));
    memcpy(ins->alg_var.Q, Q, sd * (2 + 9));
    memcpy(ins->alg_var.R, R, sd * (2 + 9));
    memcpy(ins->alg_var.H, H, sd * (2 + 9));
    memcpy(ins->alg_var.K, K, sd * (2 + 9));
    //
    ins->alg_var.dt = DWT_GetDeltaT(&(ins->alg_var.dwt_count));
    double temp_euler[3] = {0};
    double temp_accel[3] = {0};
    temp_accel[0] = (double)(ins->imu.accel[0]);
    temp_accel[1] = (double)(ins->imu.accel[1]);
    temp_accel[2] = (double)(ins->imu.accel[2]);
    accel2euler(temp_accel, temp_euler);
    //初始化加速度计估计初始pitch和roll
    ins->alg_var.last_euler_vector[2] = temp_euler[0];
    ins->alg_var.last_euler_vector[3] = temp_euler[1];
    ins->alg_var.last_euler_vector[4] = temp_euler[2];
}
//调用之前记得读数据
void INS_upgrade(INS_t *ins)
{
    ins->alg_var.dt = DWT_GetDeltaT(&(ins->alg_var.dwt_count));
    ins->imu.gyro[0] = ins->imu.gyro[0] - ins->alg_var.wx_bais;
    ins->imu.gyro[1] = ins->imu.gyro[1] - ins->alg_var.wy_bais;
    ins->imu.gyro[2] = ins->imu.gyro[2] - ins->alg_var.wz_bais;
    double wx = (double)ins->imu.gyro[0];
    double wy = (double)ins->imu.gyro[1];
    double wz = (double)ins->imu.gyro[2];
    double tp_euler[3] = {0};
    double tp_accel[3] = {0};
    tp_accel[0] = (double)ins->imu.accel[0];
    tp_accel[1] = (double)ins->imu.accel[1];
    tp_accel[2] = (double)ins->imu.accel[2];
    accel2euler(tp_accel, tp_euler);
    ins->alg_var.mea_euler_vector[2] = tp_euler[0];
    ins->alg_var.mea_euler_vector[3] = tp_euler[1];
    ins->alg_var.mea_euler_vector[4] = tp_euler[2];
    get_x_minus(ins->alg_var.last_euler_vector, ins->alg_var.dt, wz, wy, wx, ins->alg_var.minus_euler_vector);
    kf_get_P_minus(NULL, ins->alg_var.last_P, ins->alg_var.Q, ins->alg_var.P_minus);
    if ((fabs_u(sqrt_u(tp_accel[0] * tp_accel[0] + tp_accel[1] * tp_accel[1] + tp_accel[2] * tp_accel[2]) - gravity) > BAIS_stable))
    {
        // imu运动，加速度计不修正
        ins->alg_var.euler_vector[2] = ins->alg_var.minus_euler_vector[2];
        ins->alg_var.euler_vector[3] = ins->alg_var.minus_euler_vector[3];
        ins->alg_var.euler_vector[4] = ins->alg_var.minus_euler_vector[4];
        kf_copy(ins->alg_var.last_euler_vector, ins->alg_var.last_P, ins->alg_var.euler_vector, ins->alg_var.P_minus);
    }
    else
    {
        kf_get_K(ins->alg_var.P_minus, ins->alg_var.H, ins->alg_var.R, ins->alg_var.K);
        kf_get_x_hat(ins->alg_var.minus_euler_vector, ins->alg_var.K, ins->alg_var.mea_euler_vector, ins->alg_var.H, ins->alg_var.euler_vector);
        ins->alg_var.euler_vector[2] = ins->alg_var.minus_euler_vector[2]; //偏航角不修正
        kf_get_P(ins->alg_var.K, ins->alg_var.H, ins->alg_var.P_minus, ins->alg_var.P);
        kf_copy(ins->alg_var.last_euler_vector, ins->alg_var.last_P, ins->alg_var.euler_vector, ins->alg_var.P);
    }
    ins->ahrs.euler_degree[0] = ins->alg_var.euler_vector[2 + 0] * 57.295779513;
    ins->ahrs.euler_degree[1] = ins->alg_var.euler_vector[2 + 1] * 57.295779513;
    ins->ahrs.euler_degree[2] = ins->alg_var.euler_vector[2 + 2] * 57.295779513;
    ins->ahrs.euler[0] = ins->alg_var.euler_vector[2 + 0];
    ins->ahrs.euler[1] = ins->alg_var.euler_vector[2 + 1];
    ins->ahrs.euler[2] = ins->alg_var.euler_vector[2 + 2];
    if (ins->ahrs.euler[0] - ins->alg_var.last_yaw < -3)
        ins->ahrs.yaw_ring_num++;
    else if (ins->ahrs.euler[0] - ins->alg_var.last_yaw > 3)
        ins->ahrs.yaw_ring_num--;
    ins->ahrs.yawTotal = ins->ahrs.euler[0] + ins->ahrs.yaw_ring_num * 2 * PI;
    ins->alg_var.last_yaw = ins->ahrs.euler[0];
    get_wc_accel(ins->ahrs.euler, ins->imu.accel, ins->ahrs.accel_wc);
}
