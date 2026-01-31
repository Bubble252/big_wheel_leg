#include "dm_imu.h"
#include "string.h"
#define ACCEL_CAN_MAX (58.8f)
#define ACCEL_CAN_MIN (-58.8f)
#define GYRO_CAN_MAX (34.88f)
#define GYRO_CAN_MIN (-34.88f)
#define PITCH_CAN_MAX (90.0f)
#define PITCH_CAN_MIN (-90.0f)
#define ROLL_CAN_MAX (180.0f)
#define ROLL_CAN_MIN (-180.0f)
#define YAW_CAN_MAX (180.0f)
#define YAW_CAN_MIN (-180.0f)
#define TEMP_MIN (0.0f)
#define TEMP_MAX (60.0f)
#define Quaternion_MIN (-1.0f)
#define Quaternion_MAX (1.0f)
//内部函数声明
// static int float_to_uint(float x_float, float x_min, float x_max, int bits);
static float uint_to_float(int x_int, float x_min, float x_max, int bits);

void dm_imu_init(DM_imu_t *dm, uint8_t send_id, uint8_t rec_id, hcan_t *hcan, double rec_time_out, uint16_t device_index)
{
    memset(dm, 0, sizeof(DM_imu_t));
    dm->send_id = send_id;
    dm->rec_id = rec_id;
    dm->hcan = hcan;
    device_init(&(dm->cm), rec_time_out, device_index);
}

void dm_imu_fbkdata(DM_imu_t *dm, uint8_t data[])
{
    if (data[0] == 1)
    {
        dm->temperature = data[1];
        uint16_t accel[3];
        accel[0] = data[3] << 8 | data[2];
        accel[1] = data[5] << 8 | data[4];
        accel[2] = data[7] << 8 | data[6];
        dm->accel[0] = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
        dm->accel[1] = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
        dm->accel[2] = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    }
    if (data[0] == 2)
    {
        uint16_t gyro[3];

        gyro[0] = data[3] << 8 | data[2];
        gyro[1] = data[5] << 8 | data[4];
        gyro[2] = data[7] << 8 | data[6];

        dm->gyro[0] = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
        dm->gyro[1] = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
        dm->gyro[2] = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    }
    if (data[0] == 3)
    {
        int euler[3];

        euler[0] = data[3] << 8 | data[2];
        euler[1] = data[5] << 8 | data[4];
        euler[2] = data[7] << 8 | data[6];

        dm->euler[1] = (uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16)) / 57.295779513f;
        dm->euler[0] = (uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16)) / 57.295779513f;
        dm->euler[2] = (uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16)) / 57.295779513f;
    }
    device_fbk(&(dm->cm));
}

void dm_imu_refresh(DM_imu_t *dm)
{
    device_refresh(&(dm->cm));
}

void dm_imu_accel_req(DM_imu_t *dm)
{
    uint8_t cmd[4] = {(uint8_t)(dm->send_id), (uint8_t)((dm->send_id) >> 8), 0x01, 0xCC};
    can_send_data((dm->hcan), 0x6ff, cmd, 4);
}
void dm_imu_gyro_req(DM_imu_t *dm)
{
    uint8_t cmd[4] = {(uint8_t)(dm->send_id), (uint8_t)((dm->send_id) >> 8), 0x02, 0xCC};
    can_send_data((dm->hcan), 0x6ff, cmd, 4);
}
void dm_imu_euler_req(DM_imu_t *dm)
{
    uint8_t cmd[4] = {(uint8_t)(dm->send_id), (uint8_t)((dm->send_id) >> 8), 0x03, 0xCC};
    can_send_data((dm->hcan), 0x6ff, cmd, 4);
}

// /**
// ************************************************************************
// * @brief:      	float_to_uint: 浮点数转换为无符号整数函数
// * @param[in]:   x_float:	待转换的浮点数
// * @param[in]:   x_min:		范围最小值
// * @param[in]:   x_max:		范围最大值
// * @param[in]:   bits: 		目标无符号整数的位数
// * @retval:     	无符号整数结果
// * @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
// ************************************************************************
// **/
// static int float_to_uint(float x_float, float x_min, float x_max, int bits)
// {
//     /* Converts a float to an unsigned int, given range and number of bits */
//     float span = x_max - x_min;
//     float offset = x_min;
//     return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
// }
/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}
