#include "DMmotor.h"

// #define DM_MOTOR_NOT_TORQUE_CONTROL_ENABLE
// #define DM_MOTOR_COMPLEX_USE

//内部函数声明
static int float_to_uint(float x_float, float x_min, float x_max, int bits);
static float uint_to_float(int x_int, float x_min, float x_max, int bits);
static void enable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id);
static void mit_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq, lim_para *lp);
/***********************************DM8009电机**********************************/
//扭矩系数=1.5*Npp(极对数)*flux(磁链)*减速比 (1.5*21*0.004374458*9)
// #define DM8009_ROTOR_TORQUE_CONSTANT (1.240158843)
#define DM8009_IMAX (41.044777)
void DM8009_init(DM8009motor_t *DM8009, hcan_t *hcan, DMmotor_Mode mode, uint16_t send_id, uint16_t rec_id, double zero_pos,
                 double rec_time_out, uint16_t device_index)
{
    memset((void *)DM8009, 0, sizeof(DM8009motor_t));
    DM8009->send_id = send_id;
    DM8009->rec_id = rec_id;
    DM8009->mode = mode;
    DM8009->hcan = hcan;
    DM8009->lp.p_min = -12.5f;
    DM8009->lp.p_max = 12.5f;
    DM8009->lp.v_min = -45.0f;
    DM8009->lp.v_max = 45.0f;
    DM8009->lp.kp_min = 0.0f;
    DM8009->lp.kp_max = 500.0f;
    DM8009->lp.kd_min = 0.0f;
    DM8009->lp.kd_max = 5.0f;
    DM8009->lp.t_min = -54.0f;
    DM8009->lp.t_max = 54.0f;
    DM8009->Ct = 1.240158843;
    if (mode != TO4_MODE)
    {
        enable_motor_mode(hcan, send_id, mode);
    }
    motor_init(&(DM8009->m), zero_pos, rec_time_out, device_index);
}
void DM8009_fbkdata(DM8009motor_t *DM8009, unsigned char data[])
{
    double pos_fbk, vel_fbk, tor_fbk, temperature;
    if (DM8009->mode != TO4_MODE)
    {
        DM8009->state = (data[0]) >> 4;
        int p_int, v_int, t_int;
        p_int = (data[1] << 8) | data[2];
        v_int = (data[3] << 4) | (data[4] >> 4);
        t_int = ((data[4] & 0xF) << 8) | data[5];
        pos_fbk = uint_to_float(p_int, DM8009->lp.p_min, DM8009->lp.p_max, 16);
        vel_fbk = uint_to_float(v_int, DM8009->lp.v_min, DM8009->lp.v_max, 12);
        tor_fbk = uint_to_float(t_int, DM8009->lp.t_min, DM8009->lp.t_max, 12);
        temperature = (float)(data[7]);
    }
    else
    {
        pos_fbk = ((((short)data[0]) << 8) + data[1]) * (360.0 / 8191) * (PI / 180);                  //->degree->rad
        vel_fbk = (double)((short)((((short)data[2]) << 8) + data[3])) * (2 * PI) / 60 / 100;         //放大100倍数 rpm->rad/s
        tor_fbk = (double)((short)((((short)data[4]) << 8) + data[5])) * (1.0 / 1000.0) * DM8009->Ct; // mA->A->N*m
        temperature = data[6];
    }
    motor_fbkdata(&(DM8009->m), temperature, tor_fbk, vel_fbk, pos_fbk);
}
// 1to4模式需要统一发送，mit模式则在该函数中发送 目前只开放这两种模式
void DM8009_cmd_upgrade(DM8009motor_t *DM8009, double torque)
{
    if (torque > 45)
        torque = 45;
    if (torque < -45)
        torque = -45;
    DM8009->m.cmd.tor_set = torque;
    if (DM8009->mode == TO4_MODE)
    {
        double I_cmd = torque / DM8009->Ct;
        if (I_cmd > DM8009_IMAX)
            I_cmd = DM8009_IMAX;
        if (I_cmd < -DM8009_IMAX)
            I_cmd = -DM8009_IMAX;
        int16_t temp_cmd = (I_cmd / DM8009_IMAX) * 16384;
        if (temp_cmd > 16384)
            temp_cmd = 16384;
        if (temp_cmd < -16384)
            temp_cmd = -16384;
        DM8009->m.cmd.cmd_signal = temp_cmd;
        motor_refresh(&(DM8009->m));
    }
    else
    {
        mit_ctrl(DM8009->hcan, DM8009->send_id, 0, 0, 0, 0, torque, &(DM8009->lp));
        motor_refresh(&(DM8009->m));
    }
}
/*********************************1to4协议发送**********************************/
static uint8_t DMmotors_tx_buf[8] = {0};
void DMmotor_send_1to4(uint16_t id, hcan_t *hcan, short cmd1, short cmd2, short cmd3, short cmd4)
{
    DMmotors_tx_buf[1] = (cmd1 >> 8);
    DMmotors_tx_buf[0] = cmd1;
    DMmotors_tx_buf[3] = (cmd2 >> 8);
    DMmotors_tx_buf[2] = cmd2;
    DMmotors_tx_buf[5] = (cmd3 >> 8);
    DMmotors_tx_buf[4] = cmd3;
    DMmotors_tx_buf[7] = (cmd4 >> 8);
    DMmotors_tx_buf[6] = cmd4;
    // can发送
    can_send_data(hcan, id, DMmotors_tx_buf, 8);
}
/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
static int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}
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
/**
************************************************************************
* @brief:      	enable_motor_mode: 启用电机模式函数
* @param[in]:   hcan:     指向hcan_tTypeDef结构的指针
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   mode_id:  模式ID，指定要开启的模式
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送启用特定模式的命令
************************************************************************
**/
static void enable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;
    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFC;
    can_send_data(hcan, id, data, 8);
}
#ifdef DM_MOTOR_COMPLEX_USE
/**
************************************************************************
* @brief:      	disable_motor_mode: 禁用电机模式函数
* @param[in]:   hcan:     指向hcan_tTypeDef结构的指针
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   mode_id:  模式ID，指定要禁用的模式
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送禁用特定模式的命令
************************************************************************
**/
static void disable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;
    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFD;
    can_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:      	save_pos_zero: 保存位置零点函数
* @param[in]:   hcan:     指向hcan_tTypeDef结构的指针
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   mode_id:  模式ID，指定要保存位置零点的模式
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送保存位置零点的命令
************************************************************************
**/
static void save_pos_zero(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;
    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFE;
    can_send_data(hcan, id, data, 8);
}
/**
************************************************************************
* @brief:      	clear_err: 清除电机错误函数
* @param[in]:   hcan:     指向hcan_tTypeDef结构的指针
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   mode_id:  模式ID，指定要清除错误的模式
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送清除错误的命令。
************************************************************************
**/
static void clear_err(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;
    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFB;
    can_send_data(hcan, id, data, 8);
}
#endif // DM_MOTOR_COMPLEX_USE
#ifdef DM_MOTOR_NOT_TORQUE_CONTROL_ENABLE
/**
************************************************************************
* @brief:      	pos_speed_ctrl: 位置速度控制函数
* @param[in]:   hcan:			指向hcan_tTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id:	电机ID，指定目标电机
* @param[in]:   vel:			速度给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送位置速度控制命令
************************************************************************
**/
static void pos_speed_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel)
{
    uint16_t id;
    uint8_t *pbuf, *vbuf;
    uint8_t data[8];
    id = motor_id + POS_MODE;
    pbuf = (uint8_t *)&pos;
    vbuf = (uint8_t *)&vel;
    data[0] = *pbuf;
    data[1] = *(pbuf + 1);
    data[2] = *(pbuf + 2);
    data[3] = *(pbuf + 3);
    data[4] = *vbuf;
    data[5] = *(vbuf + 1);
    data[6] = *(vbuf + 2);
    data[7] = *(vbuf + 3);
    can_send_data(hcan, id, data, 8);
}
/**
************************************************************************
* @brief:      	speed_ctrl: 速度控制函数
* @param[in]:   hcan: 		指向hcan_tTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   vel: 			速度给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送速度控制命令
************************************************************************
**/
static void speed_ctrl(hcan_t *hcan, uint16_t motor_id, float vel)
{
    uint16_t id;
    uint8_t *vbuf;
    uint8_t data[4];
    id = motor_id + SPEED_MODE;
    vbuf = (uint8_t *)&vel;
    data[0] = *vbuf;
    data[1] = *(vbuf + 1);
    data[2] = *(vbuf + 2);
    data[3] = *(vbuf + 3);
    can_send_data(hcan, id, data, 8);
}
/**
************************************************************************
* @brief:      	mit_ctrl: MIT模式下的电机控制函数
* @param[in]:   hcan:			指向hcan_tTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id:	电机ID，指定目标电机
* @param[in]:   pos:			位置给定值
* @param[in]:   vel:			速度给定值
* @param[in]:   kp:				位置比例系数
* @param[in]:   kd:				位置微分系数
* @param[in]:   torq:			转矩给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送MIT模式下的控制帧。
************************************************************************
**/
#endif // DM_MOTOR_NOT_TORQUE_CONTROL_ENABLE
static void mit_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq, lim_para *lp)
{
    uint8_t data[8];
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id + MIT_MODE;
    pos_tmp = float_to_uint(pos, lp->p_min, lp->p_max, 16);
    vel_tmp = float_to_uint(vel, lp->v_min, lp->v_max, 12);
    kp_tmp = float_to_uint(kp, lp->kp_min, lp->kp_max, 12);
    kd_tmp = float_to_uint(kd, lp->kd_min, lp->kd_max, 12);
    tor_tmp = float_to_uint(torq, lp->t_min, lp->t_max, 12);
    data[0] = (pos_tmp >> 8);
    data[1] = pos_tmp;
    data[2] = (vel_tmp >> 4);
    data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    data[4] = kp_tmp;
    data[5] = (kd_tmp >> 4);
    data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    data[7] = tor_tmp;
    can_send_data(hcan, id, data, 8);
}
