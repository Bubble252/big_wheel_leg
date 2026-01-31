#ifndef RC_CTRL_H
#define RC_CTRL_H

#include "cm_device.h"
#include "stdint.h"

typedef struct
{
    struct
    {
        int16_t ch[5];
        char s[2];
    } rc;
    struct
    {
        int16_t x, y, z;
        uint8_t press_l, press_r;
    } mouse;
    struct
    {
        uint16_t v;
        uint8_t w_flag, s_flag, a_flag, d_flag, q_flag, e_flag, shift_flag, ctrl_flag,
            r_flag, f_flag, g_flag, z_flag, x_flag, c_flag, v_flag, b_flag;
    } key;
    struct
    {
        int16_t ch[5];
        char s[2];
    } last_rc;
    struct
    {
        int16_t x, y, z;
        uint8_t press_l, press_r;
    } last_mouse;
    struct
    {
        uint16_t v;
        uint8_t w_flag, s_flag, a_flag, d_flag, q_flag, e_flag, shift_flag, ctrl_flag,
            r_flag, f_flag, g_flag, z_flag, x_flag, c_flag, v_flag, b_flag;
    } last_key;
    CM_t cm;
} RC_ctrl_t;

void rc_ctrl_init(RC_ctrl_t *rc_ctrl, double rec_time_out, uint16_t device_index);
void rc_ctrl_fbkdata(RC_ctrl_t *rc_ctrl, uint8_t data[]);
void rc_ctrl_refresh(RC_ctrl_t *rc_ctrl);

//简洁rc_ctrl，一般底盘使用，减少上下板通信压力
//数据协议ch[i]--2bit s[i]--2bit mouse--2bit key--16bit 32bit--4byte
typedef struct
{
    struct
    {
        char ch[5];
        char s[2];
    } rc;
    struct
    {
        uint8_t press_l, press_r;
    } mouse;
    struct
    {
        uint8_t w_flag, s_flag, a_flag, d_flag, q_flag, e_flag, shift_flag, ctrl_flag,
            r_flag, f_flag, g_flag, z_flag, x_flag, c_flag, v_flag, b_flag;
    } key;
    struct
    {
        char s[2];
    } last_rc;
    struct
    {
        uint8_t press_l, press_r;
    } last_mouse;
    struct
    {
        uint8_t w_flag, s_flag, a_flag, d_flag, q_flag, e_flag, shift_flag, ctrl_flag,
            r_flag, f_flag, g_flag, z_flag, x_flag, c_flag, v_flag, b_flag;
    } last_key;
    CM_t cm;
} short_rc_t;

#pragma pack(1)
//数据协议ch[i]--2bit s[i]--2bit mouse--2bit key--16bit 32bit--4byte
typedef struct
{
    uint8_t ch0 : 2;
    uint8_t ch1 : 2;
    uint8_t ch2 : 2;
    uint8_t ch3 : 2;
    uint8_t ch4 : 2;
    uint8_t s0 : 2;
    uint8_t s1 : 2;
    uint8_t press_l : 1;
    uint8_t press_r : 1;
    uint8_t w_flag : 1;
    uint8_t s_flag : 1;
    uint8_t a_flag : 1;
    uint8_t d_flag : 1;
    uint8_t q_flag : 1;
    uint8_t e_flag : 1;
    uint8_t shift_flag : 1;
    uint8_t ctrl_flag : 1;
    uint8_t r_flag : 1;
    uint8_t f_flag : 1;
    uint8_t g_flag : 1;
    uint8_t z_flag : 1;
    uint8_t x_flag : 1;
    uint8_t c_flag : 1;
    uint8_t v_flag : 1;
    uint8_t b_flag : 1;
} src_t;
#pragma pack()
void short_rc_init(short_rc_t *short_rc, double rec_time_out, uint16_t device_index);
void short_rc_fbkdata(short_rc_t *short_rc, uint8_t data[]);
void short_rc_refresh(short_rc_t *short_rc);
// rc_ctrl to short_rc_ctrl_buf
void rc_to_src(RC_ctrl_t *rc_ctrl, src_t *src);

#endif // RC_CTRL_H
