#include "RC_ctrl.h"
#include "string.h"
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
void rc_ctrl_init(RC_ctrl_t *rc_ctrl, double rec_time_out, uint16_t device_index)
{
    device_init(&(rc_ctrl->cm), rec_time_out, device_index);
}
void rc_ctrl_fbkdata(RC_ctrl_t *rc_ctrl, uint8_t data[])
{
    rc_ctrl->rc.ch[0] = (data[0] | (data[1] << 8)) & 0x07ff;                 //!< Channel 0  中值为1024，最大值1684，最小值364，波动范围：660
    rc_ctrl->rc.ch[1] = (((data[1] >> 3) & 0xff) | (data[2] << 5)) & 0x07ff; //!< Channel 1
    rc_ctrl->rc.ch[2] = (((data[2] >> 6) & 0xff) | (data[3] << 2) |          //!< Channel 2
                         (data[4] << 10)) &
                        0x07ff;
    rc_ctrl->rc.ch[3] = (((data[4] >> 1) & 0xff) | (data[5] << 7)) & 0x07ff; //!< Channel 3
    rc_ctrl->rc.s[0] = ((data[5] >> 4) & 0x0003);                            //!< Switch right
    rc_ctrl->rc.s[1] = ((data[5] >> 4) & 0x000C) >> 2;                       //!< Switch left
    rc_ctrl->mouse.x = data[6] | (data[7] << 8);                             //!< Mouse X axis
    rc_ctrl->mouse.y = data[8] | (data[9] << 8);                             //!< Mouse Y axis
    rc_ctrl->mouse.z = data[10] | (data[11] << 8);                           //!< Mouse Z axis
    rc_ctrl->mouse.press_l = data[12];                                       //!< Mouse Left Is Press
    rc_ctrl->mouse.press_r = data[13];                                       //!< Mouse Right Is Press
    rc_ctrl->key.v = data[14] | (data[15] << 8);                             //!< KeyBoard value
    rc_ctrl->rc.ch[4] = data[16] | (data[17] << 8);                          // channel 4

    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;

    // Some flag of keyboard
    rc_ctrl->key.w_flag = (data[14] & 0x01);
    rc_ctrl->key.s_flag = (data[14] & 0x02);
    rc_ctrl->key.a_flag = (data[14] & 0x04);
    rc_ctrl->key.d_flag = (data[14] & 0x08);
    rc_ctrl->key.q_flag = (data[14] & 0x40);
    rc_ctrl->key.e_flag = (data[14] & 0x80);
    rc_ctrl->key.shift_flag = (data[14] & 0x10);
    rc_ctrl->key.ctrl_flag = (data[14] & 0x20);
    rc_ctrl->key.r_flag = (data[15] & 0x01);
    rc_ctrl->key.f_flag = (data[15] & 0x02);
    rc_ctrl->key.g_flag = (data[15] & 0x04);
    rc_ctrl->key.z_flag = (data[15] & 0x08);
    rc_ctrl->key.x_flag = (data[15] & 0x10);
    rc_ctrl->key.c_flag = (data[15] & 0x20);
    rc_ctrl->key.v_flag = (data[15] & 0x40);
    rc_ctrl->key.b_flag = (data[15] & 0x80);
    if (rc_ctrl->key.w_flag != 0)
        rc_ctrl->key.w_flag = 1;
    if (rc_ctrl->key.s_flag != 0)
        rc_ctrl->key.s_flag = 1;
    if (rc_ctrl->key.a_flag != 0)
        rc_ctrl->key.a_flag = 1;
    if (rc_ctrl->key.d_flag != 0)
        rc_ctrl->key.d_flag = 1;
    if (rc_ctrl->key.q_flag != 0)
        rc_ctrl->key.q_flag = 1;
    if (rc_ctrl->key.e_flag != 0)
        rc_ctrl->key.e_flag = 1;
    if (rc_ctrl->key.shift_flag != 0)
        rc_ctrl->key.shift_flag = 1;
    if (rc_ctrl->key.ctrl_flag != 0)
        rc_ctrl->key.ctrl_flag = 1;
    if (rc_ctrl->key.r_flag != 0)
        rc_ctrl->key.r_flag = 1;
    if (rc_ctrl->key.f_flag != 0)
        rc_ctrl->key.f_flag = 1;
    if (rc_ctrl->key.g_flag != 0)
        rc_ctrl->key.g_flag = 1;
    if (rc_ctrl->key.z_flag != 0)
        rc_ctrl->key.z_flag = 1;
    if (rc_ctrl->key.x_flag != 0)
        rc_ctrl->key.x_flag = 1;
    if (rc_ctrl->key.c_flag != 0)
        rc_ctrl->key.c_flag = 1;
    if (rc_ctrl->key.v_flag != 0)
        rc_ctrl->key.v_flag = 1;
    if (rc_ctrl->key.b_flag != 0)
        rc_ctrl->key.b_flag = 1;
    device_fbk(&(rc_ctrl->cm));
}
void rc_ctrl_refresh(RC_ctrl_t *rc_ctrl)
{
    device_refresh(&(rc_ctrl->cm));
}

void short_rc_init(short_rc_t *short_rc, double rec_time_out, uint16_t device_index)
{
    device_init(&(short_rc->cm), rec_time_out, device_index);
}
void short_rc_fbkdata(short_rc_t *short_rc, uint8_t data[])
{
    src_t src = {0};
    memcpy(&src, data, sizeof(src_t));
    short_rc->rc.ch[0] = src.ch0;
    short_rc->rc.ch[1] = src.ch1;
    short_rc->rc.ch[2] = src.ch2;
    short_rc->rc.ch[3] = src.ch3;
    short_rc->rc.ch[4] = src.ch4;
    short_rc->rc.s[0] = src.s0;
    short_rc->rc.s[1] = src.s1;
    short_rc->mouse.press_l = src.press_l;
    short_rc->mouse.press_l = src.press_r;
    short_rc->key.w_flag = src.w_flag;
    short_rc->key.s_flag = src.s_flag;
    short_rc->key.a_flag = src.a_flag;
    short_rc->key.d_flag = src.d_flag;
    short_rc->key.q_flag = src.q_flag;
    short_rc->key.e_flag = src.e_flag;
    short_rc->key.shift_flag = src.shift_flag;
    short_rc->key.ctrl_flag = src.ctrl_flag;
    short_rc->key.r_flag = src.r_flag;
    short_rc->key.f_flag = src.f_flag;
    short_rc->key.g_flag = src.g_flag;
    short_rc->key.z_flag = src.z_flag;
    short_rc->key.x_flag = src.x_flag;
    short_rc->key.c_flag = src.c_flag;
    short_rc->key.v_flag = src.v_flag;
    short_rc->key.b_flag = src.b_flag;
    device_fbk(&(short_rc->cm));
}
void short_rc_refresh(short_rc_t *short_rc)
{
    device_refresh(&(short_rc->cm));
}
void rc_to_src(RC_ctrl_t *rc_ctrl, src_t *src)
{
    if (rc_ctrl->rc.ch[0] >= 300)
        src->ch0 = 2;
    else if (rc_ctrl->rc.ch[0] <= -300 && rc_ctrl->rc.ch[0] != -RC_CH_VALUE_OFFSET)
        src->ch0 = 1;
    else
        src->ch0 = 0;
    /**************************************************************************/
    if (rc_ctrl->rc.ch[1] >= 300)
        src->ch1 = 2;
    else if (rc_ctrl->rc.ch[1] <= -300 && rc_ctrl->rc.ch[1] != -RC_CH_VALUE_OFFSET)
        src->ch1 = 1;
    else
        src->ch1 = 0;
    /**************************************************************************/
    if (rc_ctrl->rc.ch[2] >= 300)
        src->ch2 = 2;
    else if (rc_ctrl->rc.ch[2] <= -300 && rc_ctrl->rc.ch[2] != -RC_CH_VALUE_OFFSET)
        src->ch2 = 1;
    else
        src->ch2 = 0;
    /**************************************************************************/
    if (rc_ctrl->rc.ch[3] >= 300)
        src->ch3 = 2;
    else if (rc_ctrl->rc.ch[3] <= -300 && rc_ctrl->rc.ch[3] != -RC_CH_VALUE_OFFSET)
        src->ch3 = 1;
    else
        src->ch3 = 0;
    /**************************************************************************/
    if (rc_ctrl->rc.ch[4] >= 300)
        src->ch4 = 2;
    else if (rc_ctrl->rc.ch[4] <= -300 && rc_ctrl->rc.ch[4] != -RC_CH_VALUE_OFFSET)
        src->ch4 = 1;
    else
        src->ch4 = 0;
    /**************************************************************************/
    src->s0 = rc_ctrl->rc.s[0];
    src->s1 = rc_ctrl->rc.s[1];
    if (rc_ctrl->mouse.press_l)
        src->press_l = 1;
    else
        src->press_l = 0;
    if (rc_ctrl->mouse.press_r)
        src->press_r = 1;
    else
        src->press_r = 0;
    if (rc_ctrl->key.w_flag)
        src->w_flag = 1;
    else
        src->w_flag = 0;
    if (rc_ctrl->key.s_flag)
        src->s_flag = 1;
    else
        src->s_flag = 0;
    if (rc_ctrl->key.a_flag)
        src->a_flag = 1;
    else
        src->a_flag = 0;
    if (rc_ctrl->key.d_flag)
        src->d_flag = 1;
    else
        src->d_flag = 0;
    if (rc_ctrl->key.q_flag)
        src->q_flag = 1;
    else
        src->q_flag = 0;
    if (rc_ctrl->key.e_flag)
        src->e_flag = 1;
    else
        src->e_flag = 0;
    if (rc_ctrl->key.shift_flag)
        src->shift_flag = 1;
    else
        src->shift_flag = 0;
    if (rc_ctrl->key.ctrl_flag)
        src->ctrl_flag = 1;
    else
        src->ctrl_flag = 0;
    if (rc_ctrl->key.r_flag)
        src->r_flag = 1;
    else
        src->r_flag = 0;
    if (rc_ctrl->key.f_flag)
        src->f_flag = 1;
    else
        src->f_flag = 0;
    if (rc_ctrl->key.g_flag)
        src->g_flag = 1;
    else
        src->g_flag = 0;
    if (rc_ctrl->key.z_flag)
        src->z_flag = 1;
    else
        src->z_flag = 0;
    if (rc_ctrl->key.x_flag)
        src->x_flag = 1;
    else
        src->x_flag = 0;
    if (rc_ctrl->key.c_flag)
        src->c_flag = 1;
    else
        src->c_flag = 0;
    if (rc_ctrl->key.v_flag)
        src->v_flag = 1;
    else
        src->v_flag = 0;
    if (rc_ctrl->key.b_flag)
        src->b_flag = 1;
    else
        src->b_flag = 0;
}
