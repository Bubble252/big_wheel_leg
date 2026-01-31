#include "refereeVTM.h"
#include "string.h"

#define new_vtm_header1 0xA9
#define new_vtm_header2 0x53

void refereeVTM_init(refereeVTM_t *rf_vtm, double rec_time_out, uint16_t device_index)
{
    memset(rf_vtm, 0, sizeof(refereeVTM_t));
    rf_vtm->header1 = 0xa9;
    rf_vtm->header2 = 0x53;
    device_init(&(rf_vtm->cm), rec_time_out, device_index);
}
void refereeVTM_fbkdata(refereeVTM_t *rf_vtm, uint8_t data[])
{
    if (data == NULL) // 空数据包，则不作任何处理
        return;
    if (data[0] == new_vtm_header1 && data[1] == new_vtm_header2)
    {
        if (Verify_CRC16_Check_Sum(data, 21))
        {
            rf_vtm->rc.ch[0] = (data[2] | (data[3] << 8)) & 0x07ff;
            rf_vtm->rc.ch[1] = (((data[3] >> 3) & 0xff) | (data[4] << 5)) & 0x07ff;
            rf_vtm->rc.ch[2] = (((data[4] >> 6) & 0xff) | (data[5] << 2) | (data[6] << 10)) & 0x07ff;
            rf_vtm->rc.ch[3] = (((data[6] >> 1) & 0xff) | (data[7] << 7)) & 0x07ff;
            rf_vtm->rc.C_N_S = ((data[7] >> 4) & 0x03);
            rf_vtm->rc.pause = ((data[7] >> 6) & 0x01);
            rf_vtm->rc.bottom_l = ((data[7] >> 7) & 0x01);
            rf_vtm->rc.bottom_r = ((data[8]) & 0x01);
            rf_vtm->rc.wheel = ((data[8] >> 1) & 0x7f) | ((data[9] & 0x0f) << 7) & 0x07ff;
            rf_vtm->rc.ch[0] -= 1024;
            rf_vtm->rc.ch[1] -= 1024;
            rf_vtm->rc.ch[2] -= 1024;
            rf_vtm->rc.ch[3] -= 1024;
            rf_vtm->rc.wheel -= 1024;
            rf_vtm->rc.trigger = (data[9] >> 4) & 0x01;
            rf_vtm->mouse.x = data[10] | (data[11] << 8);
            rf_vtm->mouse.y = data[12] | (data[13] << 8);
            rf_vtm->mouse.z = data[14] | (data[15] << 8);
            rf_vtm->mouse.press_l = ((data[16] >> 0) & 0x03);
            rf_vtm->mouse.press_r = ((data[16] >> 2) & 0x03);
            rf_vtm->mouse.press_m = ((data[16] >> 4) & 0x03);
            rf_vtm->key.w_flag = ((data[17] >> 0) & 0x01);
            rf_vtm->key.s_flag = ((data[17] >> 1) & 0x01);
            rf_vtm->key.a_flag = ((data[17] >> 2) & 0x01);
            rf_vtm->key.d_flag = ((data[17] >> 3) & 0x01);
            rf_vtm->key.shift_flag = ((data[17] >> 4) & 0x01);
            rf_vtm->key.ctrl_flag = ((data[17] >> 5) & 0x01);
            rf_vtm->key.q_flag = ((data[17] >> 6) & 0x01);
            rf_vtm->key.e_flag = ((data[17] >> 7) & 0x01);
            rf_vtm->key.r_flag = ((data[18] >> 0) & 0x01);
            rf_vtm->key.f_flag = ((data[18] >> 1) & 0x01);
            rf_vtm->key.g_flag = ((data[18] >> 2) & 0x01);
            rf_vtm->key.z_flag = ((data[18] >> 3) & 0x01);
            rf_vtm->key.x_flag = ((data[18] >> 4) & 0x01);
            rf_vtm->key.c_flag = ((data[18] >> 5) & 0x01);
            rf_vtm->key.v_flag = ((data[18] >> 6) & 0x01);
            rf_vtm->key.b_flag = ((data[18] >> 7) & 0x01);
            device_fbk(&(rf_vtm->cm));
        }
    }
}
void refereeVTM_refresh(refereeVTM_t *rf_vtm)
{
    device_refresh(&(rf_vtm->cm));
}

void vtm_to_src(refereeVTM_t *rf_vtm, src_t *src)
{
    if (rf_vtm->rc.ch[0] > 300)
        src->ch0 = 2;
    else if (rf_vtm->rc.ch[0] < -300)
        src->ch0 = 1;
    else
        src->ch0 = 0;
    if (rf_vtm->rc.ch[1] > 300)
        src->ch1 = 2;
    else if (rf_vtm->rc.ch[1] < -300)
        src->ch1 = 1;
    else
        src->ch1 = 0;
    if (rf_vtm->rc.ch[3] > 300)
        src->ch2 = 2;
    else if (rf_vtm->rc.ch[3] < -300)
        src->ch2 = 1;
    else
        src->ch2 = 0;
    if (rf_vtm->rc.ch[2] > 300)
        src->ch3 = 2;
    else if (rf_vtm->rc.ch[2] < -300)
        src->ch3 = 1;
    else
        src->ch3 = 0;
    if (rf_vtm->rc.wheel > 300)
        src->ch4 = 2;
    else if (rf_vtm->rc.wheel < -300)
        src->ch4 = 1;
    else
        src->ch4 = 0;
    if (rf_vtm->rc.C_N_S == 0)
        src->s0 = 1;
    if (rf_vtm->rc.C_N_S == 1)
        src->s0 = 1;
    if (rf_vtm->rc.C_N_S == 2)
        src->s0 = 3;
    src->s1 = 0;
    if (rf_vtm->mouse.press_l)
        src->press_l = 1;
    else
        src->press_l = 0;
    if (rf_vtm->mouse.press_r)
        src->press_r = 1;
    else
        src->press_r = 0;
    if (rf_vtm->key.w_flag)
        src->w_flag = 1;
    else
        src->w_flag = 0;
    if (rf_vtm->key.s_flag)
        src->s_flag = 1;
    else
        src->s_flag = 0;
    if (rf_vtm->key.a_flag)
        src->a_flag = 1;
    else
        src->a_flag = 0;
    if (rf_vtm->key.d_flag)
        src->d_flag = 1;
    else
        src->d_flag = 0;
    if (rf_vtm->key.q_flag)
        src->q_flag = 1;
    else
        src->q_flag = 0;
    if (rf_vtm->key.e_flag)
        src->e_flag = 1;
    else
        src->e_flag = 0;
    if (rf_vtm->key.shift_flag)
        src->shift_flag = 1;
    else
        src->shift_flag = 0;
    if (rf_vtm->key.ctrl_flag)
        src->ctrl_flag = 1;
    else
        src->ctrl_flag = 0;
    if (rf_vtm->key.r_flag)
        src->r_flag = 1;
    else
        src->r_flag = 0;
    if (rf_vtm->key.f_flag)
        src->f_flag = 1;
    else
        src->f_flag = 0;
    if (rf_vtm->key.g_flag)
        src->g_flag = 1;
    else
        src->g_flag = 0;
    if (rf_vtm->key.z_flag)
        src->z_flag = 1;
    else
        src->z_flag = 0;
    if (rf_vtm->key.x_flag)
        src->x_flag = 1;
    else
        src->x_flag = 0;
    if (rf_vtm->key.c_flag)
        src->c_flag = 1;
    else
        src->c_flag = 0;
    if (rf_vtm->key.v_flag)
        src->v_flag = 1;
    else
        src->v_flag = 0;
    if (rf_vtm->key.b_flag)
        src->b_flag = 1;
    else
        src->b_flag = 0;
}
