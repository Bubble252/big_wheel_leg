#ifndef REFEREE_VTM_H
#define REFEREE_VTM_H

#include "cm_device.h"
#include "CRC8_CRC16.h"
#include "RC_ctrl.h"

typedef struct
{

    uint8_t header1;
    uint8_t header2;
    struct
    {
        int16_t ch[4];
        uint8_t C_N_S;
        uint8_t pause;
        uint8_t bottom_l;
        uint8_t bottom_r;
        int16_t wheel;
        uint8_t trigger;
    } rc;
    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
        uint8_t press_m;
    } mouse;
    struct
    {
        uint8_t w_flag;
        uint8_t s_flag;
        uint8_t a_flag;
        uint8_t d_flag;
        uint8_t shift_flag;
        uint8_t ctrl_flag;
        uint8_t q_flag;
        uint8_t e_flag;
        uint8_t r_flag;
        uint8_t f_flag;
        uint8_t g_flag;
        uint8_t z_flag;
        uint8_t x_flag;
        uint8_t c_flag;
        uint8_t v_flag;
        uint8_t b_flag;
    } key;
    CM_t cm;
} refereeVTM_t;

void refereeVTM_init(refereeVTM_t *rf_vtm, double rec_time_out, uint16_t device_index);
void refereeVTM_fbkdata(refereeVTM_t *rf_vtm, uint8_t data[]);
void refereeVTM_refresh(refereeVTM_t *rf_vtm);
void vtm_to_src(refereeVTM_t *rf_vtm, src_t *src);

#endif // REFEREE_VTM_H
