#ifndef SYSTEM_STATE_H
#define SYSTEM_STATE_H

#include "global_workspace.h"
#include "bsp_dwt.h"

typedef struct
{
    struct
    {
        double error_time;
        double no_error_time;
        double warning_time;
        double no_warning_time;
        uint32_t dwt_count;
        uint32_t error_num;
    } time;
    uint8_t is_error;
    uint8_t is_warning;
    struct
    {
        double threshold[2]; // warning触发error和非warning消除error的时间
        double arbitrary_low;
        double arbitrary_upper;
        int time_out_no_error;
    } th;
    struct
    {
        uint32_t error_num;
        int time_out_count;
    } count;

} state_machine_t;
void state_machine_upgrade(state_machine_t *sm);

void scwl_system_state_refresh(void);
void pcwl_system_state_refresh(void);

#endif // SYSTEM_STATE_H
