#ifndef CILENT_UI_H
#define CILENT_UI_H

#include "referee.h"
#include "stdint.h"
#include "bsp_uart.h"

void UI_Init(float max_pitch, float min_pitch, float superCap_max_vel, float superCap_min_vel, int max_speed, int min_speed, int CrossHair_X, int CrossHair_y);
void UI_upgrade(int key, float cur_pitch, int atuo_aim_state, int superCap_state, float cur_superCap_vel, int Friction_Wheel_state,
                float cur_left_Friction_Wheel_Speed, float cur_right_Friction_Wheel_Speed, int Spinning_state, int chassis_angle);
void ClientUI_refresh(void);
void ClientUI_user_data_add(char lable[], float data, int num);

#endif
