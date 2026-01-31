#ifndef CILENT_UI_H
#define CILENT_UI_H

#include "referee.h"
#include "stdint.h"
#include "bsp_uart.h"

void ClientUI_refresh(void);
void ClientUI_user_data_add(char lable[], float data, int num);

#endif
