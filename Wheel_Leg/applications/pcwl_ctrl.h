#ifndef PCWL_CTRL_H
#define PCWL_CTRL_H
#include "stdint.h"
#include "string.h"
#include "pid.h"
#include "lpf.h"

void pcwl_obs(double dt);
//线性模型控制
void pcwl_hander1(double dt);
//离地处理
void pcwl_hander2(double dt);
//蹲下状态启动
void pcwl_hander3(double dt);
//无位移闭环模型控制
void pcwl_hander4(double dt);

#endif // PCWL_CTRL_H
