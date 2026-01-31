#ifndef SCWL_CTRL_H
#define SCWL_CTRL_H
#include "stdint.h"
#include "string.h"
#include "pid.h"
#include "lpf.h"
#include "ramping_generator.h"

//所有设备正常情况的状态观测
void scwl_obs(double dt);
//腿部加速度计异常情况的状态观测
void scwl_obs2(double dt);
//线性模型控制
void scwl_hander1(double dt);
//离地处理
void scwl_hander2(double dt);
//蹲下状态启动
void scwl_hander3(double dt);
//机体正常腿部摆角超过90°
void scwl_hander4(double dt);
//平地机体翻转
void scwl_hander5(double dt, uint8_t direction);
// danger state
void scwl_hander6(double dt);
//上台阶
void scwl_hander7(double dt);

#endif // SCWL_CTRL_H
