#ifndef __CONTROL_H
#define __CONTROL_H

#include "stdint.h"

float Track_err(void);

int PID_out(float error,int Target);//poistion_pid:入口参数：1.循迹模块返回的误差;2.目标误差，也就是0，让小车在线的中间
int pid_angle2(int target,int yaw);
void Final_Speed(int pid_out ,int base_speed);

void VelocityPI(int8_t except_left,int8_t except_right);

void AnglePD(int16_t except_angle);
void TurnPD(int8_t except_angle);
void TraceSteering(int8_t sensor_error);
void TurnToAngle(int16_t except_angle);

void Clear_PID(void);

#endif
