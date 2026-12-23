#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

void Motor_LF(int speed);
void Motor_RF(int speed);
void Motor_LB(int speed);
void Motor_RB(int speed);
void SpeedLoop_Update(void);
void Motor_ResetPID(void);

/* PID 相关变量（定义在 motor.c，供其它文件读取） */
extern volatile int32_t g_act_speed;
extern volatile int32_t g_pid_out;
extern volatile int32_t g_odo;
extern volatile uint16_t g_coast_ticks;
extern volatile int32_t g_wheel_target[4];
#endif
