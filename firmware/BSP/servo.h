#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* 机械臂 4 轴舵机（TIM3 CH1~CH4，50Hz）
 *   轴 A: PA6  (TIM3_CH1)  270度
 *   轴 B: PA7  (TIM3_CH2)  270度
 *   轴 C: PB0  (TIM3_CH3)  270度
 *   轴 D: PB1  (TIM3_CH4)  180度（夹爪）
 *
 * 脉宽单位：微秒(us)，500~2500 对应 0.5~2.5ms
 *   ARR=19999 + PSC=71  ->  CCR 的值就等于微秒数
 */

void Servo_Init(void);                 /* 上电复位到安全位置 */
void Servo_SetPulse(int axis, int us); /* axis: 1~4，直接给脉宽 */
void Servo_Jog(int axis, int delta);   /* 相对微调（us） */
void Servo_Reset(void);                /* 回初始位置 */
int  Servo_Get(int axis);              /* 读当前脉宽 */

/* 轴 1~3 是 270 度舵机、轴 4 是 180 度夹爪，角度换算不同 */
void Servo_SetAngle(int axis, int deg);

extern volatile int32_t g_servo[4];    /* 四个轴当前脉宽 */

#endif /* __SERVO_H */
