#ifndef __MOVE_H
#define __MOVE_H

/*
	接线
	左前：PA2 PA3  右前：PA4 PA5
	左后：PB6 PB5  右后：PB8 PB7
*/

#include "main.h"

void motor_advance(void);
void motor_back(void);
void motor_stop(void);
void motor_left(void);
void motor_right(void);
void motor_lcircle(void);			//左转圈
void motor_rcircle(void);			//右转圈
void set_speed(int speed);
int move_distance(int mode,int distance,int speed);


#endif
