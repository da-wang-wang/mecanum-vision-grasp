#ifndef __ARM_H
#define __ARM_H

#include "main.h"

/*轴A:PA6
	轴B:PA7
	轴C:PB0
	轴D:PB1
*/
//int arm_a = 1500;
//int arm_b = 2100;
//int arm_c = 2500;
//int arm_d = 1500;

void arm_action(int axis,int angle);
void reset_arm(void);
void arm_angle(int axis,int angle,int spd);

#endif
