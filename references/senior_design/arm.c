#include "arm.h"

/*
作用：控制机械臂单个轴，从下往上为A,B,C,D
参数：axis:轴数，从1到4
			angle:运行角度（拟定），中位参数为1500，抓夹D最大为1900最小为900，其它视情况而变
返回值：无
*/
void arm_action(int axis,int number)
{
	//同时限制各个轴的最大角度与最小角度
	if(number<500)	number = 500;
	if(number>2500) number = 2500;
	if(axis == TIM_CHANNEL_4)
	{
		if(number<900)	number = 900;
		if(number>1900) number = 1900;
	}
	
	__HAL_TIM_SetCompare(&htim3,axis,number);	
	//各轴pwm加减对机械臂的影响：
	//A:加向左，减向右
	//B：加向后，减向前
	//C：加向前，减身后
	//D：加夹紧，减松开
}

int arm_a = 1500;
int arm_b = 1560;
int arm_c = 2500;
int arm_d = 1500;
void reset_arm(void)			//回归初始位置
{
	arm_action(TIM_CHANNEL_1,1500);
	arm_action(TIM_CHANNEL_2,2100);
	arm_action(TIM_CHANNEL_3,2500);
	arm_action(TIM_CHANNEL_4,1500);
	arm_a = 1500;
	arm_b = 2100;
	arm_c = 2500;
	arm_d = 1500;
}


//注意臂身是270度舵机，爪子是180度
char try1[30];
void arm_angle(int axis,int angle,int spd)
{
	int set_number;
	
	if(axis == TIM_CHANNEL_4)
		set_number = 1500 + (7.41*angle);	
	else
		set_number = 1500 + (11.1*angle);
	__HAL_TIM_SetCompare(&htim3,axis,set_number);
	
}
