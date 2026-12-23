#include "transport.h"


void grab(int speed)
{
	arm_action(TIM_CHANNEL_4,1876);
	HAL_Delay(speed);
}
void release(int speed)
{
	arm_action(TIM_CHANNEL_4,1750);
	HAL_Delay(speed);
}

void get_down(int speed)
{
	arm_action(TIM_CHANNEL_1,1460);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_2,1086);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_3,2382);
	HAL_Delay(speed);	
}

void get_up(int speed)
{
	arm_action(TIM_CHANNEL_2,1435);
	HAL_Delay(speed);
}

void go_left1(int speed)
{
	arm_action(TIM_CHANNEL_1,2500);
	HAL_Delay(speed);	
}
void put_down1(int speed)
{
	arm_action(TIM_CHANNEL_3,2500);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_2,1300);
	HAL_Delay(speed);		
}

void go_left2(int speed)
{
	arm_action(TIM_CHANNEL_1,2420);
	HAL_Delay(speed);
}
void put_down2(int speed)
{
	arm_action(TIM_CHANNEL_3,2388);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_2,1236);
	HAL_Delay(speed);		
}

void go_left3(int speed)
{
	arm_action(TIM_CHANNEL_1,2340);
	HAL_Delay(speed);
}
void put_down3(int speed)
{
	arm_action(TIM_CHANNEL_3,2500);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_2,1278);
	HAL_Delay(speed);		
}

void go_right1(int speed)
{
	arm_action(TIM_CHANNEL_1,500);
	HAL_Delay(speed);
}
void go_right2(int speed)
{
	arm_action(TIM_CHANNEL_1,612);
	HAL_Delay(speed);
}
void go_right3(int speed)
{
	arm_action(TIM_CHANNEL_1,500);
	HAL_Delay(speed);
}
void put_down4(int speed)
{
	arm_action(TIM_CHANNEL_3,2347);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_2,1212);
	HAL_Delay(speed);		
}

void return_mid(int speed)
{
	arm_action(TIM_CHANNEL_2,1560);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_1,1500);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_3,2500);
	HAL_Delay(speed);	
	arm_action(TIM_CHANNEL_4,1550);
	HAL_Delay(speed);	
}

void place_platform(int speed)
{
	arm_action(TIM_CHANNEL_2,1600);
	HAL_Delay(speed);	
	arm_action(TIM_CHANNEL_4,1650);
	HAL_Delay(speed);
	arm_action(TIM_CHANNEL_1,2500);
	HAL_Delay(speed);								//左转抓取地台
	
	arm_action(TIM_CHANNEL_2,1290);
	HAL_Delay(speed);			
	arm_action(TIM_CHANNEL_3,2480);
	HAL_Delay(speed);								//调整防止撞上
			
		
	arm_action(TIM_CHANNEL_4,1900);
	HAL_Delay(speed);								//抓
	
	arm_action(TIM_CHANNEL_2,1510);
	HAL_Delay(speed);		
	arm_action(TIM_CHANNEL_1,1460);
	HAL_Delay(speed);								//起来右转准备放下
	
	arm_action(TIM_CHANNEL_3,2322);
	HAL_Delay(speed);	
	arm_action(TIM_CHANNEL_2,1000);
	HAL_Delay(speed);								//调整放下
		
	arm_action(TIM_CHANNEL_4,1500);
	HAL_Delay(speed);	
	
}

void put(int speed,int where)
{
	get_down(800);
	grab(800);
	get_up(800);
	if(where == 1)
	{
		go_left1(800);
		put_down1(800);
	}
	else if(where == 2)
	{
		go_left2(800);
		put_down2(800);
	}
	else if(where == 3)
	{
		go_left3(800);
		put_down3(800);
	}
	else if(where == 4)
	{
		go_right1(800);
		put_down1(800);
	}
	else if(where == 5)
	{
		go_right2(800);
		put_down2(800);
	}
	else if(where == 6)
	{
		go_right3(800);
		put_down4(800);
	}
	release(800);
	return_mid(800);
}


