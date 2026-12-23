#include "theuart.h"

uint8_t rxdata[30];
uint8_t rxdat;
unsigned char rx_point = 0;
uint8_t rxbuffer2[30];
uint8_t rxdat2;
unsigned char rx_point2 = 0;
char rx_sta2 = 0;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart -> Instance == USART1)
	{
		rxdata[rx_point++] = rxdat;
		HAL_UART_Receive_IT(&huart1,&rxdat,1);
	}
	
	if(huart -> Instance == USART2)
	{
		if(rx_sta2 == 0 && rxdat2 == 0x11)					//一个帧头
			rx_sta2 = 1;
		else if(rx_sta2 == 1)												//四个有效数据
		{
			rxbuffer2[rx_point2++] = rxdat2;
			if(rx_point2 == 4)
				rx_sta2 = 2;
			HAL_UART_Transmit(&huart2,(uint8_t *)"2",1,50);
		}
		else if(rx_sta2 == 2 && rxdat2 == 0x12)			//两个帧尾
			rx_sta2 = 3;
		else if(rx_sta2 == 3 && rxdat2 == 0x23)		
			rx_sta2  = 0;
		else 																				//如果接收错误，直接清除已接收数据,注意不要发送新行
		{
			memset(rxbuffer2,0,30);
			rx_sta2 = 0;
			rx_point2 = 0;
			HAL_UART_Transmit(&huart2,(uint8_t *)"0",1,50);
		}																						
		HAL_UART_Receive_IT(&huart2,&rxdat2,1);
	}
}

//tips:如果识别效果不好了可能是阀值范围太大了，调精细一些
extern int start_move;
extern int run_flag;
int move_flag = 0;
int move_newflag = 1;
struct move order[10];
int blue_mode = 1;
int mauual_motorspeed = 25;
int manual_armspeed = 1;
int arm_blueaction = 0;
int arm_blueaction2 = 0;
int realy_spd = 0;
int motor_spd = 15;
extern int blue_block;
extern int red_block;
extern int pile_action1;
extern int pile_action2;
extern int platform_flag;
extern char num_blue[5];
extern char num_red[5];
extern int text;
void the_uartproc(void)
{
	char uart_show[30];
	
		if(rx_point > 0)				//openmv数据处理
		{
			if(rxdata[0]==0x01&&pile_action1==0)		//识别blue
			{
					blue_block+=1;
					if(blue_block <4)
					pile_action1=1;
			}
			else if(rxdata[0]==0x02&&pile_action2==0)		//识别red
			{
					red_block+=1;
					if(red_block <4)
						pile_action2=1;
			}
			memset(uart_show,0,30);
			rx_point = 0;
		}
		
		if(rx_point2 > 0)				//蓝牙app控制数据处理
		{			
			if(blue_mode == 1)												//路径规划模式
			{			
				//接收规划确定
				if(rxbuffer2[0] == move_newflag)
				{
					move_newflag++;
					move_flag = rxbuffer2[0];
					order[move_flag].number = rxbuffer2[0];	//规划序号
					order[move_flag].mode = rxbuffer2[1];		//方式接收前进0x01，后退0x02，左平移0x03，右平移0x04
					order[move_flag].dist = rxbuffer2[2];		//接收距离,相应的十六进制数据
					order[move_flag].spd = rxbuffer2[3];		//接收低中高速				
					
				}
				//接收规划回退
					if(rxbuffer2[0] == 0x0a && rxbuffer2[1] == 0x0a)
					move_newflag--;
						
				//接收规划全部清除
				if(rxbuffer2[0] == 0x0f && rxbuffer2[1] == 0x0f)
				{
					memset(order,0,10);
					move_flag = 0;
					move_newflag = 1;
				}
				
				//接收运行最近指令
				if(rxbuffer2[0] == 0x22 && rxbuffer2[1] == 0x22)
				{
					run_flag = 1;	
//					start_move =1;		//执行全部指令
				}
				
				//接收回位指令
				if(rxbuffer2[0] == 0x33 && rxbuffer2[1] == 0x33)
					run_flag = 2;	
				
				//接收指令切换模式
				if(rxbuffer2[0] == 0x44 && rxbuffer2[1] == 0x44)
				{
					blue_mode = 2;
				}
				//放置地台开始搬运
				if(rxbuffer2[0] == 0x55 && rxbuffer2[1] == 0x55  && platform_flag == 0)
				{
					platform_flag=1;
				}
				//设定任务
				if(rxbuffer2[0] == 0x66 && rxbuffer2[1] == 0x66)
				{
					text = 1;
					HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);
				}
				else if(rxbuffer2[0] == 0x77 && rxbuffer2[1] == 0x77)
				{
					text = 2;
					HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);
				}
				else if(rxbuffer2[0] == 0x88 && rxbuffer2[1] == 0x88)
				{
					text = 3;
					HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);
				}
				//重置任务
				if(rxbuffer2[0] == 0x99 && rxbuffer2[1] == 0x99)
				{
					start_move = 0;
					for(int i=1;i<4;i++)
					{
						num_blue[i] = 0;
						num_red[i] = 0;
					}
					red_block = 0;
					blue_block = 0;
					text = 0;
					platform_flag = 0;
				}
			}
			else if(blue_mode == 2)
			{
//				if(motor_spd < mauual_motorspeed)				//梯形加速，减少突然加速带来的影响
//				{
//					motor_spd+=2;
//					set_speed(motor_spd);
//				}
//				
				set_speed(mauual_motorspeed);	
				
				//控制运动速度
				if(rxbuffer2[0] == 0x02)
				{
					if(rxbuffer2[1] == 0x77 && rxbuffer2[2] == 0x77)			//车速选择
					{
						mauual_motorspeed += 5;
						if(mauual_motorspeed > 70)
							mauual_motorspeed = 70;														
					}
					else if(rxbuffer2[1] == 0x88 && rxbuffer2[2] == 0x88)		
					{
						mauual_motorspeed -= 5;
						if(mauual_motorspeed < 25)
							mauual_motorspeed = 25;
					}
					
					if(rxbuffer2[1] == 0x99 && rxbuffer2[2] == 0x99)		//手臂速度选择
					{
						manual_armspeed += 1;
						if(manual_armspeed > 10)
							manual_armspeed = 10;		
//						HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);			//			
					}
					else if(rxbuffer2[1] == 0x10 && rxbuffer2[2] == 0x10)		
					{
						manual_armspeed -= 1;
						if(manual_armspeed < 1)
							manual_armspeed = 1;
					}		
					
									
				}
				
				//控制车轮运动
				else if(rxbuffer2[0] == 0x01)
				{
					if(rxbuffer2[1] == 0x11 && rxbuffer2[2] == 0x11)		//前进指令
						motor_advance();
					else if(rxbuffer2[1] == 0x22 && rxbuffer2[2] == 0x22)		//后退指令
						motor_back();
					else if(rxbuffer2[1] == 0x33 && rxbuffer2[2] == 0x33)		//左平移指令
						motor_left();
					else if(rxbuffer2[1] == 0x44 && rxbuffer2[2] == 0x44)		//右平移指令
						motor_right();
					else if(rxbuffer2[1] == 0x55 && rxbuffer2[2] == 0x55)		//左转圈指令
						motor_lcircle();
					else if(rxbuffer2[1] == 0x66 && rxbuffer2[2] == 0x66)		//右转圈指令
						motor_rcircle();
					else if(rxbuffer2[1] == 0x34 && rxbuffer2[2] == 0x56)		//停车指令
					{
						motor_stop();
						motor_spd=15;
					}
				}
				//控制机械臂运动
				else if(rxbuffer2[0] == 0x03)
				{
					if(rxbuffer2[1] == 0x03 && rxbuffer2[2] == 0x03)		
					{
						arm_blueaction = 0;
						arm_blueaction2 = 0;
						realy_spd = 0;
					}	
					else
						arm_blueaction = 1;	
								
				}
				//机械臂复位指令
				if(rxbuffer2[0] == 0x04 && rxbuffer2[1] == 0x04)
				{
					reset_arm();					
				}
				//接收指令堆放指定位置
				if(rxbuffer2[0] == 0x05)
				{
					if(rxbuffer2[1] == 0x00 && platform_flag==0)
						platform_flag=1;
					else if(rxbuffer2[1] == 0x01)			//左边堆放
					{
							if(rxbuffer2[2] == 0x01 && num_blue[1]!=1)
							{
								put(800,1);
								num_blue[1]=1;
							}
							else if(rxbuffer2[2] == 0x02 && num_blue[2]!=1)
							{
								put(800,2);
								num_blue[2]=1;
							}
							else if(rxbuffer2[2] == 0x03 && num_blue[3]!=1)
							{
								put(800,3);
								num_blue[3]=1;
							}
					}	
					else if(rxbuffer2[1] == 0x02)			//左边堆放
					{
							if(rxbuffer2[2] == 0x01 && num_red[1]!=1)
							{
								put(800,4);
								num_red[1]=1;
							}
							else if(rxbuffer2[2] == 0x02 && num_red[2]!=1)
							{
								put(800,5);
								num_red[2]=1;
							}
							else if(rxbuffer2[2] == 0x03 && num_red[3]!=1)
							{
								put(800,6);
								num_red[3]=1;
							}
					}	
					else if(rxbuffer2[1] == 0x02)			//右边堆放
					{
							
					}							
				}
				//接收指令切换模式
				if(rxbuffer2[0] == 0x1a && rxbuffer2[1] == 0x1a)
				{
					blue_mode = 1;
				}
			}
				
			rx_point2 = 0;
		}
}

char uart_show2[30];
extern int arm_a;
extern int arm_b;
extern int arm_c;
extern int arm_d;
void blue_arm(void)
{
	if(arm_blueaction2 == 1)
	{	
		if(rxbuffer2[1] == 0x0a)		
		{
			if(rxbuffer2[2] == 0x0a) arm_a -= realy_spd;	
			else if(rxbuffer2[2] == 0x1a) arm_a += realy_spd;		
			arm_action(TIM_CHANNEL_1,arm_a);		
			if(realy_spd < manual_armspeed)
				realy_spd++;
			sprintf(uart_show2,"%4d",arm_a);
			HAL_UART_Transmit(&huart2,(uint8_t *)uart_show2,strlen(uart_show2),50);
		}
		else if(rxbuffer2[1] == 0x0b)		
		{
			if(rxbuffer2[2] == 0x0b) arm_b -= realy_spd;
			else if(rxbuffer2[2] == 0x1b) arm_b += realy_spd;
			arm_action(TIM_CHANNEL_2,arm_b);
			if(realy_spd < manual_armspeed)
				realy_spd++;
			sprintf(uart_show2,"%4d",arm_b);
			HAL_UART_Transmit(&huart2,(uint8_t *)uart_show2,strlen(uart_show2),50);
		}
		else if(rxbuffer2[1] == 0x0c)		
		{
			if(rxbuffer2[2] == 0x0c) arm_c += realy_spd;
			else if(rxbuffer2[2] == 0x1c) arm_c -= realy_spd;
			arm_action(TIM_CHANNEL_3,arm_c);
			if(realy_spd < manual_armspeed)
				realy_spd++;
			sprintf(uart_show2,"%4d",arm_c);
			HAL_UART_Transmit(&huart2,(uint8_t *)uart_show2,strlen(uart_show2),50);
		}
		else if( rxbuffer2[1] == 0x0d)		
		{
			if(rxbuffer2[2] == 0x0d) arm_d += realy_spd;
			else if(rxbuffer2[2] == 0x1d) arm_d -= realy_spd;
			arm_action(TIM_CHANNEL_4,arm_d);
			if(realy_spd < manual_armspeed)
				realy_spd++;
			sprintf(uart_show2,"%4d",arm_d);
			HAL_UART_Transmit(&huart2,(uint8_t *)uart_show2,strlen(uart_show2),50);
		}
		
		arm_blueaction2 = 0;
		memset(uart_show2,0,30);
	}
}
