 /* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
int i = 0, j = 0, k = 0, l = 0;

int start_move = 0;

int blue_speed;
int blue_dist;
int run_flag = 0;

char try[30];

int tim_number;
extern int motor_spd,mauual_motorspeed;

char num_blue[4] = {0,0,0,0};		//蓝方块存放情况
int blue_block=0;									//蓝方块存放数量
char num_red[4] = {0,0,0,0};		
int red_block=0;
int pile_action1=0;
int pile_action2=0;
int platform_flag = 0;
int text = 0;									//设定的任务
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void path_planning(void);			//路径规划

void the_pile(void);					//堆放计划
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);	//开启pwm模式，驱动电机
	
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4);	//开启pwm模式，驱动舵机
	
	HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim8,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim5,TIM_CHANNEL_ALL);		//开启编码器模式，记录转速
	
	HAL_UART_Receive_IT(&huart1,&rxdat,1);
	HAL_UART_Receive_IT(&huart2,&rxdat2,1);
	
	HAL_TIM_Base_Start_IT(&htim6);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
	
	reset_arm();
	HAL_Delay(20);
	set_speed(25);
	
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */	
		the_uartproc();	

		path_planning();

		blue_arm();	
				
		the_pile();
		
		if(platform_flag==1)
		{
			place_platform(800);
			return_mid(800);
			platform_flag=2;
		}
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
//	char tim_show[30];
	if(htim -> Instance == TIM6)
	{
		i = i + get_encoder1();
//		j = j + get_encoder2();	
//		k = k + get_encoder3();	
//		l = l + get_encoder4();			
//		sprintf(tim_show,"%4d  %4d  %4d  %4d\r\n",i,j,k,l);
//		HAL_UART_Transmit(&huart1,(uint8_t *)tim_show,strlen(tim_show),50);

		if(arm_blueaction == 1)
			arm_blueaction2 =1;	
			
//			tim_number++;
	}
}

void path_planning(void)
{			
	if(start_move == 1)									//路径规划完成后运行
	{
		for(int j=1;j < move_flag;j++)
		{
			if(order[j].spd == 1)					//速度选择
				blue_speed = 30;
			else if(order[j].spd == 2)
				blue_speed = 50;
			else if(order[j].spd == 3)
				blue_speed = 80;
	
			order[j].dist = order[j].dist * 10;  //路程单位转换，cm变为mm
			
			i = 0;			
			while(move_distance(order[j].mode,order[j].dist,blue_speed));
			HAL_Delay(10);
		}
		start_move = 0;
	}
	
	if(run_flag == 1)										//运行最近一条指令
	{
		if(order[move_flag].spd == 1)					//速度选择
			blue_speed = 30;
		else if(order[move_flag].spd == 2)
			blue_speed = 50;
		else if(order[move_flag].spd == 3)
			blue_speed = 70;		
	
		blue_dist = order[move_flag].dist * 10;  //路程单位转换，cm变为mm
			
		i = 0;
		while(move_distance(order[move_flag].mode,blue_dist,blue_speed));
		run_flag = 0;
	}
	
	if(run_flag == 2)						//返回到上次位置
	{
		i=0;
		if(order[move_flag].mode%2 == 1)
			while(move_distance(order[move_flag].mode+1,blue_dist,blue_speed));
		else if(order[move_flag].mode%2 == 0)
			while(move_distance(order[move_flag].mode-1,blue_dist,blue_speed));
		run_flag = 0;
	}

}

void blue_action(void)
{
	if(num_blue[blue_block] !=1)
	{
		num_blue[blue_block] =1;
		put(800,blue_block);
		pile_action1=0;
	}
	if(num_blue[3] !=1)
		HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);
}
void red_action(void)
{
	if(num_red[red_block] !=1)
	{
		num_red[red_block] =1;
		put(800,red_block+3);
		pile_action2=0;
	}
	if(num_red[3] !=1)
		HAL_UART_Transmit(&huart1,(uint8_t *)"1",1,50);
}
void the_pile(void)
{
	if(text == 1)
	{
		if(pile_action1 ==1)
		{
			blue_action();			
			pile_action1 =0;
			if(num_blue[3] ==1)
				start_move = 1;
		}
	}
	else if(text == 2)
	{
		if(pile_action2 ==1)
		{
			red_action();
			if(num_red[3] ==1)
				start_move = 1;
			pile_action2 =0;
		}		
	}
	else if(text ==3)
	{
		if(pile_action1 ==1)
		{
			blue_action();
			pile_action1 =0;
		}
		else if(pile_action2 ==1)
		{
			red_action();
			pile_action2 =0;
		}
		if((num_blue[3] ==1) && (num_red[3] == 1))
		{
			start_move =1;
		}
	}	
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
