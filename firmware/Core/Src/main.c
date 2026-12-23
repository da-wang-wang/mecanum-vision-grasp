/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "motor.h"
#include "MOVE.h"
#include "servo.h"
#include "robot_config.h"   /* 全部可调参数集中在此头文件，main.c只看流程 */
#include "robot_state.h"    /* 运行记忆集中成结构体：VisionData/g_visrx/VisionNavState/g_nav */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 参数看 robot_config.h，状态结构看 robot_state.h；这里只剩流程代码。
 * 原参数分类：
 *   一、L09视觉靠近参数（速度/死区/容差/超时）
 *   二、L10机械臂参数（各轴脉宽/各步等待拍数）
 *   三、360°扫描参数
 * main.c 从这里开始只保留状态、函数和流程，不再堆参数。
 * 原先未使用的 VA_STEER_MAX、VA_STEER_DIV、VA_REALIGN_ERR 已删除。 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 蓝牙USART2：中断只收1字节，g_bt_cmd把命令交给主循环 ---- */
uint8_t rx1, rx2;                       /* USART1/2单字节中断接收暂存 */
volatile uint8_t g_bt_cmd = 0;          /* 蓝牙最新单字节ASCII命令，主循环取走处理 */
static volatile uint8_t g_bt_speed = 25; /* 手动车速档位25..70，每按一次+/-改5 */

/* ---- 视觉：USART1中断写、主循环读；结构体字段含义见robot_state.h ---- */
static VisionData g_vis = {0, 2, 0, 0, 0, 0, 0, 0, 0}; /* valid=0,color=2,cx,cy,w,h,pixels,seq,last_tick */
static VisionRx g_visrx;                /* 拼14字节帧用的buf[14]和idx，只在Vision_Feed()中用 */

volatile int32_t g_enc[4];              /* 四轮累计编码器脉冲，motor.c更新，遥测/里程用 */
/* TIM6每10ms中断一次并g_tick++：1拍=10ms，120拍=1.2s，300拍=3.0s */
volatile uint32_t g_tick;

/* ---- 视觉靠近/机械臂/360扫描的全部状态记忆：字段说明见robot_state.h ---- */
/* 原来散落的s_nav_xxx变量全部收进g_nav：例如g_nav.state、g_nav.target_w。 */
static VisionNavState g_nav;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* 本文件内部函数前置声明已移至robot_state.h，避免顶部重复 */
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
/* USER CODE BEGIN 2 */
/* ---- PWM ---- */
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);   // ??

HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);   // ???

  /* 舵机回初始位置 */

  Servo_Init();

/* ---- ??? ---- */
HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);

/* ---- 10ms tick ---- */
HAL_TIM_Base_Start_IT(&htim6);

/* ---- uart rx (interrupt) ---- */
HAL_UART_Receive_IT(&huart1, &rx1, 1);
HAL_UART_Receive_IT(&huart2, &rx2, 1);

//Car_ForwardMM(500, 40);
//HAL_Delay(2000);
//Car_ForwardMM(500, 40);
  /* ============================================================
   *              L07 动作测试区（10 个动作）
   * ------------------------------------------------------------
   * 【位置索引】代码都在哪：
   *   方向符号表（+ - 0）   ->  MDK-ARM\MOVE.c  第 30~40 行
   *   单个动作实现          ->  MDK-ARM\MOVE.c  Car_Forward / Car_ShiftLeft ...
   *   走固定距离            ->  MDK-ARM\MOVE.c  Car_MoveMM()
   *   速度环 PID            ->  BSP\motor.c     SpeedLoop_Update()
   *   电机方向 + PWM        ->  BSP\motor.c     Motor_LF / Motor_RF ...
   * ------------------------------------------------------------
   * 【参数说明】
   *   距离：毫米（mm）
   *   速度：脉冲/10ms      15 ≈ 180mm/s    25 ≈ 300mm/s
   * ------------------------------------------------------------
   * 【怎么只测一个动作】
   *   在不要的那行最前面加 // 即可注释掉
   * ============================================================ */

//  /* ① 前进 500mm */
//  Car_ForwardMM(500, 15);
//  HAL_Delay(800);

//  /* ② 后退 500mm */
//  Car_MoveMM(DIR_BACK, 500, 15);
//  HAL_Delay(800);
//  /* ④ 右平移 300mm（车身不转） */
//  Car_MoveMM(DIR_RIGHT,500, 15);
//  HAL_Delay(800);

//  /* ③ 左平移 300mm（车身不转） */
//  Car_MoveMM(DIR_LEFT, 500, 15);
//  HAL_Delay(800);


//  /* ⑤ 左前斜 300mm（45° 斜走） */
//  Car_MoveMM(DIR_FWD_LEFT, 300, 20);
//  HAL_Delay(800);

//  /* ⑥ 右前斜 300mm */
//  Car_MoveMM(DIR_FWD_RIGHT, 300, 20);
//  HAL_Delay(800);

//  /* ⑦ 左后斜 300mm */
//  Car_MoveMM(DIR_BACK_LEFT, 300, 20);
//  HAL_Delay(800);

//  /* ⑧ 右后斜 300mm */
//  Car_MoveMM(DIR_BACK_RIGHT, 300, 20);
//  HAL_Delay(800);

///* ⑨ 原地左转 90 度（角度闭环） */
//Car_SpinAngle(360, 15);
//HAL_Delay(800);

///* ⑩ 原地右转 90 度 */
//Car_SpinAngle(-360, 15);
//HAL_Delay(800);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ---- 蓝牙单字符命令（115200 8N1）----
     * 底盘: F 前进  B 后退  L 左平移  R 右平移
     *       Q 左转圈  E 右转圈  0 停车（1 仍为前进）
     * 调速: + / -   每次 5，范围 25..70，默认 25
     * 机械臂: q/w=A-/+  e/r=B-/+  t/y=C-/+  u/i=D-/+（每次 20us）
     *         m=四轴复位
     * 绝对脉宽仍用 7 字节帧: 11 06 A1..A4 低 高 12 23
     */
    if (g_bt_cmd != 0)
    {
        uint8_t cmd = g_bt_cmd;
        g_bt_cmd = 0;

        /* 视觉靠近：v记录抓取位目标，V开始，0随时急停。 */
        if (cmd == 'v')
        {
            VisionNav_RecordTarget();
            cmd = 0;
        }
        else if (cmd == 'V')
        {
            g_nav.auto_grasp = 0;
            VisionNav_Begin();
            cmd = 0;
        }
        else if (cmd == 'H')
        {
            if (!VisionNav_IsActive())
            {
                g_nav.auto_grasp = 1;
                VisionNav_Begin();
                if (g_nav.error != VNAV_ERR_NONE) g_nav.auto_grasp = 0;
            }
            cmd = 0;
        }
        else if (cmd == 'T' || cmd == 'S')
        {
            if (!VisionNav_IsActive())
            {
                g_nav.auto_grasp = (cmd == 'T') ? 1 : 0;
                VisionNav_BeginScan();
                if (g_nav.error != VNAV_ERR_NONE) g_nav.auto_grasp = 0;
            }
            cmd = 0;
        }
        else if (cmd == 'G')
        {
            g_nav.auto_grasp = 0;
            VisionNav_BeginGrasp();     /* 仅在N=4已到位后允许，自动开爪→夹紧→抬起 */
            cmd = 0;
        }
        else if (cmd == '0')
        {
            VisionNav_ManualStop();     /* 复位状态并 Car_Stop */
        }
        else if (VisionNav_IsActive())
        {
            cmd = 0;                   /* 自动靠近中不接受手动/机械臂指令，只认0 */
        }
        else
        {
            g_nav.state = VNAV_IDLE;   /* 其他手动操作离开已完成/失败提示 */
        }

        switch (cmd)
        {
        case '1':
        case 'F': Car_Forward(g_bt_speed); break;
        case 'B': Car_Back(g_bt_speed);    break;
        case 'L': Car_ShiftLeft(g_bt_speed);  break;
        case 'R': Car_ShiftRight(g_bt_speed); break;
        case 'Q': Car_SpinLeft(g_bt_speed);   break;
        case 'E': Car_SpinRight(g_bt_speed);  break;
        case '0': Car_Stop();      break;
        case '+':
            if (g_bt_speed <= 65) { g_bt_speed += 5; }
            break;
        case '-':
            if (g_bt_speed >= 30) { g_bt_speed -= 5; }
            break;

        case 'q': Servo_Jog(1, -20); break;
        case 'w': Servo_Jog(1,  20); break;
        case 'e': Servo_Jog(2, -20); break;
        case 'r': Servo_Jog(2,  20); break;
        case 't': Servo_Jog(3, -20); break;
        case 'y': Servo_Jog(3,  20); break;
        case 'u': Servo_Jog(4, -20); break;
        case 'i': Servo_Jog(4,  20); break;

        case 'm': Servo_Reset(); break;
        default: break;
        }
    }

    /* 喂视觉滤波/推进自动靠近状态机；非自动状态时只维护历史样本。 */
    VisionNav_Service();

    /* ---- 每 100ms 打印速度环 ---- */
    {
        static uint32_t last_print = 0;
        char txbuf[64];
        int  n;
        if ((g_tick - last_print) >= 10)
        {
            last_print = g_tick;
            n = sprintf(txbuf, "T=%ld A=%ld O=%ld D=%ld\r\n",
                        (long)((g_wheel_target[0]+g_wheel_target[1]+g_wheel_target[2]+g_wheel_target[3])/4),
                        (long)g_act_speed, (long)g_pid_out, (long)g_odo);
            HAL_UART_Transmit(&huart2, (uint8_t *)txbuf, n, 100);
            n = sprintf(txbuf, "U=%u\r\n", (unsigned int)g_bt_speed);
            HAL_UART_Transmit(&huart2, (uint8_t *)txbuf, n, 100);
        }
    }

    /* ---- 每 200ms 打印视觉数据 ---- */
    {
        static uint32_t last_vis = 0;
        char vbuf[80];
        int  vn;
        if ((g_tick - last_vis) >= 20)
        {
            last_vis = g_tick;
            vn = sprintf(vbuf, "V=%d C=%d X=%d Y=%d W=%d H=%d\r\n",
                         g_vis.valid, g_vis.color, (int)g_vis.cx, (int)g_vis.cy,
                         g_vis.w, g_vis.h);
            HAL_UART_Transmit(&huart2, (uint8_t *)vbuf, vn, 100);

            vn = sprintf(vbuf, "S=%ld,%ld,%ld,%ld\r\n",
                         (long)g_servo[0], (long)g_servo[1],
                         (long)g_servo[2], (long)g_servo[3]);
            HAL_UART_Transmit(&huart2, (uint8_t *)vbuf, vn, 100);

            /* L09视觉靠近状态：N=状态 W=滤波后宽度 X=滤波后中心
             * TW/TX=标定目标宽度/中心 R=停稳后重试次数 C=是否已有目标 */
            vn = sprintf(vbuf, "N=%u,W=%u,TW=%u,X=%u,TX=%u,R=%u,C=%u,E=%u\r\n",
                         (unsigned int)g_nav.state, (unsigned int)g_nav.w_filt,
                         (unsigned int)g_nav.target_w, (unsigned int)g_nav.cx_filt,
                         (unsigned int)g_nav.target_cx, (unsigned int)g_nav.retries,
                         (unsigned int)g_nav.has_target, (unsigned int)g_nav.error);
            HAL_UART_Transmit(&huart2, (uint8_t *)vbuf, vn, 100);
        }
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
/* ---- 蓝牙 7 字节帧：11 06 轴 低 高 12 23 ---- */
static uint8_t s_bt_buf[7];
static uint8_t s_bt_idx = 0;

static void BtServo_Feed(uint8_t b)
{
    if (s_bt_idx == 0)
    {
        if (b == 0x11) { s_bt_buf[0] = b; s_bt_idx = 1; }
        return;
    }

    s_bt_buf[s_bt_idx++] = b;

    if (s_bt_idx >= 7)
    {
        if (s_bt_buf[5] == 0x12 && s_bt_buf[6] == 0x23 &&
            s_bt_buf[1] == 0x06 && (s_bt_buf[2] & 0xF0) == 0xA0)
        {
            int axis = (int)(s_bt_buf[2] & 0x0F);          /* 0xA1..0xA4 -> 1..4 */
            int us   = (int)s_bt_buf[3] | ((int)s_bt_buf[4] << 8);
            if (axis >= 1 && axis <= 4) { Servo_SetPulse(axis, us); }
        }
        s_bt_idx = 0;
    }
}

static void Vision_Feed(uint8_t b)
{
    uint8_t i, sum;
    uint16_t cx, cy, w, h, px;
    uint8_t found;

    if (g_visrx.idx == 0)
    {
        if (b == 0xAB) { g_visrx.buf[0] = b; g_visrx.idx = 1; }
        return;
    }

    g_visrx.buf[g_visrx.idx++] = b;

    if (g_visrx.idx >= 14)
    {
        sum = 0;
        for (i = 0; i < 13; i++) sum += g_visrx.buf[i];
        if (sum == g_visrx.buf[13])
        {
            found = g_visrx.buf[1];
            cx = (uint16_t)g_visrx.buf[2] | ((uint16_t)g_visrx.buf[3] << 8);
            cy = (uint16_t)g_visrx.buf[4] | ((uint16_t)g_visrx.buf[5] << 8);
            w  = (uint16_t)g_visrx.buf[6] | ((uint16_t)g_visrx.buf[7] << 8);
            h  = (uint16_t)g_visrx.buf[8] | ((uint16_t)g_visrx.buf[9] << 8);
            px = (uint16_t)g_visrx.buf[10] | ((uint16_t)g_visrx.buf[11] << 8);
            g_vis.last_tick = g_tick;
            g_vis.seq++;
            if (found == 1 && cx < 800 && cy < 480 && w > 0 && w <= 800 && h > 0 && h <= 480)
            {
                g_vis.color = 2;
                g_vis.cx = cx;
                g_vis.cy = cy;
                g_vis.w = w;
                g_vis.h = h;
                g_vis.pixels = px;
                g_vis.valid = 1;
            }
            else
            {
                g_vis.valid = 0;       /* 包括found=0的“没有红块”心跳帧 */
                g_vis.color = 0;
                g_vis.cx = 0; g_vis.cy = 0; g_vis.w = 0; g_vis.h = 0; g_vis.pixels = 0;
            }
        }
        g_visrx.idx = 0;
    }
}

/* ======================= L09 视觉靠近控制 =======================
 * 由蓝牙单字符控制：
 *   v : 在手动摆好的抓取位记录目标宽度/横向中心（车辆须停稳）
 *   V : 开始红块视觉靠近；DONE后自动停车，等人工抓取
 *   0 : 任何时候强制退出自动并停车
 * 控制律先求稳：先原地对中，再低速直行并按左右误差微调；
 * 大小进入近区减速，达到目标前留少量提前量，停稳后复测。
 * 本版只负责“开到尺寸合适的位置并停稳”，不自动动机械臂。
 * ============================================================= */
static int VisionNav_Abs(int v) { return (v < 0) ? -v : v; }

static uint16_t VisionNav_MedianRecent(uint8_t want)
{
    uint16_t tmp[NAV_HIST_N];
    uint8_t n, i, j;
    uint16_t key;

    n = g_nav.hist_count;
    if (n > want) n = want;
    if (n == 0) return 0;
    for (i = 0; i < n; i++)
    {
        j = (uint8_t)((g_nav.hist_pos + NAV_HIST_N - 1u - i) % NAV_HIST_N);
        tmp[i] = g_nav.hist_w[j];
    }
    for (i = 1; i < n; i++)
    {
        key = tmp[i]; j = i;
        while (j > 0 && tmp[j - 1] > key) { tmp[j] = tmp[j - 1]; j--; }
        tmp[j] = key;
    }
    return tmp[n / 2u];
}

/* 和上面相同，但读cx历史。单独写是为了避免指针/类型差异，代码很小。 */
static uint16_t VisionNav_MedianRecentCx(uint8_t want)
{
    uint16_t tmp[NAV_HIST_N];
    uint8_t n, i, j;
    uint16_t key;

    n = g_nav.hist_count;
    if (n > want) n = want;
    if (n == 0) return 0;
    for (i = 0; i < n; i++)
    {
        j = (uint8_t)((g_nav.hist_pos + NAV_HIST_N - 1u - i) % NAV_HIST_N);
        tmp[i] = g_nav.hist_cx[j];
    }
    for (i = 1; i < n; i++)
    {
        key = tmp[i]; j = i;
        while (j > 0 && tmp[j - 1] > key) { tmp[j] = tmp[j - 1]; j--; }
        tmp[j] = key;
    }
    return tmp[n / 2u];
}

static uint8_t VisionNav_Fresh(void)
{
    if (!g_vis.valid) return 0;
    if ((uint32_t)(g_tick - g_vis.last_tick) > VIS_STALE_TICKS) return 0;
    return 1;
}

static uint8_t VisionNav_IsActive(void)
{
    return (g_nav.state >= VNAV_ALIGN && g_nav.state <= VNAV_SCAN_FOUND &&
            g_nav.state != VNAV_DONE && g_nav.state != VNAV_TOO_CLOSE &&
            g_nav.state != VNAV_LOST && g_nav.state != VNAV_TIMEOUT &&
            g_nav.state != VNAV_UNDERSHOOT);
}

static void VisionNav_ConsumeFrame(void)
{
    if (g_vis.seq == g_nav.seen_seq) return;
    g_nav.seen_seq = g_vis.seq;
    if (!g_vis.valid) return;
    g_nav.hist_w[g_nav.hist_pos] = g_vis.w;
    g_nav.hist_cx[g_nav.hist_pos] = g_vis.cx;
    g_nav.hist_pos++;
    if (g_nav.hist_pos >= NAV_HIST_N) g_nav.hist_pos = 0;
    if (g_nav.hist_count < NAV_HIST_N) g_nav.hist_count++;
    g_nav.w_filt = VisionNav_MedianRecent(VA_FILTER_N);
    g_nav.cx_filt = VisionNav_MedianRecentCx(VA_FILTER_N);
}

static int VisionNav_TurnAlign(int err)
{
    int mag = VisionNav_Abs(err) / VA_ALIGN_DIV;
    if (mag < VA_TURN_MIN) mag = VA_TURN_MIN;
    if (mag > VA_TURN_MAX) mag = VA_TURN_MAX;
    return (err >= 0 ? mag : -mag) * VA_TURN_SIGN;
}

/* 第0次用完整提前量防止冲过头；停稳发现仍偏小后，每次重试把提前量减半，
 * 以更小的步幅补近目标尺寸。 */
static int VisionNav_StopAtW(void)
{
    int ahead = VA_STOP_AHEAD_PX;
    uint8_t r = g_nav.retries;
    while (r > 0 && ahead > 1) { ahead /= 2; r--; }
    return (int)g_nav.target_w - ahead;
}

static void VisionNav_Charge(void)
{
    if (g_nav.state == VNAV_ALIGN)
    {
        int err = (int)g_nav.cx_filt - (int)g_nav.target_cx;
        if (VisionNav_Abs(err) <= VA_CX_DEADBAND)
        {
            /* 进入死区：先停止转向、等300ms滑行完全结束，再数稳定帧。 */
            g_nav.turn_frames = 0;
            if (g_nav.turn_phase == 0 || g_nav.turn_phase == 1)
            {
                Car_Stop();
                g_nav.turn_phase = 2;
                g_nav.aligned_count = 0;
                return;
            }
            if (g_nav.turn_phase == 2)
            {
                if (g_coast_ticks > 0) return;
                g_nav.turn_phase = 3;
                g_nav.aligned_count = 0;
            }
            if (g_coast_ticks > 0)
            {
                g_nav.turn_phase = 2;
                g_nav.aligned_count = 0;
                return;
            }
            g_nav.aligned_count++;
            if (g_nav.aligned_count >= VA_ALIGN_CONFIRM)
            {
                g_nav.aligned_count = 0;
                g_nav.turn_phase = 0;
                if ((int)g_nav.w_filt >= VisionNav_StopAtW())
                {
                    Car_Stop();
                    g_nav.settle_tick = g_tick;
                    g_nav.state = VNAV_SETTLE;
                }
                else
                {
                    g_nav.state = VNAV_DRIVE;
                }
            }
        }
        else
        {
            /* 一次只给1个视觉帧的转向脉冲，然后必须停车让它滑行完再测。
             * 小误差用3/10ms，大误差最多4/10ms；绝不再连续追着转。 */
            g_nav.aligned_count = 0;
            if (g_nav.turn_phase == 0)
            {
                if (g_coast_ticks > 0) { g_nav.turn_phase = 2; return; }
                g_nav.turn_frames = ALIGN_PULSE_FRAMES;
                Car_Mix(0, VisionNav_TurnAlign(err), 0);
                g_nav.turn_frames--;
                g_nav.turn_phase = 1;
            }
            else if (g_nav.turn_phase == 1)
            {
                Car_Stop();                 /* 脉冲已持续约50ms，立即结束通电进入滑行 */
                g_nav.turn_frames = 0;
                g_nav.turn_phase = 2;
            }
            else if (g_nav.turn_phase == 2)
            {
                if (g_coast_ticks == 0) g_nav.turn_phase = 0;
            }
            else
            {
                Car_Stop();                 /* 计数中又漂出死区：重新停稳，不允许连转 */
                g_nav.turn_phase = 2;
            }
        }
        return;
    }

    if (g_nav.state == VNAV_DRIVE)
    {
        int err = (int)g_nav.cx_filt - (int)g_nav.target_cx;
        int base;
        /* ① 先直行到离目标物块较近的预对中点（W到目标的78%），
         *    未到之前不因普通横向误差频繁修正，更不边走边左右追。 */
        if (!g_nav.prealigned &&
            (uint32_t)g_nav.w_filt * 100u >= (uint32_t)g_nav.target_w * VA_PREALIGN_RATIO_PCT)
        {
            Car_Stop();
            g_nav.prealigned = 1;
            g_nav.aligned_count = 0;
            g_nav.turn_phase = 0;
            g_nav.state = VNAV_ALIGN;
            return;
        }
        /* ② 太远时若偏得非常离谱才提前对中；近区则严格保持±20px，偏差大了
         *    也是先停稳再脉冲对中，不在行进中连续转向。 */
        if (VisionNav_Abs(err) > (g_nav.prealigned ? VA_CX_DEADBAND : VA_COARSE_MAX_ERR))
        {
            Car_Stop();
            g_nav.aligned_count = 0;
            g_nav.turn_phase = 0;
            g_nav.turn_frames = 0;
            g_nav.state = VNAV_ALIGN;
            return;
        }
        if ((int)g_nav.w_filt >= VisionNav_StopAtW())
        {
            Car_Stop();
            g_nav.settle_tick = g_tick;
            g_nav.state = VNAV_SETTLE;
            return;
        }
        base = VA_FAR_SPEED;
        if ((uint32_t)g_nav.w_filt * 100u >= (uint32_t)g_nav.target_w * VA_SLOW_RATIO_PCT)
            base = VA_NEAR_SPEED;
        Car_Mix(base, 0, 0);
        return;
    }

    if (g_nav.state == VNAV_SETTLE)
    {
        int err;
        if ((uint32_t)(g_tick - g_nav.settle_tick) < VA_SETTLE_TICKS) return;
        err = (int)g_nav.cx_filt - (int)g_nav.target_cx;
        if (VisionNav_Abs(err) > VA_CX_DEADBAND)
        {
            g_nav.aligned_count = 0;
            g_nav.turn_phase = 0;
            g_nav.turn_frames = 0;
            g_nav.state = VNAV_ALIGN;
            return;
        }
        if (VisionNav_Abs((int)g_nav.w_filt - (int)g_nav.target_w) <= VA_SIZE_TOL_PX)
        {
            g_nav.state = VNAV_DONE;
            if (g_nav.auto_grasp)
            {
                g_nav.auto_grasp = 0;
                VisionNav_BeginGrasp();     /* H一键模式：到位后直接开始夹取 */
            }
            return;
        }
        if ((int)g_nav.w_filt > (int)g_nav.target_w + VA_SIZE_TOL_PX)
        {
            if (g_nav.backoffs < VA_MAX_BACKOFFS)
            {
                g_nav.backoffs++;
                g_nav.backoff_frames = 0;
                g_nav.state = VNAV_BACKOFF; /* 过近：小步倒车后停稳重测 */
            }
            else
            {
                g_nav.state = VNAV_TOO_CLOSE; /* 多次仍过近，交人工处理 */
                g_nav.auto_grasp = 0;
            }
            return;
        }
        if (g_nav.retries >= VA_MAX_RETRIES)
        {
            g_nav.state = VNAV_UNDERSHOOT;
            g_nav.auto_grasp = 0;
            return;
        }
        g_nav.retries++;
        g_nav.state = VNAV_DRIVE;           /* 仍偏小：已停稳，低速再靠近一点 */
        return;
    }

    if (g_nav.state == VNAV_BACKOFF)
    {
        if (g_nav.backoff_frames < VA_BACKOFF_FRAMES)
        {
            Car_Mix(-VA_BACKOFF_SPEED, 0, 0);
            g_nav.backoff_frames++;
        }
        else
        {
            Car_Stop();
            g_nav.settle_tick = g_tick;
            g_nav.state = VNAV_SETTLE;
        }
        return;
    }
}

/* 自动抓取阶段不依赖红块仍可见：夹爪会遮挡红块，视觉失效不能打断抬臂。
 * 但任何时刻收到蓝牙'0'都能立刻中止后续步骤；当前这一步的舵机保持目标。 */
static void VisionNav_ServiceGrasp(void)
{
    if (g_nav.state == VNAV_GRASP_OPEN)
    {
        if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_MOVE_TICKS)
        {
            Servo_SetPulse(4, L10_CLOSE_D);      /* 夹紧 */
            g_nav.grasp_tick = g_tick;
            g_nav.state = VNAV_GRASP_CLOSE;
        }
    }
    else if (g_nav.state == VNAV_GRASP_CLOSE)
    {
        if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_CLOSE_TICKS)
        {
            /* 保持D夹紧，只把C脉宽减小（C-向上）抬起；A/B保持抓取位。 */
            Servo_SetPulse(1, L10_POSE_A);
            Servo_SetPulse(2, L10_POSE_B);
            Servo_SetPulse(3, L10_LIFT_C);
            Servo_SetPulse(4, L10_CLOSE_D);
            g_nav.grasp_tick = g_tick;
            g_nav.state = VNAV_GRASP_LIFT;
        }
    }
    else if (g_nav.state == VNAV_GRASP_LIFT)
    {
        if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_LIFT_TICKS)
        {
            /* 抓稳并抬起后才开始转移。A、B、C三个轴在同一个周期里一起下发；
             * D继续1850夹紧，等三个轴同时动作的保守时间结束后才松爪。 */
            Servo_SetPulse(1, L10_PLACE_A);
            Servo_SetPulse(2, L10_PLACE_B);
            Servo_SetPulse(3, L10_PLACE_C);
            Servo_SetPulse(4, L10_CLOSE_D);
            g_nav.grasp_tick = g_tick;
            g_nav.state = VNAV_PLACE_MOVE;
        }
    }
    else if (g_nav.state == VNAV_PLACE_MOVE)
    {
        if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_PLACE_TICKS)
        {
            /* A/B/C已经同时动作并等够时间；此刻最后才单独松夹爪。 */
            Servo_SetPulse(4, L10_RELEASE_D);
            g_nav.grasp_tick = g_tick;
            g_nav.state = VNAV_PLACE_RELEASE;
        }
    }
    else if (g_nav.state == VNAV_PLACE_RELEASE)
    {
        if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_RELEASE_TICKS)
            g_nav.state = VNAV_PLACE_DONE;       /* 已保持目标姿势并松爪 */
    }
}

/* 360°非阻塞扫描。状态VNAV_SCAN时每10ms主循环把速度环目标保持为慢右转；
 * 不调用阻塞的Car_SpinAngle，所以蓝牙0、遥测和其他状态更新不断。
 * g_odo到达Car_SpinPulses(360)即一整圈；找到红块会先停车等滑行结束，
 * 若停稳后红块仍在视野中，就直接进入正常对中→靠近流程。 */
static void VisionNav_ServiceScan(void)
{
    if (g_nav.state == VNAV_SCAN)
    {
        if ((uint32_t)(g_tick - g_nav.scan_tick) > VA_SCAN_TIMEOUT_TICKS)
        {
            Car_Stop();
            g_nav.state = VNAV_SCAN_FAIL;
            g_nav.auto_grasp = 0;
            return;
        }
        if (g_vis.seq != g_nav.scan_eval_seq)
        {
            g_nav.scan_eval_seq = g_vis.seq;
            if (VisionNav_Fresh())
            {
                g_nav.scan_seen++;
                if (g_nav.scan_seen >= VA_SCAN_FOUND_FRAMES)
                {
                    Car_Stop();
                    g_nav.scan_seen = 0;
                    g_nav.scan_found_tick = g_tick;
                    g_nav.state = VNAV_SCAN_FOUND;
                    return;
                }
            }
            else
            {
                g_nav.scan_seen = 0;
            }
        }
        if ((int32_t)(g_odo - g_nav.scan_start_odo) >= g_nav.scan_target)
        {
            Car_Stop();
            g_nav.state = VNAV_SCAN_FAIL;     /* 一整圈都没连续看到3帧 */
            g_nav.auto_grasp = 0;
            return;
        }
        Car_SpinRight(VA_SCAN_SPEED);
        return;
    }

    if (g_nav.state == VNAV_SCAN_FOUND)
    {
        if ((uint32_t)(g_tick - g_nav.scan_found_tick) < VA_SCAN_SETTLE_TICKS) return;
        if (VisionNav_Fresh())
        {
            /* 停车滑行结束后红块仍在视野中：开始原来的视觉对中/靠近。 */
            g_nav.error = VNAV_ERR_NONE;
            g_nav.aligned_count = 0;
            g_nav.turn_phase = 0;
            g_nav.turn_frames = 0;
            g_nav.retries = 0;
            g_nav.backoffs = 0;
            g_nav.prealigned = 0;
            g_nav.start_tick = g_tick;
            g_nav.w_filt = VisionNav_MedianRecent(VA_FILTER_N);
            g_nav.cx_filt = VisionNav_MedianRecentCx(VA_FILTER_N);
            g_nav.state = VNAV_ALIGN;
        }
        else
        {
            /* 滑行时红块转出视野了：没有锁丢目标，继续把剩余角度扫完。 */
            g_nav.scan_seen = 0;
            g_nav.scan_eval_seq = g_vis.seq;
            g_nav.state = VNAV_SCAN;
        }
    }
}

static void VisionNav_Service(void)
{
    static uint16_t last_eval_seq = 0;
    VisionNav_ConsumeFrame();
    if (!VisionNav_IsActive()) return;

    if (g_nav.state == VNAV_SCAN || g_nav.state == VNAV_SCAN_FOUND)
    {
        VisionNav_ServiceScan();
        return;
    }

    if (g_nav.state >= VNAV_GRASP_OPEN)
    {
        VisionNav_ServiceGrasp();
        return;
    }

    if ((uint32_t)(g_tick - g_nav.start_tick) > VA_TIMEOUT_TICKS)
    {
        Car_Stop();
        g_nav.state = VNAV_TIMEOUT;
        g_nav.auto_grasp = 0;
        return;
    }
    if (!VisionNav_Fresh())
    {
        if ((uint32_t)(g_tick - g_vis.last_tick) > VIS_STALE_TICKS)
        {
            Car_Stop();
            g_nav.state = VNAV_LOST;
            g_nav.auto_grasp = 0;
        }
        return;
    }
    if (g_vis.seq == last_eval_seq) return;
    last_eval_seq = g_vis.seq;
    VisionNav_Charge();
}

static void VisionNav_RecordTarget(void)
{
    uint16_t tw, tx;
    if (VisionNav_IsActive() || g_wheel_target[0] || g_wheel_target[1] ||
        g_wheel_target[2] || g_wheel_target[3] || g_coast_ticks > 0 || VisionNav_Abs(g_act_speed) > 2)
    {
        g_nav.error = VNAV_ERR_MOVING;
        return;
    }
    if (!VisionNav_Fresh() || g_nav.hist_count < NAV_CAL_MIN_SAMPLES)
    {
        g_nav.error = VNAV_ERR_NO_FRAMES;
        return;
    }
    tw = VisionNav_MedianRecent(NAV_HIST_N);
    tx = VisionNav_MedianRecentCx(NAV_HIST_N);
    if (tw < 20 || tw > 700 || tx >= 800)
    {
        g_nav.error = VNAV_ERR_BAD_TARGET;
        return;
    }
    g_nav.target_w = tw;
    g_nav.target_cx = tx;
    g_nav.has_target = 1;
    g_nav.error = VNAV_ERR_NONE;
}

static void VisionNav_Begin(void)
{
    if (VisionNav_IsActive())
    {
        g_nav.error = VNAV_ERR_NOT_READY;   /* 自动流程未结束，不叠加/重启 */
        return;
    }
    Car_Stop();                            /* 无论是否能启动都先停车 */
    if (!g_nav.has_target || g_nav.target_w < 20 || g_nav.target_cx >= 800)
    {
        g_nav.error = VNAV_ERR_NOT_CALIBRATED;
        return;
    }
    if (!VisionNav_Fresh() || g_nav.hist_count < NAV_CAL_MIN_SAMPLES)
    {
        g_nav.error = VNAV_ERR_NO_FRAMES;
        return;
    }
    g_nav.error = VNAV_ERR_NONE;
    g_nav.aligned_count = 0;
    g_nav.turn_phase = 0;
    g_nav.turn_frames = 0;
    g_nav.prealigned = 0;
    g_nav.retries = 0;
    g_nav.backoffs = 0;
    g_nav.start_tick = g_tick;
    g_nav.w_filt = VisionNav_MedianRecent(VA_FILTER_N);
    g_nav.cx_filt = VisionNav_MedianRecentCx(VA_FILTER_N);
    /* 不再一到远处就原地来回找中线：先直行到78%预对中点，
     * 到近区才慢速小幅回正；除非一开始就偏出200px以上。 */
    g_nav.state = VNAV_DRIVE;
}

static void VisionNav_BeginScan(void)
{
    if (VisionNav_IsActive())
    {
        g_nav.error = VNAV_ERR_NOT_READY;   /* 自动流程未结束，不叠加/重启 */
        return;
    }
    Car_Stop();                            /* 先接管当前的停止/滑行状态 */
    if (!g_nav.has_target || g_nav.target_w < 20 || g_nav.target_cx >= 800)
    {
        g_nav.error = VNAV_ERR_NOT_CALIBRATED; /* 先v记录抓取位大小/中心 */
        return;
    }
    g_nav.error = VNAV_ERR_NONE;
    g_nav.aligned_count = 0;
    g_nav.turn_phase = 0;
    g_nav.turn_frames = 0;
    g_nav.prealigned = 0;
    g_nav.retries = 0;
    g_nav.backoffs = 0;
    g_nav.scan_seen = 0;
    g_nav.scan_eval_seq = g_vis.seq;
    g_nav.scan_start_odo = g_odo;          /* 从当前里程起算一整圈 */
    g_nav.scan_target = Car_SpinPulses(360);
    g_nav.scan_tick = g_tick;
    g_nav.state = VNAV_SCAN;               /* 不要求启动时已经看见红块 */
}

static void VisionNav_BeginGrasp(void)
{
    if (g_nav.state != VNAV_DONE || !g_nav.has_target)
    {
        g_nav.error = VNAV_ERR_NOT_READY;       /* 必须先由L09停到稳定到位 */
        return;
    }
    Car_Stop();
    g_nav.error = VNAV_ERR_NONE;
    Servo_SetPulse(1, L10_POSE_A);
    Servo_SetPulse(2, L10_POSE_B);
    Servo_SetPulse(3, L10_POSE_C);
    Servo_SetPulse(4, L10_OPEN_D);
    g_nav.grasp_tick = g_tick;
    g_nav.state = VNAV_GRASP_OPEN;
}

static void VisionNav_ManualStop(void)
{
    Car_Stop();
    g_nav.state = VNAV_IDLE;
    g_nav.aligned_count = 0;
    g_nav.turn_phase = 0;
    g_nav.turn_frames = 0;
    g_nav.prealigned = 0;
    g_nav.auto_grasp = 0;
    g_nav.error = VNAV_ERR_NONE;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        Vision_Feed(rx1);
        HAL_UART_Receive_IT(&huart1, &rx1, 1);
    }
    else if (huart->Instance == USART2)
    {
        /* 收到帧头 0x11 后，后续 6 字节必须原样交给帧解析器。
         * 不能在帧内按可打印字符分流：例如脉宽 1600=0x0640 的低字节
         * 0x40 是 '@'，分流会吞掉它，导致整帧错位。 */
        if (s_bt_idx != 0 || rx2 == 0x11)
        {
            BtServo_Feed(rx2);
        }
        else if (rx2 >= 0x20 && rx2 <= 0x7E)
        {
            g_bt_cmd = rx2;
        }
        HAL_UART_Receive_IT(&huart2, &rx2, 1);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{	
if(htim->Instance == TIM6)
{
	g_enc[0]+=(int16_t)__HAL_TIM_GET_COUNTER(&htim2);//��ǰ
	__HAL_TIM_SET_COUNTER(&htim2,0);
	
	g_enc[1]+=(int16_t)__HAL_TIM_GET_COUNTER(&htim8);//��ǰ
	__HAL_TIM_SET_COUNTER(&htim8,0);
	
	g_enc[2]+=(int16_t)__HAL_TIM_GET_COUNTER(&htim4);//����
	__HAL_TIM_SET_COUNTER(&htim4,0);
	
	g_enc[3]+=(int16_t)__HAL_TIM_GET_COUNTER(&htim5);//�Һ�
	__HAL_TIM_SET_COUNTER(&htim5,0);
	SpeedLoop_Update();
g_tick++;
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
