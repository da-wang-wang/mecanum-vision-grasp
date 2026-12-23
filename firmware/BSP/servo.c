#include "servo.h"
#include "tim.h"

/*
 * ============================================================
 * 机械臂 4 轴舵机（L06）——教学注释版
 * ============================================================
 *
 * 【一、为什么是“每1us加1”？】
 * STM32F103 的 TIM3 输入时钟是 72MHz。
 * tim.c 中 TIM3 初始化：Prescaler=71，Period=19999。
 * 预分频器实际分频 = PSC+1 = 72：
 *     72,000,000Hz / 72 = 1,000,000Hz = 1MHz
 * 所以计数器每 1us 加 1。这个“1us”是计数刻度，不是PWM周期。
 *
 * 【二、为什么PWM周期是20ms？】
 * ARR=19999，计数器从0数到19999，共20000个计数。
 *     20000 × 1us = 20000us = 20ms
 *     1 / 0.02s = 50Hz
 * 也就是说：20ms周期由2万个1us小刻度组成。
 *
 * 【三、CCR和舵机角度的关系】
 * 每个周期先输出高电平，计数值到达CCR后变低，直到本周期结束。
 * CCR=1500 → 高电平1500us，低电平18500us，总周期仍是20ms。
 * CCR=1850 → 高电平1850us，低电平18150us，总周期仍是20ms。
 * 舵机看的是“高电平持续多少微秒”，不是看占空比数值本身。
 *
 * 【四、g_servo是什么？】
 * g_servo[]只保存“最后下发的目标脉宽”，给回传和点动使用。
 * 它不是角度传感器，不代表舵机实际已经到位！
 *
 * 安全范围：
 *   A/B/C（270度）：500 ~ 2500 us
 *   D（夹爪 180度）：900 ~ 1900 us
 *
 * 上电初始位置（沿用原工程）：
 *   A=1500  B=2100  C=2500  D=1500
 * ============================================================
 */

/* 四个轴的“最后命令脉宽”，单位us，下标0/1/2/3分别对应A/B/C/D。
 * 这里只是软件记录，不是实际角度反馈。 */
volatile int32_t g_servo[4] = {1500, 2100, 2500, 1500};

/* A/B/C三个大关节允许的脉宽范围。 */
#define AXIS_MIN   500
#define AXIS_MAX   2500
/* D是夹爪，活动范围较窄，单独限制，避免机械顶死。 */
#define GRIP_MIN   900
#define GRIP_MAX   1900

/* 把轴号1/2/3/4转换成TIM3对应通道。
 * Servo_SetPulse()写入CCR时要用这个通道号。 */
static uint32_t Servo_Channel(int axis)
{
    switch (axis)
    {
    case 1: return TIM_CHANNEL_1;   /* A轴 -> TIM3_CH1 */
    case 2: return TIM_CHANNEL_2;   /* B轴 -> TIM3_CH2 */
    case 3: return TIM_CHANNEL_3;   /* C轴 -> TIM3_CH3 */
    case 4: return TIM_CHANNEL_4;   /* D轴 -> TIM3_CH4 */
    default: return TIM_CHANNEL_1;  /* 非法轴号只用于兜底，正常不会走到 */
    }
}

/* ============================================================
 * 舵机唯一的总出口：设置某一个轴的“目标脉宽”
 * axis：1=A，2=B，3=C，4=D夹爪
 * us  ：高电平目标脉宽，单位微秒
 *
 * 重要：本函数只做“限幅+保存目标+PWM比较值”，马上返回。
 *       它不会等舵机转到位，也没有读取实际角度。
 * ============================================================ */
void Servo_SetPulse(int axis, int us)
{
    /* 轴号必须在1~4之间，否则什么也不做。 */
    if (axis < 1 || axis > 4) return;

    /* 先限幅，防止目标超出行程。轴4=D夹爪使用更窄的900~1900范围。 */
    if (axis == 4)
    {
        if (us < GRIP_MIN) us = GRIP_MIN;
        if (us > GRIP_MAX) us = GRIP_MAX;
    }
    else
    {
        if (us < AXIS_MIN) us = AXIS_MIN;
        if (us > AXIS_MAX) us = AXIS_MAX;
    }

    /* 保存最终命令值。轴4夹爪对应 g_servo[3]。
     * 上位机S=回传读的就是这里，因此S只代表“最后命令”。 */
    g_servo[axis - 1] = us;

    /* 把微秒数写进TIM3对应通道的比较寄存器CCR。
     * 因为计数频率是1MHz，数值us恰好就等于高电平持续的微秒数。
     * 写完后由TIM3硬件每20ms自动重复输出，不需要CPU一直翻转引脚。 */
    __HAL_TIM_SetCompare(&htim3, Servo_Channel(axis), (uint32_t)us);
}

/* 手动点动：在当前命令值基础上加一个增量delta（单位us）。
 * 例如 Servo_Jog(1,+20) 就是 A轴目标从 g_servo[0] 加20。
 * 注意它同样不检查实际角度，只是修改 commanded target。 */
void Servo_Jog(int axis, int delta)
{
    if (axis < 1 || axis > 4) return;
    Servo_SetPulse(axis, (int)g_servo[axis - 1] + delta);
}

/* 四轴回默认安全姿势。注意：它只是连续调四次Servo_SetPulse，
 * 给四个通道写新目标；没有等待动作完成。 */
void Servo_Reset(void)
{
    Servo_SetPulse(1, 1500);   /* A轴：底座中位 */
    Servo_SetPulse(2, 2100);   /* B轴：默认姿势 */
    Servo_SetPulse(3, 2500);   /* C轴：默认向下位置 */
    Servo_SetPulse(4, 1500);   /* D轴：夹爪张开 */
}

/* 上电初始化：当前策略就是复位到上面的默认命令值。 */
void Servo_Init(void)
{
    Servo_Reset();
}

/* 读取某轴最后下发的命令值（us），用于回传/调试。
 * 再次强调：返回的是g_servo记录的命令值，不是角度传感器反馈。 */
int Servo_Get(int axis)
{
    if (axis < 1 || axis > 4) return 0;
    return (int)g_servo[axis - 1];
}

/* 角度换算接口（本项目自动流程主要直接用Servo_SetPulse给us，不用此函数）。
 * 270度舵机：中位1500us，全行程2000us/270度 ≈ 7.41us/度。
 * 180度夹爪：中位1500us，全行程1000us/180度 ≈ 5.56us/度。
 * “中位=0度”，正负表示中位两侧；最终仍统一走Servo_SetPulse限幅。 */
void Servo_SetAngle(int axis, int deg)
{
    int us;

    if (axis == 4)
        us = 1500 + (int)((float)deg * 5.56f);
    else
        us = 1500 + (int)((float)deg * 7.41f);

    Servo_SetPulse(axis, us);
}
