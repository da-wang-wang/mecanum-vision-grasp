#include "motor.h"
#include "tim.h"
extern volatile int32_t g_enc[4];
extern volatile uint32_t g_tick;
volatile int32_t g_wheel_target[4] = {0, 0, 0, 0};   /* 四轮目标速度（脉冲/10ms）：LF RF LB RB */
volatile int32_t g_act_speed    = 0;   /* 平均实测速度（屏幕 A） */
volatile int32_t g_pid_out      = 0;
volatile int32_t g_odo          = 0;
volatile uint16_t g_coast_ticks = 0;   /* >0 时速度环不输出，让车自由滑行（单位：10ms拍） */   /* 累计路程（脉冲）：每拍累加四轮增量绝对值 */   /* 平均输出（屏幕 O，仅供参考） */

static int32_t last_pulse[4] = {0, 0, 0, 0};   /* 四个轮子上一拍的累计脉冲 */
static int32_t integral[4]   = {0, 0, 0, 0};   /* 四个轮子各自的误差积分 */

#define KP  3.0f
#define KI  0.55f
void Motor_LF(int speed)
{
    if (speed >= 0)                          // 正数或者0正转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);     // PA2 高
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);   // PA3 低
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, speed);     // 油门 = speed
    }
    else                                     // 负数反转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);   // PA2 低
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);     // PA3 高
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, -speed);    // 油门=spend
    }
}
void Motor_RF(int speed)
{
    if (speed >= 0)                          // 正数或者0正转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);     // PA2 高
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);   // PA3 低
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, speed);     // 油门 = speed
    }
    else                                     // 负数反转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);   // PA2 低
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);     // PA3 高
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, -speed);    // 油门=spend
    }
}
void Motor_LB(int speed)
{
    if (speed >= 0)                          // 正数或者0正转
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);     // PA2 高
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);   // PA3 低
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, speed);     // 油门 = speed
    }
    else                                     // 负数反转
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);   // PA2 低
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);     // PA3 高
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, -speed);    // 油门=spend
    }
}
void  Motor_RB(int speed)
{
    if (speed >= 0)                          // 正数或者0正转
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);     // PA2 高
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);   // PA3 低
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, speed);     // 油门 = speed
    }
    else                                     // 负数反转
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);   // PA2 低
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);     // PA3 高
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, -speed);    // 油门=spend
    }
}


void SpeedLoop_Update(void)
{
    int32_t d[4], out_i[4];
    int32_t i, sum, err, base;
    float   pid;

    /* 0) 滑行期：不输出油门，避免"硬刹车"把车反向踢回去 */
    if (g_coast_ticks > 0)
    {
        g_coast_ticks--;
        for (i = 0; i < 4; i++) { last_pulse[i] = g_enc[i]; }
        Motor_LF(0); Motor_RF(0); Motor_LB(0); Motor_RB(0);
        return;
    }

    /* 1) 每个轮子本拍增量 */
    sum = 0;
    for (i = 0; i < 4; i++)
    {
        d[i] = g_enc[i] - last_pulse[i];
        last_pulse[i] = g_enc[i];
        sum += d[i];
    }
    g_act_speed = sum / 4;

    /* 累计路程：四个轮子本拍增量绝对值之和 / 4
     * 不关心正反转、不关心从哪开始，走一步算一步 */
    {
        int32_t a = 0;
        for (i = 0; i < 4; i++) a += (d[i] >= 0) ? d[i] : -d[i];
        g_odo += a / 4;
    }

    /* 2) 四个轮子各跑一个 PI（带抗积分饱和） */
    base = 0;
    for (i = 0; i < 4; i++)
    {
        err = g_wheel_target[i] - d[i];

        /* 先算一次输出，看是否已经打到限幅 */
        pid = KP * (float)err + KI * (float)integral[i];

        if (pid > 100.0f)       pid = 100.0f;
        else if (pid < -100.0f) pid = -100.0f;
        else
        {
            /* 只有没饱和时才继续积分，避免"越顶越积" */
            integral[i] += err;
            if (integral[i] > 100)  integral[i] = 100;
            if (integral[i] < -100) integral[i] = -100;
        }

        out_i[i] = (int32_t)pid;
        base += out_i[i];
    }
    g_pid_out = base / 4;

    /* 3) 输出到四个轮子 */
    Motor_LF(out_i[0]);
    Motor_RF(out_i[1]);
    Motor_LB(out_i[2]);
    Motor_RB(out_i[3]);
}






























/* 清空四个轮子的积分，并把"上一拍脉冲"对齐到当前值。
 * 用途：停车 / 切换动作时调用，避免旧积分继续推着电机转。 */
void Motor_ResetPID(void)
{
    int i;
    for (i = 0; i < 4; i++)
    {
        integral[i] = 0;
        last_pulse[i] = g_enc[i];
    }
}
