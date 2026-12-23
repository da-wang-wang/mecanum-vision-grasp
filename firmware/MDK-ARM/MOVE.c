#include "move.h"
#include "motor.h"

extern volatile int32_t g_enc[4];
extern volatile uint32_t g_tick;
extern volatile int32_t g_act_speed;

/*
 * ============================================================
 * L07 整车动作（四轮独立闭环版）
 * ============================================================
 * 符号表（+ 正转，- 反转，0 锁死不动）：
 *
 *   前进  + + + +      后退  - - - -
 *   左移  - + + -      右移  + - - +
 *   左转  - + - +      右转  + - + -
 *   左前  0 + + 0      右前  + 0 0 +
 *   左后  - 0 0 -      右后  0 - - 0
 * ============================================================
 */

static void Car_SetTargets(int lf, int rf, int lb, int rb)
{
    g_wheel_target[0] = lf;
    g_wheel_target[1] = rf;
    g_wheel_target[2] = lb;
    g_wheel_target[3] = rb;
}

void Car_Forward(int speed)     { Car_SetTargets( speed,  speed,  speed,  speed); }
void Car_Back(int speed)        { Car_SetTargets(-speed, -speed, -speed, -speed); }
void Car_ShiftLeft(int speed)   { Car_SetTargets(-speed,  speed,  speed, -speed); }
void Car_ShiftRight(int speed)  { Car_SetTargets( speed, -speed, -speed,  speed); }
void Car_SpinLeft(int speed)    { Car_SetTargets(-speed,  speed, -speed,  speed); }
void Car_SpinRight(int speed)   { Car_SetTargets( speed, -speed,  speed, -speed); }
void Car_ForwardLeft(int speed) { Car_SetTargets(0,       speed,  speed,  0);     }
void Car_ForwardRight(int speed){ Car_SetTargets( speed,  0,      0,      speed); }
void Car_BackLeft(int speed)    { Car_SetTargets(-speed,  0,      0,     -speed); }
void Car_BackRight(int speed)   { Car_SetTargets(0,      -speed, -speed,  0);     }
/* 视觉靠近用：三个方向线性叠加。
 * forward>0 前进；turn>0 原地右转方向；strafe>0 右平移方向。
 * 每个轮子目标仍由原来的四轮 PI 速度环闭环，不绕过限幅/PID。 */
void Car_Mix(int forward, int turn, int strafe)
{
    Car_SetTargets(forward + turn + strafe,
                   forward - turn - strafe,
                   forward + turn - strafe,
                   forward - turn + strafe);
}
void Car_Stop(void)
{
    Car_SetTargets(0, 0, 0, 0);   /* 目标归零 */
    Motor_ResetPID();             /* 清积分 */
    g_coast_ticks = 30;           /* 之后 300ms 让电机自由滑行，不做闭环硬刹 */
}


/* ---------- 里程计算 ----------
 * 用"四个轮子脉冲绝对值之和 / 4"作为里程（单位：脉冲）。
 * 斜向只有两个轮子转，所以乘 1.414 补偿。
 */
static int32_t Car_Odometer(void)
{
    return g_odo;   /* 由速度环累加的真正路程（脉冲） */
}

void Car_MoveMM(car_dir_t dir, int mm, int speed)
{
    /* ---- 可调参数 ---- */
    const float   PULSE_PER_MM = 1560.0f / 188.0f;   /* 直行每毫米脉冲数 */
    const int32_t BRAKE_MM     = 20;                 /* 刹车补偿（提前停） */
    const int32_t SLOW_ZONE    = 150;                /* 末段降速区（脉冲） */
    const int32_t SLOW_SPEED   = 8;                  /* 末段速度 */

    float   scale;
    int32_t target, startP, done;
    uint32_t t0;

    /* 斜向：只有两轮出力，里程要乘 1.414 */
    if (dir == DIR_FWD_LEFT || dir == DIR_FWD_RIGHT ||
        dir == DIR_BACK_LEFT || dir == DIR_BACK_RIGHT)
        scale = 1.414f;
    else
        scale = 1.0f;

    target = (int32_t)((float)(mm - BRAKE_MM) * PULSE_PER_MM * scale);
    if (target < 0) target = 0;

    /* ---- 选方向 ---- */
    switch (dir)
    {
    case DIR_FWD:        Car_Forward(speed);      break;
    case DIR_BACK:       Car_Back(speed);         break;
    case DIR_LEFT:       Car_ShiftLeft(speed);    break;
    case DIR_RIGHT:      Car_ShiftRight(speed);   break;
    case DIR_FWD_LEFT:   Car_ForwardLeft(speed);  break;
    case DIR_FWD_RIGHT:  Car_ForwardRight(speed); break;
    case DIR_BACK_LEFT:  Car_BackLeft(speed);     break;
    case DIR_BACK_RIGHT: Car_BackRight(speed);    break;
    default:             Car_Stop();              return;
    }

    startP = Car_Odometer();      /* 记起点 */

    /* ---- 边走边看里程 ---- */
    while (1)
    {
        done = Car_Odometer() - startP;
        if (done >= target) break;

        /* 末段降速 */
        if (done > (target - SLOW_ZONE) && speed > SLOW_SPEED)
        {
            speed = SLOW_SPEED;
            switch (dir)
            {
            case DIR_FWD:        Car_Forward(speed);      break;
            case DIR_BACK:       Car_Back(speed);         break;
            case DIR_LEFT:       Car_ShiftLeft(speed);    break;
            case DIR_RIGHT:      Car_ShiftRight(speed);   break;
            case DIR_FWD_LEFT:   Car_ForwardLeft(speed);  break;
            case DIR_FWD_RIGHT:  Car_ForwardRight(speed); break;
            case DIR_BACK_LEFT:  Car_BackLeft(speed);     break;
            case DIR_BACK_RIGHT: Car_BackRight(speed);    break;
            }
        }
    }

    /* ---- 停车 ---- */
    Car_Stop();

    /* 等真正停下（最多 1 秒） */
    t0 = g_tick;
    while (((g_act_speed > 2) || (g_act_speed < -2)) && (g_tick - t0) < 100)
    {
    }
}

/* 简写入口：和以前一样，给距离和速度就行（默认前进）*/
void Car_ForwardMM(int mm, int speed)
{
    Car_MoveMM(DIR_FWD, mm, speed);
}

/* ============================================================
 * 按角度原地转（正数=左转，负数=右转）
 * ------------------------------------------------------------
 * 原理：原地转 deg 度时，每个轮子走的弧长 = (轮距/2) × 弧度
 *       再换算成脉冲，用里程表 g_odo 计数，到点停车。
 * 需要标定的两个数：
 *   WHEEL_BASE_MM : 左右轮中心距（毫米），量一下你的车
 *   K_SPIN        : 标定系数，实测后修正（转多了就减小）
 * ============================================================ */
int32_t Car_SpinPulses(int deg)
{
    const float PULSE_PER_MM = 1560.0f / 188.0f;   /* 每毫米脉冲 */
    const float WHEEL_BASE   = 200.0f;             /* 轮距（mm），按实车改 */
    const float K_SPIN       = 1.52f;              /* 角度标定：多次实测 355~364，取中值（打滑噪声±5度）*/

    /* 角度 -> 弧长 -> 脉冲 */
    int32_t target = (int32_t)((float)((deg > 0) ? deg : -deg)
                               * 0.0174533f            /* 度 -> 弧度 */
                               * (WHEEL_BASE / 2.0f)   /* 半径 */
                               * PULSE_PER_MM
                               * K_SPIN);
    if (target < 1) target = 1;
    return target;
}

void Car_SpinAngle(int deg, int speed)
{
    int32_t target, startP, done;
    uint32_t t0;

    if (deg == 0) { Car_Stop(); return; }

    target = Car_SpinPulses(deg);

    startP = g_odo;

    if (deg > 0) Car_SpinLeft(speed);
    else         Car_SpinRight(speed);

    while (1)
    {
        done = g_odo - startP;
        if (done >= target) break;
    }

    Car_Stop();

    /* 等真正停下（最多 1 秒） */
    t0 = g_tick;
    while (((g_act_speed > 2) || (g_act_speed < -2)) && (g_tick - t0) < 100)
    {
    }
}
