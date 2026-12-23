#ifndef __MOVE_H
#define __MOVE_H

#include "main.h"

/* ---- 整车动作（L07）----
 * speed 单位：脉冲/10ms（目标速度），由四轮独立速度环闭环保证。
 *   10 ≈ 120mm/s   15 ≈ 180mm/s   25 ≈ 300mm/s
 */
void Car_Forward(int speed);       /* 前进（一直跑，直到 Car_Stop）*/
void Car_Back(int speed);          /* 后退 */
void Car_ShiftLeft(int speed);     /* 左平移 */
void Car_ShiftRight(int speed);    /* 右平移 */
void Car_SpinLeft(int speed);      /* 原地左转 */
void Car_SpinRight(int speed);     /* 原地右转 */
void Car_Mix(int forward, int turn, int strafe); /* 三轴运动叠加，供视觉伺服使用 */

/* 斜向 45°（只有对角两轮出力，实际速度约直行一半） */
void Car_ForwardLeft(int speed);
void Car_ForwardRight(int speed);
void Car_BackLeft(int speed);
void Car_BackRight(int speed);

void Car_SpinAngle(int deg, int speed);  /* 原地转 deg 度（正=左）*/
int32_t Car_SpinPulses(int deg);         /* 非阻塞扫描用：该角度对应g_odo目标脉冲 */

void Car_Stop(void);               /* 停车 */

/* ---- 带距离的移动（L07b）----
 * dir    : 方向
 * mm     : 走多少毫米
 * speed  : 速度（脉冲/10ms）
 * 说明   : 内部按"四轮脉冲绝对值之和 / 4"计里程，斜向会自动补偿 1.414 倍。
 */
typedef enum
{
    DIR_FWD = 0,   /* 前进 */
    DIR_BACK,      /* 后退 */
    DIR_LEFT,      /* 左平移 */
    DIR_RIGHT,     /* 右平移 */
    DIR_FWD_LEFT,  /* 左前斜 */
    DIR_FWD_RIGHT, /* 右前斜 */
    DIR_BACK_LEFT, /* 左后斜 */
    DIR_BACK_RIGHT /* 右后斜 */
} car_dir_t;

void Car_MoveMM(car_dir_t dir, int mm, int speed);

/* 简写：前进 mm 毫米，speed 为速度 */
void Car_ForwardMM(int mm, int speed);

#endif /* __MOVE_H */
