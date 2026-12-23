#ifndef __ROBOT_STATE_H
#define __ROBOT_STATE_H

#include <stdint.h>
#include "robot_config.h"

/* ============================================================================
 * robot_state.h —— 运行状态的数据结构（只定义“程序要记什么”，不写流程）
 * ----------------------------------------------------------------------------
 * 原来main.c顶部有几十个散落的g_/s_变量。它们按用途装进三个“档案袋”：
 *   g_vis   ：USART1收到的视觉测量值（中断写，主循环读）
 *   g_visrx ：USART1逐字节收帧的临时缓冲（只在Vision_Feed里用）
 *   g_nav   ：视觉靠近/机械臂/扫描共用的状态机全部记忆
 * 把字段放结构体不会改变原来算法，只是让main.c顶部清爽，并清楚标出归属。
 * ============================================================================ */

/* ---- 视觉测量值：K230通过USART1发来，Vision_Feed()校验成功后更新 ---- */
typedef struct {
    volatile uint8_t  valid;      /* 1=当前帧有合法红块；0=无目标或数据无效 */
    volatile uint8_t  color;      /* 固定2表示红色目标（兼容原上位机显示） */
    volatile uint16_t cx, cy;     /* 红块中心坐标，单位像素 */
    volatile uint16_t w, h;       /* 红块外接框宽/高，单位像素；w就是靠近控制的W */
    volatile uint16_t pixels;     /* 红块实际像素数（诊断用） */
    volatile uint16_t seq;        /* 每收到一个校验通过的完整帧就+1，主循环据此判断新帧 */
    volatile uint32_t last_tick;  /* 最近收到完整帧时的g_tick，用来判断200ms超时 */
} VisionData;

/* ---- 14字节串口帧逐字节接收状态：只在USART1接收中断的Vision_Feed()中使用 ---- */
typedef struct {
    uint8_t buf[14];              /* 正在拼的14字节 */
    uint8_t idx;                  /* 已经收到几个字节；0表示等帧头0xAB */
} VisionRx;

/* ---- 状态机编号（会原样打印到上位机N=，不要随意改已有数字） ---- */
enum {
    VNAV_IDLE = 0,            /* 0待机/手动，上一次自动流程结束或被0中止 */
    VNAV_ALIGN,               /* 1原地小脉冲对中 */
    VNAV_DRIVE,               /* 2直行靠近（78%以前粗走，之后带对中保护） */
    VNAV_SETTLE,              /* 3停车等稳后复核W和cx */
    VNAV_DONE,                /* 4尺寸/中心都合格，已到位可抓 */
    VNAV_TOO_CLOSE,           /* 5修正多次仍过近，停着等人工 */
    VNAV_LOST,                /* 6视觉超过200ms没新帧，已停车 */
    VNAV_TIMEOUT,             /* 7靠近总时长超过45s，已停车 */
    VNAV_UNDERSHOOT,          /* 8补近3次后仍偏小，已停车 */
    VNAV_BACKOFF,             /* 9过近时的小步倒车修正 */
    VNAV_GRASP_OPEN,          /* 10发开爪抓取姿势，等待到位 */
    VNAV_GRASP_CLOSE,         /* 11发D1850夹紧，等待夹住 */
    VNAV_GRASP_LIFT,          /* 12发C1800抬起，等待抬起 */
    VNAV_GRASP_HOLD,          /* 13保留编号（旧“保持”状态，当前流程不进入） */
    VNAV_PLACE_MOVE,          /* 14 A/B/C同时发到放置位并保持D1850，等3s */
    VNAV_PLACE_RELEASE,       /* 15三轴等完，最后才D1500松爪，等1.2s */
    VNAV_PLACE_DONE,          /* 16放置完成，保持末姿势，等0退出 */
    VNAV_SCAN,                /* 17原地慢右转扫描360°，等红块 */
    VNAV_SCAN_FOUND,          /* 18连续3帧见红→已停车，等550ms确认 */
    VNAV_SCAN_FAIL            /* 19扫完一圈或18s超时未找到，已停车 */
};

/* ---- 操作被拒绝时的错误码，打印到N=的E=，上位机翻成人话 ---- */
enum {
    VNAV_ERR_NONE = 0,        /* 无错误 */
    VNAV_ERR_MOVING,          /* 要标定时车还没完全停稳 */
    VNAV_ERR_NO_FRAMES,       /* 红块样本不够/当前没有新鲜视觉帧 */
    VNAV_ERR_BAD_TARGET,      /* 标定得到的W/cx不合理 */
    VNAV_ERR_NOT_CALIBRATED,  /* 还没按v记录抓取位目标 */
    VNAV_ERR_NOT_READY        /* 当前状态不允许启动（如未到位就按G） */
};

/* ---- 一张“状态档案”：原来main.c里二十多个s_nav_变量全部在这里 ---- */
typedef struct {
    uint8_t  state;           /* 当前状态号，见上面VNAV_* */
    uint8_t  error;           /* 最近一次被拒绝的原因，见VNAV_ERR_* */
    uint8_t  has_target;      /* 是否已按v成功记录抓取位目标 */
    uint16_t target_w;        /* 抓取位的目标红块宽度（像素） */
    uint16_t target_cx;       /* 抓取位的目标横向中心（像素） */

    uint16_t hist_w[NAV_HIST_N];   /* 最近最多9个有效红块宽度 */
    uint16_t hist_cx[NAV_HIST_N];  /* 最近最多9个有效红块中心 */
    uint8_t  hist_count;      /* 目前存了几个样本（0~9），至少5个才可标定 */
    uint8_t  hist_pos;        /* 环形缓冲下一个写入位置0~8 */
    uint16_t seen_seq;        /* 已读取到g_vis.seq的哪个序号，防重复消费同一帧 */
    uint16_t w_filt;          /* 最近3帧宽度中位数（控制实际用的W） */
    uint16_t cx_filt;         /* 最近3帧中心中位数（控制实际用的cx） */

    uint8_t  aligned_count;   /* 死区内连续稳定了多少帧，到3才确认 */
    uint8_t  retries;         /* 停稳偏小后补近次数，最多3；同时决定提前量减半 */
    uint8_t  backoffs;        /* 过近时已倒车修正轮数，最多4 */
    uint8_t  turn_frames;     /* 旧对中脉冲计数；保留以保持原语句不改，当前每次都只用1帧 */
    uint8_t  turn_phase;      /* 对中阶段：0可发脉冲 1脉冲已发 2停车等滑行 3计稳定帧 */
    uint8_t  prealigned;      /* 0未到78%近区 1已到过近区并回正 */
    uint8_t  auto_grasp;      /* H/T一键模式标志：1则状态4后自动开始抓取 */
    uint32_t start_tick;      /* 本次靠近开始时的g_tick，用来判45s超时 */
    uint32_t settle_tick;     /* 本次停车等待的起点g_tick */
    uint32_t grasp_tick;      /* 机械臂每一步开始的g_tick，用来算等待拍数 */
    uint8_t  backoff_frames;  /* 当前这轮倒车已经给了几个视觉帧 */

    int32_t  scan_start_odo;  /* 开始360°扫描时的g_odo里程 */
    int32_t  scan_target;     /* 一整圈对应的g_odo脉冲目标 */
    uint16_t scan_eval_seq;   /* 扫描时已检查到哪个视觉帧序号 */
    uint8_t  scan_seen;       /* 扫描时连续看到有效红块的帧数，到3确认 */
    uint32_t scan_tick;       /* 扫描开始/恢复的起始g_tick，用来判18s超时 */
    uint32_t scan_found_tick; /* 发现红块停车后的起始g_tick，用来等550ms */
} VisionNavState;

/* main.c内部模块之间的前置声明（定义都在main.c，其他.c文件不用调用） */
static void VisionNav_Service(void);
static void VisionNav_ManualStop(void);
static void VisionNav_Begin(void);
static void VisionNav_BeginGrasp(void);
static void VisionNav_RecordTarget(void);
static uint8_t VisionNav_IsActive(void);
static void VisionNav_BeginScan(void);

#endif /* __ROBOT_STATE_H */
