# 代码导读：按一次完整动作读源码

> 行号对应本仓库固化版本；如果之后改了源码，请以函数名搜索。先读本页再看文件细节会轻松很多。

## 0. 源码地图

| 文件 | 先看什么 | 作用 |
|---|---|---|
| `firmware/Core/Inc/robot_config.h` | 所有 `#define` | 参数表：视觉速度/容差/超时、机械臂脉宽/等待、扫描参数 |
| `firmware/Core/Inc/robot_state.h` | 第18~102行 | 三类状态结构：`VisionData g_vis`、`VisionRx g_visrx`、`VisionNavState g_nav`；状态/错误枚举 |
| `firmware/Core/Src/main.c` | `main()`、各回调 | 初始化、命令分发、视觉解析、全部控制状态机、周期遥测 |
| `firmware/BSP/servo.c/.h` | `Servo_SetPulse()` | TIM3四轴50Hz PWM；限幅、保存命令值、写CCR |
| `firmware/BSP/motor.c/.h` | `SpeedLoop_Update()` | 四轮速度闭环（基础工程原有） |
| `firmware/MDK-ARM/MOVE.c/.h` | `Car_Mix()`、`Car_SpinPulses()` | 麦轮运动叠加、按角度换算里程；基础运动函数来自既有模板，本仓库两项为本次控制新增 |
| `k230/vision_approach_k230.py` | `send_frame()`、主循环 | 红块 LAB + 夹爪 YOLO；14字节帧；UART发送 |
| `host/上位机_图形版.ps1` | 串口连接、`Send-RawByte()`、`Update-TelemetryFromLine()` | PC HMI；本文重点在STM32/K230，上位机只读接口即可 |

## 1. 程序骨架：中断给“节拍/数据”，主循环做“决定/执行”

### 1.1 `main()` 初始化与主循环

`firmware/Core/Src/main.c` 的 `main()`：

1. HAL初始化、系统时钟、GPIO、TIM1~TIM8、USART1/USART2初始化。
2. 开启TIM1四路电机PWM、TIM3四路舵机PWM；`Servo_Init()`把A/B/C/D写默认命令。
3. 启动四路编码器定时器；`HAL_TIM_Base_Start_IT(&htim6)`开启10ms更新中断。
4. `HAL_UART_Receive_IT(&huart1,&rx1,1)`、`HAL_UART_Receive_IT(&huart2,&rx2,1)`挂视觉和蓝牙的1字节中断接收。
5. `while(1)`：
   - 有 `g_bt_cmd` → 分析/执行命令；
   - `VisionNav_Service()` → 推进自动状态机；
   - 每100ms/200ms通过USART2发遥测。

### 1.2 TIM6中断：全系统10ms节拍

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        // 读取并清零四个编码器计数 → g_enc[]
        SpeedLoop_Update();     // 四轮速度PID
        g_tick++;               // 拍数：1拍=10ms；120拍=1.2s，300拍=3.0s
    }
}
```

- TIM6：PSC=719, ARR=999 → 72MHz/720=100kHz，计数1000次=10ms。
- `g_tick`是单调递增的32位拍数；状态机用 `(g_tick - started_tick) >= 120u`，无阻塞延时。
- `g_tick`、`g_enc[]`被其他C文件访问，保留在`main.c`且非static。

### 1.3 USART中断：逐字节收，HAL回调分拣

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) { Vision_Feed(rx1); HAL_UART_Receive_IT(&huart1,&rx1,1); }
    else if (huart->Instance == USART2) {
        if (s_bt_idx != 0 || rx2 == 0x11) BtServo_Feed(rx2); // 7字节绝对脉宽帧
        else if (rx2 >=0x20 && rx2 <=0x7E) g_bt_cmd=rx2;     // 普通ASCII命令邮箱
        HAL_UART_Receive_IT(&huart2,&rx2,1);                 // 重新武装下一个字节
    }
}
```

- USART1来自K230；USART2来自蓝牙模块（PC命令）。
- HAL_UART_Receive_IT是“单次挂接收”，每次回调后必须重新调用；`huart`参数告诉你哪个串口事件。
- `g_bt_cmd`是`volatile`单字节邮箱，ISR写、主循环读。连续高速发多个字符只保留最后到达的，人工点击/120ms点动节奏足够；这不是大吞吐流协议。

## 2. K230：红块测量与发帧

主脚本 `k230/vision_approach_k230.py`（与 `vision_dual_k230.py` 相同）：

1. 配置Sensor三通道：`chn0` YUV 800×480显示；`chn1` RGB565 800×480做红块检测；`chn2` RGBP888 640×360送给YOLO。
2. `color_img.find_blobs([RED], area_threshold=800,pixels_threshold=800,merge=True)`，取`pixels()`最大的连通域，读 `cx(),cy(),w(),h(),pixels()`。
3. `find_blobs`是传统颜色阈值算法，不是神经网络；`RED`是LAB范围。
4. `yolo.run(ai_frame)`/`draw_result`/`Display.show_image`把夹爪框叠加到OSD；夹爪结果只显示，不进入`send_frame()`。
5. 当`time.ticks_diff(now,last_send)>=50ms`调用`send_frame(found,cx,cy,w,h,pix,seq)`；YOLO同循环约10~11fps。找不到红块也发`found=0`心跳。

### 2.1 `send_frame()` 14字节格式

```text
AB | found | cxL cxH | cyL cyH | wL wH | hL hH | pixL pixH | seq | chk
14字节；多字节小端；chk=sum(buf[0..12])&0xFF
```

```python
buf = bytes([0xAB, 1 if found else 0,
             cx&0xFF,(cx>>8)&0xFF, cy&0xFF,(cy>>8)&0xFF,
             w&0xFF,(w>>8)&0xFF, h&0xFF,(h>>8)&0xFF,
             min(pix,65535)&0xFF,(min(pix,65535)>>8)&0xFF, seq&0xFF])
uart.write(buf + bytes([sum(buf)&0xFF]))
```

- W=300=0x012C → 先发0x2C再发0x01。
- K230 UART2通过FPIOA把GPIO5设为TX、GPIO6设为RX，115200 8N1；硬件连线到STM32 PA10/USART1_RX。
- 注意：K230 `seq`只入帧未用于STM32控制；STM32自己每次校验成功增`g_vis.seq`。

## 3. STM32：从字节流还原测量

`Vision_Feed()`（main.c第442行起）：

```c
if (g_visrx.idx == 0) {
    if (b == 0xAB) { g_visrx.buf[0]=b; g_visrx.idx=1; }
    return;                         // 非帧头杂字节丢弃
}
g_visrx.buf[g_visrx.idx++] = b;
if (g_visrx.idx >= 14) {
    sum = Σ buf[0..12];
    if (sum == buf[13]) {
        cx= buf[2] | buf[3]<<8; ... // 8个量
        g_vis.last_tick = g_tick;
        g_vis.seq++;
        if (found==1 && cx<800 && cy<480 && 0<w<=800 && 0<h<=480) {
            g_vis.color=2; g_vis.cx=cx; ...; g_vis.valid=1;
        } else {
            g_vis.valid=0; g_vis.color=0; ...清零;
        }
    }
    g_visrx.idx = 0;                // 成败都回空闲，下一帧重新等0xAB
}
```

- `g_visrx`是`VisionRx`结构：`buf[14]+idx`；`idx`相当于拼图拼到第几片。
- 只要校验通过就更新`last_tick`/`seq`，即使found=0；`valid`则只在有合法红块时为1。这样“没有红块的心跳”和“视觉线断了”可区分。
- `g_vis`字段是`volatile`：USART1中断写、主循环读。`g_visrx`只在中断函数内用，无需volatile。
- `VisionNav_ConsumeFrame()`（第564行）：若`g_vis.seq != g_nav.seen_seq`说明有新帧；把w/cx写进9格环形历史；算最近3帧中位数到`g_nav.w_filt/cx_filt`；更新`seen_seq`。`VisionNav_Fresh()`要求`valid==1`并且`g_tick-g_vis.last_tick<=20`拍(200ms)。

## 4. 命令入口：`g_bt_cmd`如何变成动作

主循环第236行起。先取走并清邮箱：

```c
if (g_bt_cmd != 0) {
    uint8_t cmd=g_bt_cmd; g_bt_cmd=0;
    if (cmd=='v') { VisionNav_RecordTarget(); cmd=0; }
    else if (cmd=='V') { g_nav.auto_grasp=0; VisionNav_Begin(); cmd=0; }
    else if (cmd=='H') { if(!active){g_nav.auto_grasp=1; VisionNav_Begin(); ...} cmd=0; }
    else if (cmd=='T'||cmd=='S') { ... g_nav.auto_grasp=(cmd=='T'); VisionNav_BeginScan(); ... cmd=0; }
    else if (cmd=='G') { g_nav.auto_grasp=0; VisionNav_BeginGrasp(); cmd=0; }
    else if (cmd=='0') { VisionNav_ManualStop(); }
    else if (VisionNav_IsActive()) { cmd=0; } // 自动时忽略手动
    else g_nav.state=VNAV_IDLE;
    switch(cmd) {
      case 'F': Car_Forward(g_bt_speed); break; ... case 'q': Servo_Jog(1,-20); ...
    }
}
```

- 自动动作是在**开始命令**进入状态机；后续持续完成靠主循环反复调用`VisionNav_Service()`，不是PC连续发轨迹。
- 蓝牙绝对脉宽帧：`BtServo_Feed()`用`static s_bt_buf[7]; static s_bt_idx`拼`11 06 Ax 低 高 12 23`；检查帧尾/类型/高半字节0xA，取轴号低4位，脉宽小端组合 → `Servo_SetPulse(axis,us)`。
- 为什么`s_bt_idx!=0 || rx2==0x11`：7字节帧一开始后，之后即使字节是可打印的'@'(0x40)/'#'(0x23)也必须继续交给帧解析，否则误当命令并丢数。

## 5. 视觉靠近状态机：核心函数

| 函数（main.c） | 作用 |
|---|---|
| `VisionNav_RecordTarget()` 第951行 | `v`标定：检查车停稳、有新帧、样本≥5；`target_w=MedianRecent(9)`、`target_cx=MedianRecentCx(9)`；`has_target=1`；错误码置0。 |
| `VisionNav_Begin()` 第978行 | `V/H`：非自动中；校验已标定、新鲜帧；清aligned/retries/backoffs/turn等；`start_tick=g_tick`；`state=VNAV_DRIVE(2)`。 |
| `VisionNav_Service()` 第911行 | 主循环总调度：消费新帧；状态17/18交给Scan；状态≥10交给Grasp；检查45s靠近超时/视觉掉线；有新帧才进`VisionNav_Charge()`。 |
| `VisionNav_ConsumeFrame()` 第564行 | 历史/中位数/seq去重。 |
| `VisionNav_Charge()` 第596行 | 按state执行ALIGN/DRIVE/SETTLE/BACKOFF。 |
| `VisionNav_StopAtW()` 第588行 | 目标保持阈值：`target_w - (10>>retry)`（到1为下限）；retries 0→阈值目标−10px，1→−5，2→−2，3→−1。 |
| `VisionNav_ServiceGrasp()` 第782行 | 机械臂定时序列。 |
| `VisionNav_ServiceScan()` 第841行 | 360°扫描。 |

### 5.1 对中 ALIGN(1)

```c
err = g_nav.cx_filt - g_nav.target_cx;
if (|err| <= 20) {
    第一次进死区：Car_Stop()；phase=2；
    等g_coast_ticks==0并且继续稳定 → phase=3；
    aligned_count++，到3帧：
       若 w_filt >= StopAtW() → Car_Stop(); state=SETTLE;
       否则 → state=DRIVE;
} else {
    if phase==0：若g_coast>0等；否则 Car_Mix(0,TurnAlign(err),0); phase=1;
    if phase==1：下一帧立即Car_Stop(); phase=2; // 约50ms小脉冲结束
    if phase==2：滑行未完返回；完→phase0，下一帧再判断
    if phase==3但偏出死区：Car_Stop(); phase=2
}
```

- `TurnAlign(err)`：速度=`|err|/24`并限幅3~4（脉冲/10ms），方向由`VA_TURN_SIGN=1`决定。红块偏右正误差→Car_Mix正turn向右转。
- 不再像最初“边走边比例转”，而是脉冲→停→量。停止期间`g_coast_ticks`倒计30拍(300ms)。

### 5.2 直行 DRIVE(2)

1. `err=|cx_filt-target_cx|`。
2. 未到近区（`prealigned==0`）：当`w_filt*100 >= target_w*78`→`prealigned=1；Car_Stop(); state=ALIGN`（到78%目标先停下回正）。未到78%前只有`err>VA_COARSE_MAX_ERR(200px)`才提前进ALIGN，否则一直直行。
3. 已经在近区：若`err>±20px`→立即`Car_Stop(); state=ALIGN`（先停，不边走边转）。
4. 若`w_filt >= VisionNav_StopAtW()`→`Car_Stop(); settle_tick=g_tick; state=SETTLE`。
5. 否则base=12（远）或7（w≥85%目标时）；`Car_Mix(base,0,0)`直行。**行进中turn=0**。

`VisionNav_TurnAlign`使用`g_nav.cx_filt`（3帧中位）。`g_nav.w_filt`供阈值。

### 5.3 停稳复核 SETTLE(3)

```c
if ((g_tick - g_nav.settle_tick) < 70u) return;   // 700ms
if (|cx-target_cx|>20) { state=ALIGN; return; }
if (|w-target_w|<=5) { state=DONE; 
   if(auto_grasp) { auto_grasp=0; VisionNav_BeginGrasp(); } return; }
if (w>target_w+5) { 若backoffs<4 → backoffs++; backoff_frames=0; state=BACKOFF; 否则TOO_CLOSE; return; }
if (retries>=3) { state=UNDERSHOOT; return; }
retries++; state=DRIVE;      // 偏小：再靠近，StopAtW()因retries增加会更接近目标才停
```

### 5.4 过近倒车 BACKOFF(9)

每来一个有效新帧：若`backoff_frames<3` → `Car_Mix(-6,0,0)`并计数；否则`Car_Stop(); settle_tick=g_tick; state=SETTLE`。纯直退，不再转向。每轮约3帧≈150ms低速倒车，再等稳复核；最多4轮。

### 5.5 保险

- `VisionNav_Service`：`g_tick - g_nav.start_tick > 4500`拍→Car_Stop、state=TIMEOUT、清auto_grasp。
- `VisionNav_Fresh()`失败（valid=0或超200ms）：主循环每次进Service发现不新鲜；超时阈值后Car_Stop、state=LOST、清auto_grasp。
- 所以视觉抖动几帧最多短暂“保持上一轮控制量等待”，超过200ms必停。
- `VisionNav_ManualStop()`：`Car_Stop(); g_nav.state=IDLE; aligned_count=0; turn_phase=0; turn_frames=0; prealigned=0; auto_grasp=0; error=NONE;` 不调用舵机复位。

## 6. 自动抓取与放置：`VisionNav_ServiceGrasp()`

### 6.1 `VisionNav_BeginGrasp()`（第1039行）

只允许`g_nav.state==VNAV_DONE && has_target`；否则`error=VNAV_ERR_NOT_READY(5)`。通过则：

```c
Car_Stop();
Servo_SetPulse(1,1500); Servo_SetPulse(2,900);
Servo_SetPulse(3,2010); Servo_SetPulse(4,1500);  // 开爪到抓取位
g_nav.grasp_tick = g_tick;
g_nav.state = VNAV_GRASP_OPEN;                    // 10
```

### 6.2 每步计时

每个状态里统一写法：

```c
if ((uint32_t)(g_tick - g_nav.grasp_tick) >= L10_xxx_TICKS) {
    发下一步舵机命令；
    g_nav.grasp_tick = g_tick;     // 这一动作的起点重置
    g_nav.state = 下一状态;
}
```

| 当前状态 | 到拍数后执行 | 新状态 |
|---|---|---|
| 10 OPEN (120拍) | `Servo_SetPulse(4,1850)`只改D为夹紧 | 11 CLOSE |
| 11 CLOSE (90拍) | A1500 B900 C1800 D1850 — C向上抬，D仍夹紧 | 12 LIFT |
| 12 LIFT (120拍) | **同一周期同时** A2480、B1330、C2500、D1850 | 14 PLACE_MOVE |
| 14 PLACE_MOVE (300拍) | **只发** `Servo_SetPulse(4,1500)`最后松爪 | 15 PLACE_RELEASE |
| 15 PLACE_RELEASE (120拍) | 仅state=16；保持末脉宽 | 16 PLACE_DONE |

- 关键：D夹爪从状态11到状态14结束，一直是1850；在12 LIFT代码也重新发D1850（保持）；PLACE_MOVE四路都发时D仍是1850；只有状态14的300拍结束才发D1500。这个顺序是用户明确要求的“前三个完成后最后才放”。
- `Servo_SetPulse()`在`firmware/BSP/servo.c`第74行：限幅（ABC500~2500,D900~1900）→`g_servo[axis-1]=us`→`__HAL_TIM_SetCompare(&htim3,Servo_Channel(axis),us)`。立即返回、无位置反馈。
- 为什么等待3s：无舵机反馈，只能保证软件先发ABC再等足时间。改机械臂/负载后需重标`L10_PLACE_TICKS`；不要改成D与ABC同时发。

## 7. 360°扫描：`VisionNav_BeginScan()` / `VisionNav_ServiceScan()`

### 7.1 启动（第1011行）

`T`(auto_grasp=1)或`S`(auto_grasp=0)进：校验已标定（不要求当前看得见红块）；重置计数值；`scan_seen=0; scan_eval_seq=g_vis.seq; scan_start_odo=g_odo; scan_target=Car_SpinPulses(360); scan_tick=g_tick; state=VNAV_SCAN(17)`。

### 7.2 服务（第841行，每次主循环）

- 超时`g_tick-scan_tick>1800`(18s)→Car_Stop、state=SCAN_FAIL(19)、auto_grasp=0。
- 新一帧有效：`scan_seen++`；否则清0。到`VA_SCAN_FOUND_FRAMES=3`：
  `Car_Stop(); scan_seen=0; scan_found_tick=g_tick; state=VNAV_SCAN_FOUND(18);`
- 检查`g_odo - scan_start_odo >= scan_target`→Car_Stop、state=19、auto_grasp=0。
- 否则持续`Car_SpinRight(VA_SCAN_SPEED=10)`。注意是每次主循环保持右转目标，不是调用阻塞`Car_SpinAngle`，因此按0还能响应。

### 7.3 命中后确认（state18）

等`g_tick-scan_found_tick>=55`(550ms > 300ms滑行)：
- `VisionNav_Fresh()`仍真→清aligned/turn/retry/backoffs/prealigned、重置`start_tick=g_tick`；`w_filt/cx_filt`取最近中位；`state=VNAV_ALIGN(1)`，随后自动进入正常靠近→可能grasp。
- 否则→`scan_seen=0; scan_eval_seq=g_vis.seq; state=VNAV_SCAN(17)`，保留`scan_start_odo/target`继续扫剩余角度，不会重置一整圈。

`Car_SpinPulses(deg)`在`MDK-ARM/MOVE.c`：`deg*0.0174533*(200/2)*(1560/188)*1.52`取整；`K_SPIN=1.52`为原工程多次实测355~364°的标定系数。`Car_SpinAngle()`改为调用该公共函数以保持同源。

## 8. 电机/舵机底层最小知识

- `Car_Mix(forward,turn,strafe)`把三个分量叠加写入四轮目标：LF=F+T+S, RF=F−T−S, LB=F+T−S, RB=F−T+S；每轮仍由原速度PI闭环，不绕过限幅/PID。
- `Car_Stop()`：四轮目标清零、`Motor_ResetPID()`、`g_coast_ticks=30`→之后300ms自由滑行；因此控制上必须提前停、等稳。
- `Servo_SetPulse`：`Servo_Channel(axis)`把1~4翻成通用`TIM_CHANNEL_1~4`；`&htim3`指定定时器；`__HAL_TIM_SetCompare`宏按通道写CCR1~4。`g_servo`是最后命令值不是实际角度。
- TIM3 PSC=71→1MHz计数(1μs/tick)，ARR=19999→20000×1μs=20ms=50Hz；CCR=1500→高电平1500μs，周期仍20ms。

## 9. 你该怎么按要求讲

1. **40秒总览**：K230感知红块→USART1 14B测量→STM32状态机闭环靠近→TIM6节拍/速度环/舵机时序→到位自动抓取→ABC同步转移→最后松爪→T模式360扫描。
2. **挑两个算法点深入**：非阻塞脉冲对中（为什么连续转向会摆、怎么停稳复核、怎么双向修正）；机械臂无反馈的定时状态机（为什么D最后、为什么3s保守等待）。
3. **通信只记接口**：USART1 K230 115200/14B；USART2蓝牙单字节ASCII+7字节绝对脉宽；遥测T/U/V/S/N。不要把上位机内部细节讲成重点。
4. **主动说边界**：夹爪YOLO只是显示；红块颜色阈值受光照；舵机开环延时；标定RAM易失；360是近似。这会让答辩更可信。
