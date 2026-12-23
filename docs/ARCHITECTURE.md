# 系统架构与协议

## 1. 任务分工

| 模块 | 硬件/软件 | 负责什么 | 不负责什么 |
|---|---|---|---|
| 感知端 | K230 CanMV + GC2093 | 红块检测、夹爪触点 YOLO、同屏显示、USART 发红块测量 | 不控电机、不做运动决策、YOLO结果不进串口 |
| 实时控制 | STM32F103VET6 + Keil | 四轮速度 PID、麦轮运动、四轴舵机 PWM、状态机、超时/停车、遥测 | 不跑图像算法 |
| 人机交互 | PC PowerShell WinForms | 连接蓝牙虚拟串口、按钮/键盘、标定、显示遥测、发单字节命令/7字节脉宽 | 不做闭环控制；没有有效遥测时禁止发动作 |

核心原则：**K230给“测量值”，STM32负责“决定什么时候、用什么速度、停多久、出故障怎么办”。** 因此视觉掉线/夹爪遮挡不会让车辆盲目前进。

## 2. 硬件连接

### 2.1 STM32 USART1 ↔ K230 UART2

| K230 40Pin | K230 GPIO/功能 | STM32引脚/外设 | 说明 |
|---|---|---|---|
| 脚11 | GPIO5 / UART2_TX | PA10 / USART1_RX | 主数据线，必需 |
| 脚13 | GPIO6 / UART2_RX | PA9 / USART1_TX | 可选回线；本流程只K230→STM32 |
| GND | GND | GND | 必须共地 |

- 两边都 **115200 8N1**（8数据位，无校验，1停止位）。
- K230独立供电（充电宝Type-C 5V）；**不要**把K230的5V/3.3V接到STM32；只共地。
- K230不是蓝牙的USART2；两组串口在STM32里分开处理。

### 2.2 STM32 USART2 ↔ 蓝牙模块 ↔ PC

- STM32 USART2通过AFIO重映射到 **PD5=USART2_TX、PD6=USART2_RX**。
- 蓝牙模块（工程按HC-05类SPP串口透传使用）RX接PD5，TX接PD6，共地。
- PC与蓝牙配对后Windows出现虚拟串口（本车示例 `COM11 蓝牙 98DA50033607`）。上位机脚本用 `.NET SerialPort` 115200/8/N/1 打开它。
- 上位机用Windows蓝牙SPP GUID读取注册表串口和MAC地址，和`$script:CarMac`比较，自动标出`*小车蓝牙`。

### 2.3 STM32外设分工

| 外设 | 用途 |
|---|---|
| TIM1 CH1~4 | 四轮电机驱动 PWM |
| TIM2/TIM8/TIM4/TIM5 | 四轮编码器计数（TIM6中断里累加进g_enc） |
| TIM3 CH1~4 | 机械臂 A/B/C/D 舵机 50Hz PWM；PSC=71,ARR=19999，CCR值即高电平μs |
| TIM6 | 10ms周期更新中断：读编码器、SpeedLoop_Update()、g_tick++ |
| USART1 | K230视觉帧（中断逐字节接收） |
| USART2 | 蓝牙与PC通信（中断逐字节接收） |

## 3. 通信协议

### 3.1 K230→STM32：14字节视觉帧

| 字节 | 字段 | 宽度 | 说明 |
|---:|---|---:|---|
| 0 | `0xAB` | 1 | 帧头 |
| 1 | `found` | 1 | 1=有合法红块；0=心跳/无红块 |
| 2–3 | `cx` | 2 | 红块中心x，小端 |
| 4–5 | `cy` | 2 | 红块中心y，小端 |
| 6–7 | `w` | 2 | 红块外接框宽，小端；控制用 |
| 8–9 | `h` | 2 | 红块外接框高，小端 |
| 10–11 | `pixels` | 2 | 红块像素数（>65535饱和；诊断用） |
| 12 | `seq` | 1 | K230发送序号0~255回绕 |
| 13 | `chk` | 1 | `sum(buf[0..12]) & 0xFF` |

- 帧长固定14字节，二进制，不是ASCII文本。坐标/尺寸均16位小端：`cx = buf[2] | (buf[3]<<8)`。
- **心跳**：没看到红块时每帧也发`found=0`，其余为0。STM32 `g_vis.last_tick`每个校验通过帧更新；靠近服务`VisionNav_Fresh()`要求`g_vis.valid==1`且`g_tick - g_vis.last_tick <= VIS_STALE_TICKS(20拍=200ms)`。
- K230想至少每50ms发一帧；加入YOLO后同循环实测约10~11帧/秒，仍足够低于200ms超时。
- K230把夹爪YOLO结果画屏/打日志，但**不放入**这个帧，因此不参与运动决策或“夹稳确认”。

K230发送函数：`k230/vision_approach_k230.py::send_frame()`；STM32解析：`firmware/Core/Src/main.c::Vision_Feed()`。

### 3.2 PC→STM32：单字节ASCII命令

普通功能用一个ASCII字符即可：

| 命令 | 字节 | 作用 |
|---|---:|---|
| `F`/`B`/`L`/`R` | 46/42/4C/52 | 前进/后退/左平移/右平移，速度用`g_bt_speed` |
| `Q`/`E` | 51/45 | 左/右原地转 |
| `0` | 30 | 停车并退出自动调度；最高优先 |
| `+`/`-` | 2B/2D | 手动手速档±5，范围25~70，上电25 |
| `q`/`w` `e`/`r` `t`/`y` `u`/`i` | 小写 | A/B/C/D 点动−/+20μs |
| `m` | 6D | 四轴回默认脉宽A1500/B2100/C2500/D1500 |
| `v` | 76 | 记录当前抓取位目标（最近9帧中位数→target_w/cx） |
| `V` | 56 | L09只靠近；`H`=一键正前方靠近抓取放置 |
| `G` | 47 | 仅状态4到位后执行L10抓取/放置 |
| `S` | 53 | 360°扫描→靠近（不抓） |
| `T` | 54 | 360°扫描→靠近→抓取→放置 |

- STM32 `HAL_UART_RxCpltCallback()`收到USART2字节：空闲且可打印→`g_bt_cmd=rx2`。主循环取走清零、先处理自动/急停分支，再按普通`switch`执行手动命令。
- 自动运行中（状态1~3、9~18）手动命令被忽略，只认`0`；`0`走`VisionNav_ManualStop()`→`Car_Stop()`、状态IDLE、清自动标志；**不会自动Servo_Reset**，已下发舵机目标保持。
- `0`在代码中有两层：先特殊分支手动停止，然后`switch`的`case '0'`再Car_Stop；均安全幂等。

### 3.3 PC→STM32：7字节绝对舵机脉宽帧（姿势窗口）

给某个轴直接设定精确微秒（手动调姿势/播放存储姿势）时使用：

```text
byte0 0x11 帧头
byte1 0x06 长度/类型
byte2 0xA0 | axis   A1~A4 → A/B/C/D
byte3 脉宽低8位
byte4 脉宽高8位      小端：us=buf3|(buf4<<8)
byte5 0x12 帧尾1
byte6 0x23 帧尾2
```

例：C轴2500μs → `2500=0x09C4` → 发 `11 06 A3 C4 09 12 23`。PC `New-PulseFrame()`生成；STM32 `BtServo_Feed()`逐字节收齐后校验字段并调用`Servo_SetPulse(axis,us)`。

**共享字节流分拣**：USART2接收回调里

```c
if (s_bt_idx != 0 || rx2 == 0x11) BtServo_Feed(rx2);
else if (rx2 >= 0x20 && rx2 <= 0x7E) g_bt_cmd = rx2;
```

`static uint8_t s_bt_idx`表示当前已经收了几字节的7字节帧，0=空闲。只要帧已开始（idx!=0）或当前字节是帧头0x11，后续全部交给`BtServo_Feed()`，直到收满7字节、校验/执行后idx归0。否则可打印ASCII才写入`g_bt_cmd`。这样帧内`0x40('@')`、`0x23('#')`等载荷不会误当手动命令。自动抓取中的动作不是由PC逐帧发7字节，而是STM32固件内部自己按状态调用`Servo_SetPulse()`；7字节格式用于姿势窗口/播放。

### 3.4 STM32→PC：ASCII周期遥测

- `g_tick`由TIM6每10ms加1。主循环每10拍(100ms)发`T=… A=… O=… D=…`和`U=…`；每20拍(200ms)发`V=… C=… X=… Y=… W=… H=…`、`S=a,b,c,d`、`N=state,W,TW,X,TX,R,C,E`。
- 由`sprintf`转ASCII文本，`HAL_UART_Transmit(&huart2,...)`发USART2，经蓝牙模块到PC虚拟串口。
- PC每80ms定时`ReadExisting()`把收到的字符追加到缓冲，按`\n`切整行、去`\r`，`Update-TelemetryFromLine()`按前缀用正则解析后刷新标签。
- `S=`是`g_servo[]`最后命令值（不是实际角度）；`V=`等是测量/状态。只有合法遥测刷新`LastValidRx`，超1.2s不健康则上位机拒绝继续发动作，防止断链盲控。

## 4. STM32软件架构

### 4.1 中断层 vs 主循环

| 上下文 | 函数/动作 | 设计约束 |
|---|---|---|
| TIM6更新中断(10ms) | 累加四轮编码器计数并清零；`SpeedLoop_Update()`；`g_tick++` | 短、固定周期，为全部时间判断和速度闭环提供节拍 |
| USART1接收中断 | `Vision_Feed(rx1)`；重新`HAL_UART_Receive_IT` | 只拼帧校验写`g_vis`，不直接运动 |
| USART2接收中断 | 单字节/7字节分拣；`g_bt_cmd=rx2`；重新挂接收 | 只发命令/改脉宽请求，不跑长任务 |
| 主循环while | 处理`g_bt_cmd`；`VisionNav_Service()`；周期遥测 | 状态机逐步执行，不用阻塞延时，0始终能响应 |
| 机械臂输出底层 | `Servo_SetPulse()`限幅→存g_servo→写TIM3 CCR | 立即返回，不回读实际角度 |

### 4.2 状态号（`g_nav.state`，与上位机N=一致）

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | `VNAV_IDLE` | 待机/手动 |
| 1 | `VNAV_ALIGN` | 原地小脉冲对中 |
| 2 | `VNAV_DRIVE` | 直行靠近；近区误差大时切回ALIGN |
| 3 | `VNAV_SETTLE` | 停车等稳后复核 |
| 4 | `VNAV_DONE` | 到位；H/T自动接抓取 |
| 5 | `VNAV_TOO_CLOSE` | 倒车多轮仍偏近，人工处理 |
| 6 | `VNAV_LOST` | 视觉超时（>200ms无有效）停车 |
| 7 | `VNAV_TIMEOUT` | 靠近>45s停车 |
| 8 | `VNAV_UNDERSHOOT` | 补近多次仍偏小停车 |
| 9 | `VNAV_BACKOFF` | 小步倒车修正 |
| 10 | `VNAV_GRASP_OPEN` | 发开爪抓取姿势，等1.2s |
| 11 | `VNAV_GRASP_CLOSE` | D1850夹紧，等0.9s |
| 12 | `VNAV_GRASP_LIFT` | C1800抬起，等1.2s |
| 13 | `VNAV_GRASP_HOLD` | 保留旧编号，当前流程不进入 |
| 14 | `VNAV_PLACE_MOVE` | A/B/C同时到2480/1330/2500，D保持1850，等3.0s |
| 15 | `VNAV_PLACE_RELEASE` | 最后D1500松爪，等1.2s |
| 16 | `VNAV_PLACE_DONE` | 放置完成保持 |
| 17 | `VNAV_SCAN` | 非阻塞慢右转扫描 |
| 18 | `VNAV_SCAN_FOUND` | 连续3帧见红→停车等550ms确认 |
| 19 | `VNAV_SCAN_FAIL` | 一圈/18s未找到停车 |

错误码`g_nav.error`：0无；1未停稳不能标定；2红块样本不足/无新鲜帧；3目标值异常；4未标定；5当前状态不允许。

### 4.3 参数与状态分离

- `firmware/Core/Inc/robot_config.h`：速度、转向、容差、舵机脉宽、等待拍数等可调宏，**只有常量**。
- `firmware/Core/Inc/robot_state.h`：`VisionData g_vis`（ISR写/主循环读的volatile字段）、`VisionRx g_visrx`（收帧草稿）、`VisionNavState g_nav`（全部运行记忆）、状态/错误枚举、main内部前置声明。
- `firmware/Core/Src/main.c`：流程；用结构体点号访问，如`g_nav.state`、`g_vis.w`。`g_nav`只在主循环读写，不需要volatile；`g_vis`跨中断需volatile。

### 4.4 为什么是离散小脉冲，不是连续PID转向

实车调试遇到的真实问题是：底盘惯性 + 相机帧延迟 + `Car_Stop()`的300ms自由滑行 → 连续比例转向/边走边修正会过冲，再反向追，出现左右来回摆。最终策略：

1. 远处直行，只有偏差特别大（>200px）或到近区（W≥78%目标）才停下回正；
2. 原地对中每次只发1个视觉帧约50ms的转向脉冲（速度3~4），随后一定要停车，等滑行完再量；
3. 死区±20px内连续稳定3帧才允许继续；
4. 停车700ms复核；偏小用递减提前量补近，偏近小步倒车；
5. 视觉值取最近3帧中位数（标定取最近9帧），剔除瞬时噪声。

这是“针对实物非理想特性调出来的控制策略”，是项目里最能讲工程取舍的部分。

### 4.5 机械臂时序的物理约束

- `Servo_SetPulse(axis,us)`只写TIM3 CCR，立即返回；没有角度回读。`g_servo[]`/`S=`是最后命令，不是实际位置。
- 所以动作必须“发目标→等足够时间→下一步”。等待用`g_tick`拍数而不是HAL_Delay：10ms/拍；主循环仍活。
- 夹爪最后松：A/B/C同时下发后D仍保持1850，等300拍=3.0s，之后才单独发D1500；如果PC或代码同一周期发D1500会提前释放。当前顺序由`VisionNav_ServiceGrasp()`分支严格保证。
- 如果实际机构负载更慢导致3s不够，应改`robot_config.h`中的`L10_PLACE_TICKS`，不要改成与D同时发。

### 4.6 360°扫描与里程

- `Car_SpinPulses(deg)`在`MDK-ARM/MOVE.c`，使用原`Car_SpinAngle`实测标定参数：`PULSE_PER_MM=1560/188`、`WHEEL_BASE=200mm`、`K_SPIN=1.52`（360°实测355~364°，取中值）。
- `VisionNav_BeginScan()`记录`g_nav.scan_start_odo=g_odo`并算`scan_target=Car_SpinPulses(360)`。
- `VisionNav_ServiceScan()`每主循环调用`Car_SpinRight(10)`；读编码器里程达到目标或18s超时→停。连续3个新鲜有效帧→停车等55拍(550ms)>300ms滑行→若仍新鲜则进入ALIGN；否则保留里程起点继续扫剩余角度。
- 关键是非阻塞：若直接调用带while的Car_SpinAngle，主循环无法处理蓝牙0和遥测，安全响应差。

## 5. 参数总表（详见robot_config.h）

### L09视觉

| 宏 | 值 | 含义 |
|---|---:|---|
| `VIS_STALE_TICKS` |20u|视觉完整帧超时200ms|
| `NAV_HIST_N` |9u|原始样本环9|
| `NAV_CAL_MIN_SAMPLES` |5u|至少5个有效样本可标定|
| `VA_FILTER_N`|3u|控制取最近3帧中位数|
| `VA_FAR_SPEED`/`VA_NEAR_SPEED`|12/7|远/近直行速度(脉冲/10ms)|
| `VA_TURN_MIN`/`MAX`/`ALIGN_DIV`|3/4/24|小脉冲转向速度与比例|
| `ALIGN_PULSE_FRAMES`|1u|每次对中只给1帧约50ms通电|
| `VA_PREALIGN_RATIO_PCT`|78|直行到78%目标才近区回正|
| `VA_COARSE_MAX_ERR`|200|远区误差>200px提前停|
| `VA_TURN_SIGN`|1|正误差向右转；反向装可改−1|
| `VA_CX_DEADBAND`|20|横向死区±20px|
| `VA_SLOW_RATIO_PCT`|85|到85%目标降慢速|
| `VA_STOP_AHEAD_PX`|10|首次提前10px停|
| `VA_SIZE_TOL_PX`|5|停稳允许尺寸误差±5px|
| `VA_ALIGN_CONFIRM`|3u|死区连续3帧才确认|
| `VA_SETTLE_TICKS`|70u|停车等700ms|
| `VA_MAX_RETRIES`/`VA_MAX_BACKOFFS`|3u/4u|偏小补近/偏近倒车最大次数|
| `VA_TIMEOUT_TICKS`|4500u|靠近总超时45s|
| `VA_BACKOFF_SPEED`/`FRAMES`|6/3u|倒车速度6，每轮最多3视觉帧≈150ms|

### L10机械臂

```text
抓取位: A1500 B900 C2010 D1500(开)
夹紧:   D1850            等90拍=0.9s
抬起:   C1800 D1850      等120拍=1.2s
放置:   A2480 B1330 C2500 (D仍1850)  同时发，等300拍=3.0s
松爪:   最后单独 D1500   等120拍=1.2s
```

### 扫描

`VA_SCAN_SPEED=10`、`VA_SCAN_FOUND_FRAMES=3`、`VA_SCAN_SETTLE_TICKS=55`、`VA_SCAN_TIMEOUT_TICKS=1800`(18s)。

## 6. 安全与可恢复性

- 视觉超时200ms → `Car_Stop()`且状态6。
- 靠近45s/扫描18s超时停车并清自动标志。
- 任何时刻`0` → 手动停止，退出后续状态机；不自动复位舵机，避免夹着物块时意外掉落。
- 自动运行中只接受0，其它手动命令被忽略，防止手动/自动同时写轮速目标。
- `Car_Stop()`：四轮目标0、清PID、给30拍(300ms)自由滑行；此物理滑行也是提前量/停稳等待/扫描安全间隔的来源。
- 舵机限幅：A/B/C 500~2500，D 900~1900。
- 已知边界：无舵机位置反馈、无夹持力反馈、红块颜色阈值受光照影响、YOLO检测只见效于显示。
