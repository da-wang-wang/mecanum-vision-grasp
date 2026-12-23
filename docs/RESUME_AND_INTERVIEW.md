# 简历写法与面试讲解

## 1. 一句话项目定位

**“基于K230与STM32F103的麦克纳姆轮视觉闭环抓取小车：红块颜色测量闭环靠近、四轴舵机自动夹取、同步转移并最后松爪、360°扫描搜索。”**

这个定位包含了：嵌入式实时控制、视觉感知、通信协议、执行器时序、工程调试，适合嵌入式/机器人/运动控制/边缘AI方向简历。

## 2. 简历项目经历（可直接改）

### 中文版 · 紧凑4条

**麦克纳姆轮视觉抓取小车 | STM32F103 + K230 + YOLOv8 | 独立/核心开发**

- 负责基于STM32F103与K230的四轮麦轮抓取系统，设计USART1 14字节二进制视觉协议（帧头/16位小端/校验/心跳/200ms超时）及蓝牙USART2单字节ASCII+7字节舵机脉宽协议，打通感知—控制—执行闭环。
- 设计非阻塞视觉靠近状态机：运行标定抓取位`W/cx`，多帧中位数滤波、先直行到78%近区、单帧小脉冲转向+滑行等待、停稳复核、偏小递减提前量补近/偏近小步倒车，解决底盘惯性+相机延迟导致的摆动和过冲。
- 设计四轴舵机定时状态机：抓取位开爪→D1850夹紧→C1800抬起→A2480/B1330/C2500同周期转移→等待三轴到位后**最后才**D1500松爪，保证转移中物块不掉；用10ms系统拍计时不阻塞蓝牙急停。
- 基于K230实现红色LAB检测与YOLOv8n夹爪触点检测同循环显示；独立采集/整理69张标注、训练单类模型并转换为kmodel上板；设计T模式360°非阻塞扫描，用编码器里程计判断一整圈，连续3帧确认后自动接靠近抓取。

### 中文版 · 短3条（简历空间少时）

- 基于 K230 + STM32F103 开发麦轮视觉抓取小车：K230 红块检测/YOLOv8 夹爪触点识别，USART 14B 二进制帧传输；STM32 完成闭环靠近、自动抓取与四轴舵机放置时序。
- 设计视觉伺服：运行标定 W/cx，帧中位数、停稳复核、单帧小脉冲对中+双向微调，解决惯性+延迟导致的摆动；加入心跳/超时/急停保护。
- 用编码器里程实现非阻塞360°扫描；机械臂采用同步三轴转移、夹爪最后松开的顺序，Keil 0 Error/0 Warning，完成实车联合调试。

### English resume bullets

**Mecanum-Wheel Vision-Grasp Robot | STM32F103 · Kendryte K230 · YOLOv8n · Keil MDK**

- Built a non-blocking STM32 vision-servoing state machine for a mecanum-wheel robot: run-time grasp-pose calibration (`W`, `cx`), 3-frame median filtering, coarse approach to 78% target size, single-frame pulsed yaw correction with coast settling, staged retries and bounded reverse correction.
- Designed a UART binary vision protocol from K230 to STM32 (0xAB frame header, 16-bit little-endian geometry, checksum, heartbeat, 200ms timeout) and a Bluetooth HMI protocol for per-key ASCII commands, 7-byte absolute servo frames and periodic telemetry.
- Implemented a time-triggered four-axis servo pick/place state machine: close gripper to D=1850, lift at C=1800, command A/B/C simultaneously to the placement pose while holding D closed, then release D=1500 only after a 3.0s settle window; 10ms TIM6 tick keeps emergency stop responsive.
- Trained a single-class YOLOv8n `claw_tip` detector from 69 curated images (held-out test mAP@0.5 1.000, mAP@0.5:0.95 0.522), converted ONNX to K230 kmodel, and ran red-LAB + YOLO inference in one camera loop (~10–11 FPS).

> 不要写“实现工业级可靠抓取/任意环境高精度”。改为“完成实车原型验证，识别并解决惯性、视觉延迟、开环舵机时序等工程问题”更可信。

## 3. 项目技术栈关键词（用于简历/ATS）

`STM32F103` `Embedded C` `Keil MDK` `ARMCC` `UART/USART` `HAL` `PWM` `TIM` `Encoder` `PID` `Finite State Machine` `non-blocking scheduler` `Mecanum drive` `Kendryte K230` `CanMV` `MicroPython` `OpenCV-style LAB threshold` `YOLOv8n` `ONNX` `nncase` `model quantization` `Bluetooth SPP` `PowerShell` `WinForms` `serial protocol` `fault tolerance`

## 4. 面试时建议按“STAR”讲

### S/T 背景与任务

> “小车需要从远处识别红方块并自动靠近到机械臂能抓的位置，抓起来转移到指定姿态；红块不一定在正前方，所以还要能扫描周围。难点是相机有延迟、底盘有300ms滑行惯性、舵机没有位置反馈。”

### A 设计取舍

1. **分层**：K230只给测量，STM32做实时决定，断视觉自动停车不盲走。
2. **运行标定**：目标W/cx不是写死，在抓取位手动摆好后`v`记录9帧中位数；换场景只需重标。
3. **不连续转向**：最初比例转向会抖/摆，改成运动时只直行，偏差大先停、单帧小脉冲缓慢回正、滑行完再量。这是我在实车调试里解决的最主要问题。
4. **双向微调**：停稳后偏小递减提前量补近、偏近小步倒车；状态机管理最多次数和超时。
5. **夹爪最后松**：A/B/C同步转移，D保持1850整个转移，等3s后才可以D1500；软件顺序确保不会半路丢块。
6. **扫描不阻塞**：不用`HAL_Delay`/`while`转圈，主循环10ms拍度用编码器里程判断360°，随时响应空格停车。

### R 结果

> “Keil ARMCC编译0 Error/0 Warning；实车红块+夹爪同循环约10~11fps；能够完成标定、视觉靠近、到位夹取、抬起、ABC同步转移最后松爪；T模式能360°扫描找块并接全流程。夹爪模型是本次训练的附加感知验证，目前作为显示不参与控制，这是我有意保留的安全边界。”

## 5. 老师/面试官可能追问

**Q1：为什么不用一个芯片？**
> K230擅长摄像头/图像，但它是MicroPython应用层、实时IO安全不如STM32；STM32有精确定时PWM、编码器、HAL中断、独立看护逻辑。分工让视觉故障时仍能安全停车；也降低视觉帧率波动对轮速环影响。

**Q2：怎么知道机械臂真的到位/夹住？**
> 目前没有舵机位置/力反馈，也无法保证。所以动作采用保守定时等待，状态只表示命令序列完成。我知道局限，改进会加电流/角度/限位或视觉确认。D最后松是纯软件顺序控制，避免在ABC还没走完时提前张开，但仍不可保证物理上完全到位——这是我要诚实说明的。

**Q3：视觉W/cx怎么得到？为什么不用YOLO找红块？**
> 红块颜色特征稳定，LAB阈值延时低，且能直接给出连续几何量W/cx；我训练的YOLO是用来检测夹爪金触点作为扩展展示。红块越近W越大，标定抓取位W作为停止目标；cx与目标中心差用于转向。YOLO夹爪模型实拍分数较低（约0.059/0.036），所以只显示不控制。

**Q4：为什么停这么复杂，不直接PID？**
> 底层轮速PI是有的；但视觉位置环如果连续追会受相机帧延迟+惯性+300ms自由滑行影响而振荡。所以外环用离散决策：中位滤波、死区、停在安全位置、小脉冲、等待滑行、复核、有限重试。控制工程上这是“把不稳定因素隔离掉”，不是不会写PID。

**Q5：状态机为什么非阻塞？**
> 如果用HAL_Delay等舵机，主循环收不到蓝牙0；用户可能无法急停。用g_tick拍数判断等待，主循环还能收命令、刷遥测、立即停车。T扫描同样用里程分步右转，不调用阻塞Car_SpinAngle。

**Q6：通信怎么保证不串包/误动作？**
> 视觉帧固定14B带0xAB头和校验和；蓝牙7B帧用s_bt_idx状态和固定头尾，且正在收帧时后续可打印字节也不当ASCII；上位机只有连续收到合法遥测1.2s内才允许发动作；急停0任何时优先。若没有收到完整帧/看到非法值，就不会更新valid。

**Q7：你最大的贡献是什么？**
> 在已有基础工程上，把“感知测量→状态机→轮速闭环→舵机动作时序→安全退出”完整串通，并通过实车调试解决连续转向振荡、过冲停不稳、舵机开环最后松爪等系统问题；同时做了YOLO训练部署验证和整套文档。底层PID/HAL、学长资料不是我的原创，我在贡献说明中已标明。

**Q8：360°真的准吗？**
> 用原工程实测角度里程标定 K_SPIN=1.52，原Car_SpinAngle实测355~364°，有±5°左右打滑误差，不是绝对编码器。我们目标只是扫描发现红块，允许范围不精确到1°；到里程目标或18s超时停车。发现滑行后若目标滑出视野会继续用剩余里程找，不会二次重置整圈。

**Q9：如果要量产/再改进？**
> 视觉补光、扩充多场景数据、把夹爪检测加入控制前先提升置信度并做多帧稳定与两只几何约束；舵机加反馈闭环；把标定参数存Flash带校验；IMU/轮式里程融合小角度转向；状态机拆独立模块单元测试+硬件在环；看门狗和电流检测。

## 6. 60秒电梯陈述

> “我做的是K230和STM32F103的麦轮视觉抓取小车。K230用颜色阈值测红块，通过USART1发14字节带校验和心跳的测量帧；STM32用TIM6每10ms拍度做四轮速度闭环和状态机。视觉靠近先在抓取位记录目标W/cx，到近区用单帧小脉冲回正、停稳复核、偏小递减提前量补近、偏近小步倒车，规避了连续转向在惯性和延迟下的摆动。到位后机械臂开爪、夹紧、抬起，A/B/C同步到放置姿势，D夹紧保持到等3秒后才最后松爪。红色不在前方时，T命令通过编码器里程非阻塞扫描360°，连续3帧识别后自动接回流程。底层已有模板我如实标注，自己重点在闭环状态机、通信协议、动作时序和实车调试。”

## 7. 演示/面试注意事项

- 开场先讲框图（K230视觉→UART→STM32→电机/舵机），不要一上来念`main.c`三十个变量。
- 被问细节时打开 `docs/CODE_WALKTHROUGH.md` 对应函数；能背出状态数字4/14/15/16/17/19和关键值W78%/85%、提前量10、±5px、±20px、200ms、45s、3s。
- 实物演示前先重新标定`v`，确认电池/调试线固定；第一次把轮子架空确认转向符号。不要在陌生评委面前直接⑤满场转。
- 如实区分原创/模板/学长参考/第三方库；不要念“全部独立手写”。被问AI时按学校/公司规定诚实回答。
