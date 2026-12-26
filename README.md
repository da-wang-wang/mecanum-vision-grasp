# Mecanum Vision Grasp · 麦克纳姆轮视觉抓取小车

**项目归属：25自动化4班 聂忠敏｜在肖浩文毕业设计原始资料基础上复刻改进**

> [!CAUTION]
> **打板前必读：随附 Gerber 版本的电源模块位置有已知装配偏差，不能直接打板/直接插装！**  
> 图中红圈标出的排针/插座位置与实际电源模块对不上，**实车约有几厘米（cm）偏差，电源模块插不上，无法直接对装**。本仓库原样保留 Gerber 只是留档；投板前请按实物电源模块尺寸、针脚位置和封装重新核对并修正设计。警示圈注图见 [Gerber 警示图](hardware/gerber/00_打板前必看_电源模块位置偏差.png)，详细说明见 [打板前必读](hardware/gerber/打板前必读_电源模块位置偏差.md)。

> **K230 视觉感知 × STM32 实时控制 × 蓝牙上位机**  
> 红块颜色闭环靠近 → 机械臂自动夹取 → A/B/C 同步转移、夹爪最后松开 → 360° 扫描补盲

![K230 实际采集画面：红方块位于夹爪之间](docs/images/k230_live_scene.jpg)

*上图是 K230 在装配现场采集的原始 RGB565 画面（800×480）：红方块位于两片夹爪之间。仓库同时保留夹爪金触点标注与预测对照图，见 `docs/images/claw_tip_gt_pred.jpg`。*

## 项目简介

这是一个面向电子设计/嵌入式课程设计与个人作品集的**视觉闭环移动抓取小车**。系统不是"遥控开到红块旁边再手抓"，而是把**识别、测量、运动、抓取、放置**串成了一个可标定、可中止的闭环：

- **K230**：使用 GC2093 摄像头，一路做红色连通域检测，另一路用 YOLOv8n 检测夹爪尖端的金色触点；屏幕同帧叠加显示。
- **STM32F103VET6**：从 K230 的 14 字节二进制帧还原红块的 `cx, W`，用标定值作为目标，完成对中、直行、减速、提前停车、停稳复核和双向微调；到位后自动执行四轴舵机抓取与转移。
- **PC 图形上位机**：PowerShell WinForms + 蓝牙 SPP 虚拟串口，负责标定、单步调试、一键正前方抓取、360° 扫描抓取和状态显示。
- **固件可复现**：仓库包含裁剪后的 Keil MDK 工程、发布 HEX、K230 脚本与 kmodel、上位机脚本、Gerber 制造文件和复现实验步骤。

> 这个仓库是**作品集/课程设计展示与复现资料**，不是量产产品。哪些代码是本次新增、哪些来自既有工程或参考学长资料，见 [docs/PROVENANCE.md](docs/PROVENANCE.md)。

## 功能亮点

| 能力 | 实现 |
|---|---|
| 红块检测 | LAB 颜色阈值 + 连通域，红色 `RED=(0,60,20,127,-30,60)`；取最大块的 `cx,cy,W,H,pixels` |
| 夹爪检测 | YOLOv8n 单类 `claw_tip`（金色圆形触点）；同屏预览，不进入运动控制 |
| 视觉遥测 | K230→STM32 USART1，14 字节二进制帧，帧头 `0xAB`，16 位小端 cx/cy/w/h/pixels + seq + 校验和 |
| 运行标定 | 在可抓取位置按 `v`，取最近 9 帧中位数记录 `W_target, cx_target`；无需改代码重新编译 |
| 视觉靠近 | 先直行到目标宽度 78%，近区才做脉冲式回正；W 到 85% 降速；目标前留提前量停车 |
| 稳定性设计 | 最近 3 帧中位数滤波、±20px 横向死区、停稳 700ms 复核、连续 3 帧确认、视觉 200ms 超时停车 |
| 双向修正 | 停稳偏小：低速补近最多 3 次、提前量逐次减半；偏近：小步倒车最多 4 轮 |
| 自动抓取 | 开爪到抓取位 → D=1850 夹紧 → C=1800 抬起，全程非阻塞定时状态机 |
| 转移与放置 | 抓稳后 **A=2480、B=1330、C=2500 同时下发**，D 保持 1850；等 3.0s 后**最后才**给 D=1500 松爪 |
| 360° 扫描 | `T`：原地非阻塞慢转，复用 `g_odo` 角度标定转一圈；连续 3 帧见红块停车；`S` 只扫描靠近不抓 |
| 安全停车 | 蓝牙 `0`/空格最高优先；自动中忽略手动运动；扫描超时 18s；靠近超时 45s；电机掉线保护 |
| 调试工具 | `③仅抓取(G)`、`④一键靠近抓取(H)`、`⑤扫描抓取(T)`，保留手动底盘/舵机控制 |

## 系统架构

```mermaid
flowchart LR
  PC["PC 图形上位机<br/>PowerShell WinForms"] <-->|"蓝牙 SPP / USART2<br/>PD5 TX / PD6 RX"| BT["蓝牙透传模块"]
  BT <-->|"USART2 115200 8N1"| MCU["STM32F103VET6"]
  K230["K230 CanMV<br/>GC2093 + ST7701 800×480"] -->|"USART1 115200 8N1<br/>14 字节视觉帧"| MCU
  K230 -.->|"本地屏幕<br/>红块框 + 夹爪框"| SCREEN["K230 屏 / IDE"]
  MCU -->|"四轮目标速度"| PID["四轮速度闭环"]
  PID --> MOTOR["4× 麦轮电机"]
  MCU -->|"TIM3 CH1~CH4 50Hz PWM"| SERVO["A/B/C/D 舵机<br/>底座/大臂/小臂/夹爪"]
  K230 -.->|"同一帧 chn1 RGB565"| RED["红色连通域<br/>find_blobs"]
  K230 -.->|"chn2 RGBP888 640×360"| YOLO["YOLOv8n kmodel<br/>claw_tip（仅显示）"]
```

### 关键数据流

1. **看见红块**：K230 在 `chn1` 800×480 RGB565 图上做 LAB 红块检测，得到 `found, cx, cy, W, H, pixels`。
2. **发给 STM32**：`send_frame()` 打包 14 字节二进制帧，从 UART2/GPIO5 经 PA10 到 STM32 USART1。没有红块也发 `found=0` 心跳。
3. **还原测量**：STM32 `Vision_Feed()` 逐字节按 `idx` 拼帧、校验、小端还原，写入 `g_vis`，并更新 `seq/last_tick`。
4. **闭环靠近**：`VisionNav_Service()` 推进状态机。测量用最近 3 帧中位数 `w_filt/cx_filt`，与 `target_w/target_cx` 比较；达标后状态 4。
5. **抓取/放置**：`VisionNav_BeginGrasp()` 启动；`VisionNav_ServiceGrasp()` 用 `g_tick` 比较每一步的等待拍数，依次发舵机脉宽。
6. **回传**：STM32 每 100/200ms 用 USART2→蓝牙发送 `T/U/V/S/N=` ASCII 遥测，上位机按 `\n` 拼行、正则解析并显示。

通信协议细节见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)；函数级代码导读见 [docs/CODE_WALKTHROUGH.md](docs/CODE_WALKTHROUGH.md)。

## 仓库结构

```text
mecanum-vision-grasp/
├── README.md                       # 本页：项目总览与快速入口
├── docs/
│   ├── ARCHITECTURE.md             # 系统架构、状态机、通信协议、关键参数
│   ├── CODE_WALKTHROUGH.md         # 重要函数逐段讲解（按执行顺序）
│   ├── REPRODUCE.md                # 接线、烧录、标定、首次低速测试、故障排查
│   ├── HARDWARE.md                 # 硬件/引脚/供电与 Gerber 说明
│   ├── PROVENANCE.md               # 原创边界、已有模板、学长参考、第三方许可
│   ├── RESUME_AND_INTERVIEW.md     # 简历项目写法、答辩提纲、常见问答
│   └── images/                     # 实拍画面、模型预测对照
├── firmware/                       # STM32F103 Keil MDK 工程（可直接打开）
│   ├── Core/Inc                    # 配置表 robot_config.h、状态表 robot_state.h
│   ├── BSP/                         # motor、servo；MDK-ARM/MOVE 为麦轮运动
│   ├── Drivers/                    # 仅保留编译所需 HAL + CMSIS
│   ├── MDK-ARM/L00_blink.uvprojx
│   ├── releases/L00_blink.hex      # 预编译发布固件
│   └── L00_blink.ioc               # CubeMX 配置
├── k230/
│   ├── vision_approach_k230.py     # 最终运行脚本：红块 + 夹爪双识别，14字节帧
│   ├── vision_approach_red_only_k230.py  # 纯红块早期版（对照，不参与主流程）
│   ├── tools/                      # 夹爪预览、红块像素标定等独立工具
│   ├── models/claw_yolov8n_best.kmodel   # 可直接部署到 /sdcard 的 K230 模型
│   └── training/                   # YOLO 训练/评估/转换脚本、指标（原始照片不公开）
├── host/
│   ├── 上位机_图形版.ps1
│   ├── 上位机_图形版.bat
│   └── arm_poses.json              # 示例姿势文件
├── hardware/
│   └── gerber/四轴机械臂小车_Gerber.zip  # 用户提供的嘉立创打板输出
└── references/
    └── senior_design/              # 学长资料摘录：仅学习参考，不参与编译
```

> K230 的完整原始训练图片未纳入仓库（个人拍摄场景，含无关环境）。`k230/training/` 只保留可公开的训练/评估/转换脚本与指标；`k230/models/` 保留可直接部署的 kmodel，`docs/images/` 仅放两张用于说明的 800×480 图像。

## 快速上手（TL;DR）

详细步骤和故障排查看 [docs/REPRODUCE.md](docs/REPRODUCE.md)。

1. **接线**：K230 `GPIO5/UART2_TX`（40Pin脚11）→ STM32 `PA10/USART1_RX`；K230 与 STM32 **共地**；K230 独立 5V；蓝牙模块在 USART2（PD5/PD6）。**不要**把 K230 的 5V/3.3V 接到 STM32。
2. **K230**：把 `k230/vision_approach_k230.py` 和 `k230/models/claw_yolov8n_best.kmodel` 放到 K230 `/sdcard/`（kmodel 文件名保持 `claw_yolov8n_best.kmodel`），用 CanMV IDE 运行脚本。屏幕应同时出现红块框/绿十字和夹爪识别框。
3. **STM32**：Keil MDK + ARMCC V5.06 打开 `firmware/MDK-ARM/L00_blink.uvprojx`，编译下载；或直接用 `firmware/releases/L00_blink.hex` 烧录后按 RST。上电后 K230 脚本继续运行，STM32 会通过 USART1 接帧。
4. **上位机**：运行 `host/上位机_图形版.bat`。选择带 `* 小车蓝牙` 标记的 COM 口并连接；确认右侧出现 `T/U/V/S/N` 实时数据。
5. **标定**：手动把车停在机械臂能抓到红块的位置 → 停稳约 1 秒 → 点 **`①记录抓取位(v)`** → 状态出现“目标已记录”，`TW/TX` 有效。**注意：标定值在 RAM，按 RST/重新烧录后需重标。**
6. **运行**：
   - 红块在正前方：`④一键靠近抓取(H)` → 到位自动抓取→抬起→A/B/C 同时转移→最后松爪；
   - 红块在侧后方：`⑤扫描抓取(T)` → 先慢转 360° 找红块，连续 3 帧确认后自动接全流程；
   - 只调试靠近：`②仅靠近(V)`；到位后只抓取：`③仅抓取(G)`。
7. **急停**：任何时候按空格/点“停车/中止”或串口发 `0`，立即停车并中止后续调度；已下发的舵机目标保持，不会自动回到中位。

### 命令速查

| 功能 | 上位机键/按钮 | 串口字节 |
|---|---|---:|
| 前进/后退/左移/右移 | W/S/A/D | `F/B/L/R` (`0x46/42/4C/52`) |
| 左转/右转/停车 | Q/E/空格 | `Q/E/0` (`0x51/45/30`) |
| 车速 ±5（25~70） | +/− | `+/-` |
| 舵机点动 ±20μs | 1~8 或按钮 | 小写 `q/w e/r t/y u/i` 对应 A/B/C/D −/+ |
| 四轴回默认 | R | `m` (`0x6D`) |
| 记录抓取位 | ① | `v` (`0x76`) |
| 仅视觉靠近 / 一键正前方 | ② / ④ | `V` (`0x56`) / `H` (`0x48`) |
| 仅自动抓取（需状态4） | ③ | `G` (`0x47`) |
| 360°扫描并靠近 | —（终端可用） | `S` (`0x53`) |
| 360°扫描并抓取放置 | ⑤ | `T` (`0x54`) |
| 绝对脉宽（姿势窗口） | 下发/播放 | 7 字节 `11 06 Ax 低 高 12 23` |

## 关键设计

### 1. 视觉靠近：非阻塞状态机 + 离散校正

```text
V/H/T → 标定检查 → DRIVE(2)直行
   W≥78%目标 → ALIGN(1)：一次1帧小转向脉冲 → 等300ms滑行结束 → 连续3帧±20px稳定
   W≥85%目标 → 慢速
   W接近目标 → 提前停车 → SETTLE(3)等稳复核
 └─ 偏小 → 补近最多3次，提前量10→5→2→1px逐次减半
 └─ 偏近 → 小步倒车最多4轮，每轮3帧 → 再SETTLE
 └─ |W-Wtarget|≤5px 且 |cx-target|≤20px → DONE(4)
```

**为什么改脉冲转向？** 实车调试时连续比例转向在图像延迟 + 底盘惯性 + 300ms滑行下会左右来回追。最终把行进中转向关掉，改成“偏了先停→小脉冲→等滑行→稳定计数→再走”，牺牲速度换稳定。相关参数集中在 `firmware/Core/Inc/robot_config.h`。

### 2. 机械臂：严格时序，夹爪最后松开

| 状态 | 动作（μs） | 发完后等待 |
|---|---|---:|
| 10 `GRASP_OPEN` | A1500 B900 C2010 D1500（开爪到抓取位） | 120拍 = 1.2s |
| 11 `GRASP_CLOSE` | **只发** D1850 夹紧 | 90拍 = 0.9s |
| 12 `GRASP_LIFT` | A1500 B900 C1800 D1850（C减小向上抬） | 120拍 = 1.2s |
| 14 `PLACE_MOVE` | **同一周期同时发** A2480 B1330 C2500；D保持1850 | 300拍 = 3.0s |
| 15 `PLACE_RELEASE` | A/B/C等待结束后，**最后才单独发** D1500松爪 | 120拍 = 1.2s |
| 16 `PLACE_DONE` | 保持最终脉宽 | — |

`g_tick`由 TIM6 每 10ms 中断加一；`g_tick - g_nav.grasp_tick >= L10_*_TICKS` 控制每一步，不用 `HAL_Delay` 死等。因此自动抓取期间仍能响应 `0`。舵机没有位置反馈，动作完成靠保守等待时间实现，见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。

### 3. 360°扫描：不阻塞的“转一圈”

- 状态 17 `VNAV_SCAN`：主循环每次调用 `Car_SpinRight(10)`，不调用阻塞的 `Car_SpinAngle`，所以空格/0始终响应。
- 起点 `g_nav.scan_start_odo = g_odo`，目标 `Car_SpinPulses(360)` 沿用原车实测标定（355°~364°）。
- 连续 3 个新鲜有效红块帧才命中；命中后 `Car_Stop()` 等约 550ms滑行，再判断红块还在不在：在→进 ALIGN(1) 靠近流程；不在→继续扫剩余角度。
- 里程达一圈或 18s 超时 → 状态 19 停车，不会无限搜索。

## 结果与验证

| 项目 | 结果 |
|---|---|
| STM32 固件构建 | Keil MDK ARMCC V5.06，**0 Error / 0 Warning**；`Code=15296 RO-data=380 RW-data=96 ZI-data=1920` |
| 仓库内固件源码独立复建 | 从本仓库 `firmware/MDK-ARM/L00_blink.uvprojx` 全量编译成功，HEX SHA-256 `873E5231…A261FF3` |
| K230 双识别实机 | 红块 + 夹爪 YOLO 同循环运行约 **10~11 帧/秒**（纯红块原版约 20 帧/秒）；连续日志 `red=1 claw=1~2` |
| 夹爪检测模型 | YOLOv8n 单类 `claw_tip`，69张/7连拍组；验证mAP50=1.000、测试mAP50=1.000；ONNX测试 mAP50=1.000、mAP50–95=0.548（小样本试验，不能等同于实机鲁棒性） |
| K230 实机阈值 | 实拍帧两触点分数约0.059/0.036（PyTorch复核），显示阈值调为0.03；仅显示，不进控制，可能误框金属反光 |
| 机械臂自动流程 | 状态10→11→12→14→15→16 已实车跑通；A/B/C同步转移与夹爪最后松开由固件执行顺序保证 |

> **测量口径说明**：K230 上运行的是 int8/uint8 量化 kmodel；PC 上 PyTorch/ONNX 的 mAP 只说明训练数据分布内的学习效果，不等同于实机所有光照姿态的准确率。实拍验证的是双识别能同时出框、通信闭环可用；精确成功率需要更大样本实验，仓库不夸大宣称量产级指标。

## 已知限制

- **视觉**：红块使用颜色阈值，强光/背景同色会干扰；夹爪 YOLO 训练集只有 7 组连拍，跨场景泛化未验证，当前只是显示/调试。
- **机械臂开环**：舵机无位置/电流反馈，“到位”和“最后松爪”依赖固定等待时序，没有力位混合闭环；改变机构或负载需重标动作时间。
- **标定易失**：抓取目标 `W/cx` 在 RAM 中，重启/重新下载后必须重标（这样可避免旧标定用到新摆放场景；后续可存 Flash）。
- **转角近似**：360°用里程计标定，实测有±5°左右打滑误差；并非绝对编码器。
- **上位机**：PowerShell WinForms 面向 Windows；串口枚举依靠 Windows 蓝牙 SPP 注册信息，硬编码本车蓝牙 MAC 作为 `*小车` 标记，换模块需改 `$script:CarMac` 或手动选 COM。

## 复现与二次开发入口

- **第一次跑**：严格按 [docs/REPRODUCE.md](docs/REPRODUCE.md)，先架空轮子确认方向，低速测试，手边能随时断电/按空格。
- **改参数**：只改 `firmware/Core/Inc/robot_config.h`；**不要**直接在控制函数里散写数字。
- **理解状态变量**：`firmware/Core/Inc/robot_state.h` 的 `VisionData`、`VisionRx`、`VisionNavState g_nav`。
- **读代码顺序**：`docs/CODE_WALKTHROUGH.md` 按“时钟→收帧→标定→靠近→抓取→放置→扫描”给出函数和行号。
- **硬件打板**：`hardware/gerber/四轴机械臂小车_Gerber.zip`（原样归档，SHA-256 `C612CBEB…33ABDA2`）；⚠️ **该版本电源模块接口位置有数厘米偏差、插不上，打板前必须先看同目录警示图和必读说明并修正**；贴片/BOM 和实物验证请以原始设计资料为准。
- **答辩/简历**：见 [docs/RESUME_AND_INTERVIEW.md](docs/RESUME_AND_INTERVIEW.md) 和 [docs/PROVENANCE.md](docs/PROVENANCE.md)，可直接改写成简历项目经历。

## 来源与许可声明（请先读）

- 本仓库的 **L09 视觉靠近状态机、L10 抓取/放置状态机、T 扫描、K230 双识别控制脚本、GUI 功能与文档整理**是本次项目工作；基础 Keil/CubeMX 模板、HAL 驱动、部分底层电机 PWM/PID 与舵机接口来自原有工程/课程基础。
- `references/senior_design/` 是从学长毕业设计代码中挑选的**学习参考片段**，**没有编译链接到本固件，不是本人的原创作品**；仅用于说明思路来源。详见 `docs/PROVENANCE.md`。
- STM32 HAL/CMSIS 版权与许可见各自源码头；Ultralytics YOLOv8 及第三方训练/转换工具遵循其原许可证。仓库不附统一许可证，请勿将第三方参考代码当作本人原创或无条件商用。
- 硬件 Gerber 由用户提供并原样归档；其设计来源/授权由原作者决定，本仓库不改写归属。

---

**How to describe this repo in one sentence (EN for resume):**  
*Built a K230–STM32F103 mecanum-wheel robot that performs closed-loop visual red-cube approach with a calibrated stopping size, automated multi-axis servo pick-and-place with a last-release gripper sequence, and non-blocking 360° search; designed the UART binary protocol, RTOS-free state machine and desktop HMI for calibration and debug.*
