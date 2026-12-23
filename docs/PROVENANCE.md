# 来源、原创边界与第三方说明

> 这个文件是给招聘方/老师看的“诚实说明书”。仓库里既有本次实现，也有既有工程模板、第三方库和学长参考。**不要把参考代码写成自己的原创**，面试时能清楚区分反而加分。

## 1. 项目所有者与协作方式

- GitHub维护者/项目所有者：`da-wang-wang`（仓库提交使用的GitHub账号）。
- 项目所有者提供了硬件、接线、实车实验数据、目标姿势/参数决策与测试反馈，并完成了实物验证。
- 在开发过程中使用了AI编程助手辅助实现代码、排查编译/通信问题和整理文档；具体代码、参数和结论以本仓库实际文件与提交为准。简历/答辩中应按实际情况说明个人职责，不把参考代码或第三方库声称为从零手写。

## 2. 本次仓库可归属为本项目新增/改造的职责

| 模块 | 本次主要工作 | 证据/入口 |
|---|---|---|
| L09视觉靠近 | 标定`v`、状态号设计、中位数滤波、先直行到78%近区、单帧小脉冲对中、300ms滑行等待、提前停车/停稳复核、偏小递减补近、偏近小步倒车、200ms/45s安全保护 | `firmware/Core/Src/main.c`的`Vision_Nav*`/`VisionNav_Charge`，`robot_config.h`，`robot_state.h` |
| L10机械臂动作 | 开爪抓取姿势、D1850夹紧、C1800抬起、非阻塞`g_tick`时序；最终 **A2480/B1330/C2500同周期同时转移，D保持1850；3s后最后单独D1500** | `VisionNav_BeginGrasp`/`VisionNav_ServiceGrasp`，`L10_*`参数 |
| T/S 360°扫描 | 非阻塞主循环慢转、`g_odo`目标`Car_SpinPulses(360)`、连续3帧确认、发现停车等550ms、滑出继续剩余角度、18s超时 | `VisionNav_ServiceScan`、`VisionNav_BeginScan`、`MOVE.c::Car_SpinPulses` |
| 通信整合 | K230→STM32 14字节v2视觉协议和校验/心跳；STM32蓝牙单字节命令+7字节绝对脉宽帧；ASCII遥测`T/U/V/S/N` | `main.c::Vision_Feed`、`BtServo_Feed`、`HAL_UART_RxCpltCallback`；上位机serial部分 |
| K230双识别控制 | 三路摄像头通道、红色LAB检测、同屏OSD、YOLOv8n夹爪触点推理、双识别同循环、14字节串口发送 | `k230/vision_approach_k230.py` |
| 夹爪触点模型 | 从已有图片/标签核对并修正类别（原标签0其实是金色触点，原1是红块）；构建69图单类数据集、YOLOv8n训练/评估/ONNX导出、K230 kmodel转换与实机部署 | `k230/training/`、`k230/models/claw_yolov8n_best.kmodel`、`docs/images/claw_tip_gt_pred.jpg` |
| 上位机 | 串口连接/遥测解析、手动底盘与舵机、标定、自动/扫描按钮、状态/错误显示、安全联锁 | `host/上位机_图形版.ps1` |
| 文档/复现 | 结构整理、中文教学注释、参数/状态分层、构建/实机步骤、已知限制 | `README.md`, `docs/` |

## 3. 既有工程/课程基础（不是本次从零写的）

以下内容在本项目开发前已存在于原有STM32工程/课程资料中，本次在其上修改/集成/调试，不应表述为完全原创：

- STM32CubeMX/HAL初始化代码：`firmware/Core/Src/gpio.c, tim.c, usart.c, stm32f1xx_*`等的CubeMX生成框架；ST HAL/CMSIS驱动。
- 四轮电机速度闭环/编码器读取基础：`firmware/BSP/motor.c`的核心速度环与PWM/方向输出；`MDK-ARM/MOVE.c`中原有的`Car_Forward/Back/Spin...`、`Car_MM`、`Car_SpinAngle`等基础运动函数。
- 舵机驱动的基础框架：`firmware/BSP/servo.c`。本次工作包括修复/确认TIM3 50Hz周期、整理范围与限幅、增加教学注释，以及由状态机调用它。
- 本次新增了 `Car_Mix()`（三轴叠加、供视觉靠近）和 `Car_SpinPulses()`（非阻塞扫描复用角度里程标定），不能把原有整套底盘运动都说成新增。
- 上位机PowerShell工程在本项目过程中迭代；本次新增了视觉/抓取/扫描按钮、状态解析与安全联锁的一部分。脚本内的自动COM识别沿用已有Windows蓝牙SPP思路。
- 原硬件Gerber由项目所有者提供；具体底板设计者/授权以原资料为准。

## 4. 学长资料（`references/senior_design/`）

来源：项目所有者提供的 `肖浩文毕业设计` 目录中的 `代码/car` 源码，仓库中选摘并转成UTF-8的8个文件：

- `arm.c/.h`：舵机轴A/B/C/D、TIM3通道和软限幅思路；
- `transport.c/.h`：抓取、抬起、分左右翼多段放置的动作顺序参考；
- `theuart.c`：视觉/串口接收解析思路；
- `move.c/.h`、`main.c`：学长原始麦轮/主循环整体结构阅读参考。

使用边界：

- 这些文件只作**学习参考**，放在`references/`，**不参与CMake/Keil编译链接**，也不包含在本仓库的固件源码声明中。
- 最终固件没有调用`arm_action`、`grab`、`put`等学长函数；它使用自己的`Servo_SetPulse`、`VisionNav_ServiceGrasp`和本车实测标定值（A2480/B1330/C2500/D1500等），没有照搬学长的翼位脉宽/延时或阻塞`HAL_Delay`动作。
- 学长的右翼/左翼多段放置方案是早期阅读参考；最终用户要求的是直接同时A/B/C到2480/1330/2500、夹爪最后松。不能把学长原创的`transport.c`等说成本人作品。
- `references/senior_design/` 的原作者权利归原作者/其毕业设计资料所有；未附可再分发许可证，公开仓库仅作署名引用/学习交流，如需复用请自行取得原作者许可。

## 5. 第三方组件与模型

| 组件 | 用途 | 许可/注意 |
|---|---|---|
| ST STM32F1 HAL / CMSIS | 寄存器/PWM/串口/USB等底层库 | 保留原源码头版权，遵循ST许可 |
| Ultralytics YOLOv8n | 夹爪触点检测模型预训练/训练框架 | Ultralytics AGPL-3.0等原许可；本仓库只放训练脚本和生成模型，须遵守原项目许可 |
| nncase 2.11 / YOLO-KModel-Converter | ONNX→K230 kmodel转换 | 使用便携工具运行，本仓库只保留生成的kmodel，不重分发转换器 |
| CanMV K230 固件 `libs.YOLO`等 | K230端推理/显示 | 来自板端固件环境，未复制库源代码入仓库 |
| PowerShell / WinForms | PC HMI | Windows系统组件 |

## 6. 隐私与安全处理记录

- 未上传原始69张训练照片（含实验环境），只放两张说明用图片（模型预测GT对照图与K230实拍场景，均无EXIF）。
- 训练权重`.pt/.onnx`原始文件内嵌了本地用户路径元数据，公开仓库**未收录**它们，只保留运行时`kmodel`与训练/转换脚本。若需要复训，请按脚本重新生成自己的权重。
- `prepare_dataset.py`等已去掉个人绝对路径，改为环境变量`CLAW_LABEL_ZIP`,`CLAW_RAW_IMAGES`；这些是为公开仓库做的路径参数化改动，未改变算法逻辑。
- `metrics.json`中本地绝对权重路径已替换为`<local-training-path-redacted>`；指标数字未改。
- 上位机脚本保留了本车蓝牙MAC `98DA50033607` 用作自动识别COM口，这是设备地址不是账号密码；如介意可改成环境变量/留空手动选口。仓库中不包含Wi-Fi密码、GitHub令牌、串口日志全文或私人API Key。
- 提交者Git身份使用GitHub noreply邮箱；原始日志、备份、`.venv`、工具运行时未入Git。

## 7. 简历/答辩的诚信建议

- 可以写：“负责/参与基于K230与STM32的麦轮视觉抓取小车开发，设计视觉闭环状态机、通信协议、自动抓取放置及360°扫描；完成Keil与K230端集成调试。”如果被问细节，要能讲清自己调试和决策的部分。
- **不要写**：“从零手写全部STM32 HAL/电机PID/学长算法/YOLOv8框架”；这些是模板、库或参考。
- 如果课程/竞赛要求独立完成，请按学校规定如实说明AI助手参与程度；本仓库的归属说明可作为参考。
