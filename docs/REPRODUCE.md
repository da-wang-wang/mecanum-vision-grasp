# 复现手册

> 目标：从本仓库源码复现“红块视觉靠近 → 自动抓取 → 同步转移 → 最后松爪 → 360°扫描”的实车功能。第一次实车验证请按本文顺序，不要直接满速跑全流程。

> [!CAUTION]
> **打板/硬件复现警告：随附的旧Gerber版本电源模块位置有数厘米偏差，电源模块插不上，不能直接投板当可用板。** 请先阅读 [Gerber目录的警示图与必读说明](../hardware/gerber/打板前必读_电源模块位置偏差.md)，按实物模块核对并修正封装/位置后再打板。

## 1. 材料与工具

- 硬件：STM32F103VET6 控制板、K230 开发板（本项目实机为 `k230_canmv_lckfb`，GC2093摄像头+ST7701 800×480屏）、四轮麦克纳姆轮底盘、4路舵机机械臂+夹爪、蓝牙SPP透传模块、独立供电。
- 软件：Keil MDK + ARMCC V5.06；CanMV IDE K230 / 对应固件（带`libs.YOLO.YOLOv8`、`libs.PipeLine`等）；Windows PowerShell 5.1（上位机）。
- 仓库固件已验证的编译器版本：`V5.06 update 5 (build 528)`。
- 训练环境（可选）：Python 3.12 + ultralytics 8.4.251 / torch 2.16.0+cpu / onnx 1.24.0 / onnxruntime 1.32.0；K230模型转换用nncase 2.11便携转换器。

## 2. 接线（断电操作）

### 2.1 K230视觉线（USART1）

| K230 40Pin | K230端 | STM32端 | 方向 |
|---|---|---|---|
| 脚11 | GPIO5 / UART2_TX | PA10 / USART1_RX | K230→STM32 必需 |
| 脚13 | GPIO6 / UART2_RX | PA9 / USART1_TX | STM32→K230，可选 |
| GND | GND | GND | 必须共地 |

- K230用独立充电宝 Type-C 5V供电。**不要把K230的5V/3.3V接到STM32**。
- 两边均115200、8位数据、无校验、1位停止位。
- 不要与蓝牙的USART2（PD5/PD6）混接。

### 2.2 蓝牙上位机线（USART2）

- 蓝牙模块 RXD ← STM32 PD5（USART2_TX）；模块 TXD → STM32 PD6（USART2_RX）；GND共地。
- 使用经典蓝牙SPP串口透传（工程按HC-05类模块），不是BLE GATT。先与电脑配对，系统生成虚拟COM口。本车示例 `COM11`；不同电脑COM号不同，以设备管理器/上位机扫描到的带`*小车蓝牙`标记为准。
- 上位机脚本第37行有示例 `$script:CarMac='98DA50033607'`；换蓝牙模块时改成你的模块地址，或忽略`*`标记手动选COM。
- 舵机、电机电源按硬件设计独立供电并与控制板共地；舵机电源不足会导致复位/抖动，电源地线必须可靠。**上电前架空轮子、清空机械臂周围障碍、手能立即断电。**

## 3. K230部署与运行

1. 把 `k230/vision_approach_k230.py` 复制到K230可访问的路径，例如 `/sdcard/vision_approach_k230.py`。
2. 把 `k230/models/claw_yolov8n_best.kmodel` 复制到 **`/sdcard/claw_yolov8n_best.kmodel`**（脚本中的`KMODEL_PATH`写死此路径）。
3. 在CanMV IDE打开运行 `vision_approach_k230.py`。脚本使用 `libs.YOLO.YOLOv8` 等板端库；若固件版本没有该库或API不同，请先升级到带YOLO封装的CanMV版本或自行适配。
4. 正常现象：
   - 屏上：摄像头实时画面 + 红块位置红框/绿十字 + 夹爪金触点YOLO框（标签`claw_tip`）；
   - IDE输出类似：`DUAL1 READY: red threshold + claw YOLOv8, 115200 TX GPIO5`；
   - 周期日志：`DUAL_RUN loops=... sends=... red=1 claw=1`、`V2_RED seq=...`或`V2_NO_RED heartbeat`。
   - 红块检测仅使用帧的 `found,cx,cy,w,h,pixels`；夹爪YOLO框不进串口。双识别同循环约10~11fps，STM32视觉超时200ms允许。
5. 如果只想跑原始红块20fps版，可编辑/运行 `k230/vision_approach_red_only_k230.py` 并自行核对UART及坐标算法；默认推荐双识别最终版。

> 常见K230问题：缺kmodel→打印`ERROR: kmodel not found`且无图像；模型路径/文件名写错；CanMV库`LAYER_VIDEO1`/`PipeLine`兼容性（最终脚本已显式用`ST7701`和`LAYER_VIDEO1`，适配本机`k230_canmv_lckfb`）。如果用了别的固件，应据其API调整而不是假设相同。

## 4. STM32编译与下载

### 用Keil MDK GUI

1. 打开 `firmware/MDK-ARM/L00_blink.uvprojx`。工程左侧可见 `Core/Inc/robot_config.h`、`robot_state.h`、`BSP/servo.h`等。
2. 选择 target `L00_blink`，ARMCC V5；按F7编译。仓库验证结果：

```text
0 Error(s), 0 Warning(s)
Program Size: Code=15296 RO-data=380 RW-data=96 ZI-data=1920
```

3. F8下载，或直接烧 `firmware/releases/L00_blink.hex`。下载后建议手动按一次板子RST让从复位向量重新启动。
4. **每次RST/重烧后 `g_nav.has_target=0`（标定值在RAM）**，要用上位机重新`v`标定。

### 命令行（本机安装路径示例）

```powershell
$uv   = 'D:\keil_c51\UV4\UV4.exe'
$proj = '.\firmware\MDK-ARM\L00_blink.uvprojx'
Start-Process -FilePath $uv -ArgumentList @('-b',$proj,'-j0','-o','build.log') -Wait
# 有调试器在线时下载：
Start-Process -FilePath $uv -ArgumentList @('-f',$proj,'-j0','-o','flash.log') -Wait
```

`-f`需要实际调试器/目标板在线；若日志出现`Target DLL has been cancelled`，检查目标板供电、SWD/无线调试器连接，不能把失败当成功。仓库不包含调试器驱动或许可证。

## 5. 上位机运行

- 双击 `host/上位机_图形版.bat`，或在PowerShell执行：

```powershell
powershell -NoProfile -STA -ExecutionPolicy Bypass -File .\host\上位机_图形版.ps1
```

- 选择带`* 小车蓝牙`的COM口→连接。连接后先等右侧有效回传（`T/U/V/S/N`）。没有有效回传时界面拒绝发动作。
- 可用 `-SelfTest` 做无硬件离线自测：PowerShell `-File .\host\上位机_图形版.ps1 -SelfTest`，原工程验证输出`actions=23 keys=28 controls=18 maxSpeed=70 speedStep=5 armStepUs=20`。
- 手动机动车速档`U`默认25，`+/-`每次±5（25~70）。注意自动靠近内部速度是单独的`VA_FAR_SPEED=12/VA_NEAR_SPEED=7`脉冲/10ms，不受手动`g_bt_speed`影响。

## 6. 首次实车测试顺序（重要）

### 6.1 架空确认转向符号

1. 把四轮架空（电机仍能自由转），红块放在车前方可见处。
2. 连接上位机确认`V=1 C=2 X=… Y=… W=… H=…`并在刷新；用手遮住红块应很快变`V=0`且W/H清零。
3. 先点`②仅靠近(V)`或按键盘命令发`V`（也强烈建议先不装夹爪/物块，确保车不碰东西）。观察：红块在画面右侧（X>TX）时，默认`VA_TURN_SIGN=1`应让小车向右转，使红块往画面中间走；若实车反向，停止后把`firmware/Core/Inc/robot_config.h`的`VA_TURN_SIGN`从1改为−1，重新编译下载。**此步骤不确认就上地可能越转越偏。**
4. 若转向脉冲太小转不动，检查机械/电池；可先调`VA_TURN_MIN/MAX`，不要一次改很大（连续大会重新引入摆动）。

### 6.2 标定抓取位

1. 红块放稳；手动态把小车摆到**机械臂确实能抓到红块**的位置（抓取位也是待会儿自动停车的目标位置）。
2. 按空格/发`0`停稳→等约1秒让300ms滑行完全结束。
3. 点`① 记录抓取位(v)`（或发小写`v`）。状态应显示`目标已记录`，`TW≈当前W`、`TX≈当前cx`，`C=1,E=0`。
   - 若`E=1`：车未完全停稳/仍在滑行，再等重试。
   - `E=2`：有效红块样本不足/无新鲜视觉帧，检查`V=1`和镜头。
   - `E=3`：W异常小/大或cx无效，检查红块和阈值。
4. 把车手动退到远处、让红块重新完整可见，但**不要RST**，否则标定丢失。

### 6.3 先试③/④再试⑤

- `④一键靠近抓取(H)`：先只验证靠近到位状态`N=4`；首次建议先用`②仅靠近(V)`，到达4后再人工决定是否`③仅抓取(G)`。
- 自动靠近状态：`1对中→2靠近→3复核→4到位`；异常5/6/7/8见状态表。`0`随时停车退出。
- `③/④`会驱动机械臂，第一次必须确认：
  - A/B/C范围500~2500、D900~1900安全；舵机独立供电够；
  - 抓取姿势`A1500/B900/C2010/D1500`实车能对准、D1850能夹住红块、C1800能把红块抬起；
  - 放置姿势`A2480/B1330/C2500`不会撞桌/机构；D只在ABC同步等3秒后才变1500松开；
  - 若夹不牢/抬起不够/放下前就掉，检查机械装配/供电后调`robot_config.h`的`L10_*`参数并重新测试。这些时间/脉宽为开环标定值，不是传感器反馈。
- `⑤扫描抓取(T)`：红块不保证在正前方时用。车先原地慢右转；状态17扫描→连续3帧有效红块→Car_Stop→18确认约550ms→若仍可见进入1对中→后续全自动。一圈（`Car_SpinPulses(360)`里程）或18s未找到→19停车。
  - 初测请留够周围半径≥0.6~1m（据车体尺寸/线缆调整）避免扫到障碍/缠线；
  - 若轮子打滑导致360°标定误差，调`MOVE.c::Car_SpinPulses`的K_SPIN或检查地面。

## 7. 故障排查

| 现象 | 检查 |
|---|---|
| 上位机能看到串口但无`T/U/V/S/N` | 是否正确COM、STM32是否RST/固件是否对应；蓝牙是否配对；115200 8N1；是否假连接；USB/供电 |
| 没有`V=1`但有`T/U/S` | K230未运行/双脚本没跑；K230 TX GPIO5→STM32 PA10接错；未共地；K230 UART2引脚不是GPIO5/6；运行的是旧协议脚本 |
| K230屏幕黑/无YOLO框 | 检查`/sdcard/claw_yolov8n_best.kmodel`是否存在、CanMV固件是否有`libs.YOLO`；早期PipeLine版本兼容问题可参考`k230/tools/vision_claw_preview_k230.py`的显式ST7701/LAYER_VIDEO1配置；夹爪分数低是实拍现象，当前阈值0.03仅显示 |
| 发`v`返回E=1/2/3/4 | E1停稳/滑行未完；E2没新鲜红块；E3目标异常；E4未标定需先v；详见状态码 |
| 靠近一直左右摆 | 确认`robot_config.h`是脉冲版参数（`ALIGN_PULSE_FRAMES=1`、turn3~4、行进中turn0）；检查`VA_TURN_SIGN`正确；不要恢复旧连续比例转向 |
| N=5太近 | 目标前提前量不足或速度过快；可增大`VA_STOP_AHEAD_PX`（如10→12~15）再编译；或手动退车后重试，或重标目标 |
| N=8偏小/停不稳 | 减小`VA_STOP_AHEAD_PX`或检查地面摩擦/轮子打滑；重试次数用尽可手动微调后重新`v` |
| N=6丢目标 | 红块光照/遮挡/超出视野，或K230双识别帧率不足；检查K230日志`sends`实际帧率；保持>5fps才不触发200ms |
| 机械臂抓空/夹不牢 | `D1850`夹紧是否适配你的指尖；`C1800`抬起是否够；等待是否足够；舵机供电是否塌电压；这些均需实车微调 |
| 一键抓取后ABC动了但物块早掉 | 必须**最后单独**D=1500；检查没有把`L10_RELEASE_D`和其他三轴同周期发；检查`L10_PLACE_TICKS`够不够长 |
| 发`T`不转/只原地立即停 | 是否未标定→先`v`；电机/电池/轮子是否卡；是否状态19；是否K230无心跳导致 |
| 编译\找不到 robot_config.h | 确认在`firmware/Core/Inc`且工程已包含；打开的是仓库里`firmware/MDK-ARM/L00_blink.uvprojx`不是旧工程 |

## 8. 模型训练/转换（可选）

见 `k230/training/README.md`。仓库不保存原始拍摄照片以保护隐私；若需重训，请自行采集/标注或使用自己的YOLO标签zip+同名JPG，通过环境变量传给公开版`prepare_dataset.py`。预训练好的 `k230/models/claw_yolov8n_best.kmodel` 已可直接复现识别。

## 9. 可复现验证清单

- [ ] K230屏幕：红块框/绿十字 + 夹爪框；IDE日志有`DUAL_RUN ... red=1`。
- [ ] 上位机：连接后右侧`T/U/V/S/N`刷新；遮红块`V=0`。
- [ ] 架空：V靠近方向正确；`g_tick`节拍/遥测刷新。
- [ ] 抓取位标定：目标已记录，TW/TX与W/cx一致。
- [ ] 仅靠近：到状态4停止，位置重复性满足抓取。
- [ ] 仅抓取+放置：能夹住、抬起；ABC同步到2480/1330/2500，D最后才1500，物块不掉。
- [ ] 扫描：T能找侧方红块；无红块时一圈/18s状态19停；0任何时刻能停。
