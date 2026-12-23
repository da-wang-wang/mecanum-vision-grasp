# K230 夹爪触点检测器 · 训练与部署记录

本目录记录夹爪 **金色圆形触点** 检测模型的可公开部分。原始拍摄照片不随仓库发布（隐私/体积原因）；运行时需要的最终 `kmodel` 在 `../models/`。脚本已做个人路径参数化；训练指标来自原始实验，路径整理后未重新训练。

## 1. 任务定义

- 模型：Ultralytics **YOLOv8n**，检测任务，输入640×640，输出单类 `claw_tip`。
- 标注对象：左右夹爪指尖上的**两个金色圆形金属触点**（每图通常2个），作为夹爪位置/可见性的代理特征；不是检测整个机械臂轮廓。
- 为什么不用颜色阈值：现场背景、金属反光、不同角度使颜色不稳；数据标注后训练小模型更有区分力（但小样本，见局限）。

## 2. 数据核对与划分

- 原始提供69张800×480照片与YOLO标注；标注原类别号实际含义与口头描述曾相反：原0=金色触点（保留并映射为0 `claw_tip`），原1=红块（本任务丢弃）。另丢弃1个退化框（w≈0.000988,h=0），最终**138个有效触点框**。
- 7个连拍组按组划分，避免相近帧泄漏：set_02~06训练（49图）、set_07验证（10图/20框）、set_08测试（10图/20框）；set_02_06一帧在原始传输中丢失，所以是69而非70。
- 标注、图片、数据划分准备脚本：`prepare_dataset.py`。公开版不含私有路径，运行时设置环境变量：

```powershell
$env:CLAW_LABEL_ZIP  = 'path/to/exported_yolo_labels.zip'
$env:CLAW_RAW_IMAGES = 'path/to/matching_jpg_folder'
python prepare_dataset.py   # 生成 dataset/images, labels/train|val|test
```

图片名与标签 zip 内同名 `.txt` 对应。`claw.yaml` 指向相对 `./dataset`。如果环境/版本不同，按 Ultralytics 标准目录调整。

## 3. 训练配置

- Ultralytics 8.4.251，torch 2.16.0 CPU，torchvision 0.29.2，Python3.12。
- 从本地COCO预训练 `yolov8n.pt` 权重初始化（未放仓库，需自行下载同版本），`imgsz=640`，`epochs=80`，`patience=20`，`batch=16`，`device=cpu`，`workers=4`，`cache=ram`，`seed=42`，`deterministic=True`，优化器auto。CPU约15.3分钟，最佳权重出现在第67轮。
- 训练入口：`train_claw.py`（将`yolov8n.pt`置于本目录；输出 `runs/yolov8n_claw/weights/best.pt`）。

## 4. 指标

| 评估对象 | Precision | Recall | mAP@0.50 | mAP@0.50:0.95 |
|---|---:|---:|---:|---:|
| 验证集 set_07（训练中选模） | 0.9968 | 1.000 | 1.000 | 0.601 |
| 测试集 set_08（未参与训练/选模，PyTorch） | 0.9964 | 1.000 | 1.000 | 0.522 |
| ONNX Runtime复测测试集 | 0.996 | 1.000 | 1.000 | 0.548 |

> Precision/Recall来自`metrics.json`的`evaluation.val/test`；mAP@0.5:0.95在ONNX复测时为0.548（原始训练报告记录）。在测试集用自定义一对一IoU≥0.5匹配、置信度0.5时报告为20/20 TP、0 FP、0 FN；阈值降到0.25时其他金属螺钉会产生6个误框。`metrics.json`已脱敏本地路径，可自行核对。

**结论只在69张/同一场景7连拍数据的分布内成立，不能宣称跨光照、背景、姿态可靠。**

## 5. 实验/实机观察（重要）

- 训练出的 `claw_yolov8n_best.pt` / ONNX 在PC测试图上很好，但直接用K230实际RGB565视频帧复核，两只触点置信度只有约 **0.059 / 0.036**（PyTorch复核）。这可能来自视频域/光照/分辨率/曝光差异，而非仅是量化问题。
- 因此在K230最终运行脚本里显示阈值目前设为 **0.03**；实机约10~11fps同循环运行时可看到1~2个`claw_tip`框，可能把其它金属反光当爪；**此结果只用于显示/调试，不参与STM32夹取/夹稳判定**。若要用它做控制反馈，需要更多现场数据、提升分数和连续帧稳定判据。
- 曾尝试把权重/激活都由int16量化（claw_int16约12.8MB），K230上出现极慢/卡顿，不采用；默认部署是`claw_yolov8n_best.kmodel`（3,812,592 bytes, uint8 PTQ)。二进制权重`pt/onnx`因包含本地训练路径元数据且非运行必需，不放在公开仓库；若复训会由脚本重新生成。

## 6. ONNX导出与K230 kmodel转换

- 已产物：`../models/claw_yolov8n_best.kmodel`，SHA-256 `687DC95F18342CF950315EC13EDB466C8D6666A06ED327BBC50A3595213A47F8`。
- 转换：nncase 2.11便携工具YOLOv8 detect的`to_kmodel.py`（本目录保留为`convert_yolov8_k230.py`），target=k230，输入640×640 RGB，uint8 PTQ NoClip，校准用训练集若干张图片（原实验49张复制目录，取前20张作PTQ样本）。脚本依赖 nncase/onnx/onnxsim/Pillow/numpy等；需按便携转换器README设置环境。
- `kmodel`直接复制到K230 `/sdcard/claw_yolov8n_best.kmodel`。K230脚本用 `libs.YOLO.YOLOv8` 封装加载。

## 7. 可公开文件

| 文件 | 说明 |
|---|---|
| `train_claw.py` | 80轮CPU训练入口（需`yolov8n.pt`） |
| `evaluate_claw.py` | 测试集评估/画预测对照（公开版权重路径指向本目录best.pt，字体可用环境变量`CLAW_FONT`替换；原实验路径版本不同，逻辑未变） |
| `prepare_dataset.py` | YOLO标签到单类claw_tip数据集的整理与分组（公开版用环境变量传私有数据） |
| `convert_yolov8_k230.py` | 便携nncase YOLOv8 detect转换脚本副本 |
| `claw.yaml` | 单类数据配置（相对`./dataset`） |
| `metrics.json` | 原始评估指标数字；权重/路径字符串已替换为`<local-training-path-redacted>` |
| `../models/claw_yolov8n_best.kmodel` | 可直接部署模型 |
| `../../docs/images/claw_tip_gt_pred.jpg` | 一张远离训练的set_08测试帧：人工GT橙/黄、预测青框及分数 |

原始标签zip、69张原始照片、PyTorch/ONNX权重、训练日志/runs、转换器便携运行时均未公开；如需完整复训请自备数据并遵守Ultralytics许可。
