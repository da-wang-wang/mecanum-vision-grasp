# K230 夹爪识别预览 v3（显式ST7701 800x480 + 分段诊断）
# -----------------------------------------------------------------------------
# 模型：/sdcard/claw_yolov8n_best.kmodel
# 只用于看金色夹爪触点识别，不向STM32发串口、不控制电机。
# 要控制小车时停止本脚本，改回 vision_approach_k230.py。
#
# v2在部分固件/板型上用 PipeLine(display_mode="auto")没有正常出图。
# v3改回你原来能出图的 ST7701 800x480 显式配置，并把每一步写到状态文件：
#   /sdcard/claw_preview_status.txt
# 若仍失败：在CanMV IDE按停止，然后把状态文件内容和IDE底部红字发回。
# -----------------------------------------------------------------------------

import os
import gc
import time

KMODEL_PATH = "/sdcard/claw_yolov8n_best.kmodel"
STATUS_PATH = "/sdcard/claw_preview_status.txt"
LABELS = ["claw_tip"]
MODEL_INPUT = [640, 640]
RGB888P_SIZE = [640, 360]
DISPLAY_SIZE = [800, 480]
CONF_THRESHOLD = 0.5
NMS_THRESHOLD = 0.45
MAX_BOXES = 10


def note(msg):
    print(msg)
    try:
        with open(STATUS_PATH, "a") as f:
            f.write("%s | %s\n" % (time.ticks_ms(), msg))
    except BaseException:
        pass


def write_status_first(msg):
    try:
        with open(STATUS_PATH, "w") as f:
            f.write(msg + "\n")
    except BaseException:
        pass


pl = None
yolo = None
write_status_first("claw preview v3 start")

try:
    note("STEP1 importing CanMV PipeLine/YOLO libraries")
    from libs.PipeLine import PipeLine
    from libs.Utils import *
    from libs.YOLO import YOLOv8
    note("STEP1 imports OK")

    # 显式使用之前你的拍照/红块脚本能正常出图的 ST7701 800x480。
    # 不再依赖 auto（auto在本机可能选错屏驱动，导致整个画面都没有）。
    note("STEP2 create PipeLine ST7701 800x480")
    pl = PipeLine(rgb888p_size=RGB888P_SIZE, display_mode="st7701",
                  display_size=DISPLAY_SIZE, osd_layer_num=1, debug_mode=0)
    pl.create()
    display_size = pl.get_display_size()
    note("STEP2 PipeLine OK, display_size=%s" % str(display_size))

    # 模型存在性检查放到显示初始化之后；这样即使缺模型，也便于区分是不是显示问题。
    try:
        os.stat(KMODEL_PATH)
        note("STEP3 kmodel found")
    except BaseException:
        note("STEP3 ERROR kmodel not found: %s" % KMODEL_PATH)
        raise OSError("kmodel missing")

    note("STEP4 create YOLOv8 detector")
    yolo = YOLOv8(task_type="detect", mode="video", kmodel_path=KMODEL_PATH,
                  labels=LABELS, rgb888p_size=RGB888P_SIZE,
                  model_input_size=MODEL_INPUT, display_size=display_size,
                  conf_thresh=CONF_THRESHOLD, nms_thresh=NMS_THRESHOLD,
                  max_boxes_num=MAX_BOXES, debug_mode=0)
    note("STEP4 YOLOv8 init OK")
    yolo.config_preprocess()
    note("STEP5 preprocess OK; entering live loop")

    last_note = time.ticks_ms()
    frame_i = 0
    while True:
        os.exitpoint()
        img = pl.get_frame()
        res = yolo.run(img)
        yolo.draw_result(res, pl.osd_img)
        pl.show_image()
        frame_i += 1

        now = time.ticks_ms()
        if time.ticks_diff(now, last_note) >= 1000:
            last_note = now
            try:
                # YOLOv8.run 返回 (boxes, class_ids, scores) 三个元素；
                # 实际检测框数要看 res[0] 的长度，不能 len(res)（那恒为3）。
                det_count = len(res[0]) if res else 0
                note("RUN frames=%d boxes=%d" % (frame_i, det_count))
            except BaseException:
                note("RUN frames=%d (result format unexpected)" % frame_i)
        gc.collect()

except BaseException as e:
    note("STOPPED: %s: %s" % (type(e).__name__, e))

finally:
    try:
        if yolo is not None:
            yolo.deinit()
    except BaseException:
        pass
    try:
        if pl is not None:
            pl.destroy()
    except BaseException:
        pass
    try:
        gc.collect()
    except BaseException:
        pass
