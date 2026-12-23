# K230 双识别控制脚本：红块颜色检测 + 夹爪YOLOv8，同一画面、同一循环
# -----------------------------------------------------------------------------
# 红块：LAB颜色阈值，与原 vision_approach_k230.py 完全相同，并继续通过
#       UART2(40Pin pin11/GPIO5, 115200)给STM32发原来的14字节v2帧。
# 夹爪：YOLOv8n单类 claw_tip，kmodel=/sdcard/claw_yolov8n_best.kmodel，640x640。
# 屏幕：ST7701 800x480。红块=红框+绿十字；夹爪=YOLO自己的框和claw_tip标签。
#
# 三路摄像头通道：
#   chn0 YUV420SP 800x480 -> 屏幕实时背景（绑定LAYER_VIDEO1，本机没有VIDEO0）
#   chn1 RGB565   800x480 -> 红块 find_blobs；坐标与原来标定的W/cx完全一致
#   chn2 RGBP888  640x360 -> YOLO输入
# 注意：为了保持原红块标定不变，chn1必须保持800x480，不要改成640x360。
# 夹爪检测只显示/打印，不参与STM32控制；控制帧仍只含红块。
# -----------------------------------------------------------------------------

import os
import time
import gc
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA
from libs.YOLO import YOLOv8
import image

# 原红块参数（不要动）
RED = (0, 60, 20, 127, -30, 60)
MIN_PIXELS = 800
SEND_INTERVAL_MS = 50
WIDTH, HEIGHT = 800, 480

# 夹爪检测参数
KMODEL_PATH = "/sdcard/claw_yolov8n_best.kmodel"
CLAW_LABELS = ["claw_tip"]
MODEL_INPUT = [640, 640]
AI_SIZE = [640, 360]
# 预览阈值：K230实拍帧经原PyTorch复核，两只金色触点分数约0.059/0.036，
# 所以0.5和0.25在这台相机当前画面/光线下基本看不到框；降到0.03可收进两个。
# 代价是别的金属反光/螺丝可能也被当claw_tip。此值仅供显示，不参与STM32控制。
CONF_THRESHOLD = 0.03
NMS_THRESHOLD = 0.45
MAX_BOXES = 10
STATUS_PATH = "/sdcard/vision_dual_status.txt"

sensor = None
uart = None
yolo = None
osd_img = None
seq = 0


def note(msg):
    print(msg)
    try:
        with open(STATUS_PATH, "a") as f:
            f.write("%s | %s\n" % (time.ticks_ms(), msg))
    except BaseException:
        pass


def send_frame(found, cx, cy, w, h, pix, seq_value):
    # 与STM32 Vision_Feed 完全一致的14字节v2帧：AB|found|16位小端cx/cy/w/h/pix|seq|chk
    pix_tx = 65535 if pix > 65535 else int(pix)
    buf = bytes([
        0xAB, 1 if found else 0,
        cx & 0xFF, (cx >> 8) & 0xFF,
        cy & 0xFF, (cy >> 8) & 0xFF,
        w & 0xFF, (w >> 8) & 0xFF,
        h & 0xFF, (h >> 8) & 0xFF,
        pix_tx & 0xFF, (pix_tx >> 8) & 0xFF,
        seq_value & 0xFF,
    ])
    uart.write(buf + bytes([sum(buf) & 0xFF]))


try:
    try:
        with open(STATUS_PATH, "w") as f:
            f.write("K230 vision_dual start\n")
    except BaseException:
        pass

    note("DUAL1 init sensor channels 0/1/2")
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)
    sensor.set_framesize(width=AI_SIZE[0], height=AI_SIZE[1], chn=CAM_CHN_ID_2)
    sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)

    # 与原来能正常出图的脚本一致，显式使用ST7701 800x480。
    Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, osd_num=1, to_ide=True)
    osd_img = image.Image(WIDTH, HEIGHT, image.ARGB8888)
    sensor_bind_info = sensor.bind_info(x=0, y=0, chn=CAM_CHN_ID_0)
    # 本机固件的图层常量是 LAYER_VIDEO1/2/3（没有VIDEO0）；官方示例chn0也用VIDEO1。
    Display.bind_layer(**sensor_bind_info, layer=Display.LAYER_VIDEO1)
    sensor.run()
    note("DUAL1 sensor/display OK")

    # UART2与原来相同：pin11/TX=GPIO5 -> STM32 PA10，115200 8N1。
    fpioa = FPIOA()
    fpioa.set_function(5, FPIOA.UART2_TXD)
    fpioa.set_function(6, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
    note("DUAL1 UART OK")

    # YOLO在640x360的chn2上推理；显示目标尺寸800x480由wrapper负责映射。
    yolo = YOLOv8(task_type="detect", mode="video", kmodel_path=KMODEL_PATH,
                  labels=CLAW_LABELS, rgb888p_size=AI_SIZE,
                  model_input_size=MODEL_INPUT, display_size=[WIDTH, HEIGHT],
                  conf_thresh=CONF_THRESHOLD, nms_thresh=NMS_THRESHOLD,
                  max_boxes_num=MAX_BOXES, debug_mode=0)
    yolo.config_preprocess()
    note("DUAL1 READY: red threshold + claw YOLOv8, 115200 TX GPIO5")

    last_send = time.ticks_ms()
    last_print = last_send
    loop_count = 0
    send_count = 0

    while True:
        os.exitpoint()
        loop_count += 1

        # 1) YOLO夹爪：取chn2的CHW uint8数组推理，再画到OSD层。
        ai_frame = sensor.snapshot(chn=CAM_CHN_ID_2).to_numpy_ref()
        claw_res = yolo.run(ai_frame)
        yolo.draw_result(claw_res, osd_img)
        claw_count = len(claw_res[0]) if claw_res else 0

        # 2) 红块：取chn1的RGB565整帧做原LAB阈值检测，并画到同一个OSD。
        color_img = sensor.snapshot(chn=CAM_CHN_ID_1)
        blobs = color_img.find_blobs([RED], area_threshold=MIN_PIXELS,
                                      pixels_threshold=MIN_PIXELS, merge=True)
        found = False
        cx = cy = w = h = pix = 0
        if blobs:
            b = max(blobs, key=lambda z: z.pixels())
            cx = int(b.cx()); cy = int(b.cy()); w = int(b.w()); h = int(b.h())
            pix = int(b.pixels()); found = True
            try:
                osd_img.draw_rectangle(b.rect(), color=(255, 0, 0), thickness=3)
                osd_img.draw_cross(cx, cy, color=(0, 255, 0), size=12)
            except BaseException:
                pass

        # 3) 显示合成后的OSD：底层是摄像头画面，上面同时有红块和夹爪框。
        Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)

        # 4) 给STM32发帧：只看红块，协议/v2字段/时间间隔与原脚本相同。
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS:
            last_send = now
            send_frame(found, cx, cy, w, h, pix, seq)
            seq = (seq + 1) & 0xFF
            send_count += 1
            if time.ticks_diff(now, last_print) >= 1000:
                last_print = now
                note("DUAL_RUN loops=%d sends=%d red=%d claw=%d W=%d cx=%d" %
                     (loop_count, send_count, 1 if found else 0, claw_count, w, cx))
        gc.collect()

except BaseException as e:
    note("VISION_DUAL_STOPPED: %s: %s" % (type(e).__name__, e))
finally:
    try:
        if yolo is not None:
            yolo.deinit()
    except BaseException:
        pass
    try:
        if sensor is not None:
            sensor.stop()
    except BaseException:
        pass
    try:
        Display.deinit()
    except BaseException:
        pass
    try:
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()
    except BaseException:
        pass
