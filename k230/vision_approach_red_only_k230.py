# K230 红块视觉靠近 · 发送端 v2（配套 STM32 视觉靠近状态机）
# -----------------------------------------------------------------------------
# 接线（40Pin排针）：
#   K230 pin11 GPIO5 UART2_TX -> STM32 PA10 USART1_RX
#   K230 pin13 GPIO6 UART2_RX <- STM32 PA9  USART1_TX（可选）
#   K230 GND -> STM32 GND
#   K230 用充电宝独立5V；不要把5V/3V3接到STM32。
#
# 帧格式（14字节，除头外全部小端）：
#   AB | found(0/1) | cxL cxH | cyL cyH | wL wH | hL hH | pixL pixH | seq | chk
#   chk = (buf[0]+...+buf[12]) & 0xFF
#   没有红块时也每50ms发 found=0 的心跳帧，让STM32知道视觉还活着。
#   w/h/pix都是16位完整值，不再被255截断；pix超过65535时饱和为65535。
#
# 本脚本只发视觉数据，不直接驱动任何电机。
# STM32蓝牙单字符：小写 v 记录抓取位目标，大写 V 开始靠近，0 急停。
# -----------------------------------------------------------------------------

import os
import time
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA

USE_40PIN = True
if USE_40PIN:
    TX_PIN, RX_PIN = 5, 6
else:
    TX_PIN, RX_PIN = 11, 12

WIDTH, HEIGHT = 800, 480
SEND_INTERVAL_MS = 50
# 与现有脚本相同的红色LAB阈值。若漏检可放宽L下限/调整A范围。
RED = (0, 60, 20, 127, -30, 60)
MIN_PIXELS = 800
STATUS_PATH = "/sdcard/vision_approach_status.txt"

sensor = None
uart = None
seq = 0


def note(text):
    print(text)
    try:
        with open(STATUS_PATH, "a") as f:
            f.write("%s | %s\n" % (time.ticks_ms(), text))
    except BaseException:
        pass


def send_frame(found, cx, cy, w, h, pix, seq_value):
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
            f.write("K230 vision_approach v2 start\n")
    except BaseException:
        pass

    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    # 如果最终安装方向导致画面上下颠倒，可取消下一行注释。
    # sensor.set_vflip(True)

    Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, to_ide=True)
    MediaManager.init()
    sensor.run()

    fpioa = FPIOA()
    fpioa.set_function(TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(RX_PIN, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

    note("READY: red-only v2 frames, 20Hz, 115200 8N1, TX GPIO%d" % TX_PIN)
    last_send = time.ticks_ms()
    send_count = 0

    while True:
        os.exitpoint()
        img = sensor.snapshot()
        if img is None:
            continue

        # 只找红色，不把蓝块/其它颜色当目标。
        blobs = img.find_blobs([RED], area_threshold=MIN_PIXELS,
                               pixels_threshold=MIN_PIXELS, merge=True)
        found = False
        cx = cy = w = h = pix = 0

        if blobs:
            b = max(blobs, key=lambda z: z.pixels())
            cx = int(b.cx())
            cy = int(b.cy())
            w = int(b.w())
            h = int(b.h())
            pix = int(b.pixels())
            found = True
            # 只画红框/绿十字；不调用任何draw_string，避免弃用警告和叠字黑屏。
            try:
                img.draw_rectangle(b.rect(), color=(255, 0, 0), thickness=3)
                img.draw_cross(cx, cy, color=(0, 255, 0), size=12)
            except BaseException:
                pass

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS:
            last_send = now
            send_frame(found, cx, cy, w, h, pix, seq)
            seq = (seq + 1) & 0xFF
            send_count += 1
            if found and (send_count % 10 == 1):
                print("V2_RED seq=%d cx=%d cy=%d w=%d h=%d pixels=%d" % (seq - 1, cx, cy, w, h, pix))
            elif (not found) and (send_count % 20 == 1):
                print("V2_NO_RED heartbeat")

        Display.show_image(img)
        time.sleep_ms(5)

except BaseException as e:
    note("VISION_APPROACH_STOPPED: %s: %s" % (type(e).__name__, e))
finally:
    try:
        if isinstance(sensor, Sensor):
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
