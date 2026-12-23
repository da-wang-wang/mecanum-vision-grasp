# K230 红方块尺寸采集 v3（只认红色，不驱动机械臂、不发串口控制命令）
# v3：屏幕只显示实时画面、红框和中心十字，不调用任何文字绘制接口，
#     避免 draw_string 的弃用警告刷屏，也避开 draw_string_advanced 的兼容问题。
#     数值看 IDE 终端或 /sdcard/red_measure.csv（每200ms一行）。
# -----------------------------------------------------------------------------
# 用途：给“用红方块像素大小估算距离”收集标定数据。
# 1) 打开 CanMV IDE K230，确认摄像头已接好、小车电机断电或轮子架空。
# 2) 把本文件复制到 K230 可访问的目录（IDE 运行即可），点“运行”。
# 3) 板载屏和 IDE 会显示实时画面 + 红框 + 当前宽高/面积/中心。
# 4) 把红方块放在不同距离，等画面稳定后停留约2秒，记下一次“距离(mm)”。
# 5) 数据持续追加到 K230 的 /sdcard/red_measure.csv，每200ms一行。
#    把这个CSV发给助手，并告诉每段停留对应的距离mm即可。
#
# 重要：这里的 w/h/pixels 是 K230 本地算出的原始整数值，不再压成单字节，
#       因此可以正确记录超过255的宽度。采样时不要用截图缩放后的像素。
# 距离定义建议：相机镜头前端 → 红方块朝向镜头那一面的直线距离(mm)。
# 每个距离采集10~20个稳定样本；另外可把方块原地转90°再采一组，观察外框变化。
# -----------------------------------------------------------------------------

import os
import time
from media.sensor import *
from media.display import *
from media.media import *

CSV_PATH = "/sdcard/red_measure.csv"
STATUS_PATH = "/sdcard/red_measure_status.txt"
SAMPLE_INTERVAL_MS = 200
# 与现有 vision_cube_k230.py 的红阈值一致；如果红块漏检可放宽 L 或调整 A。
RED = (0, 60, 20, 127, -30, 60)
MIN_PIXELS = 800
WIDTH = 800
HEIGHT = 480

sensor = None
csv_file = None
last_sample = 0
last = None
paint_warn = False


def status_log(text):
    print(text)
    try:
        with open(STATUS_PATH, "a") as f:
            f.write("%s | %s\n" % (time.ticks_ms(), text))
    except BaseException:
        pass


try:
    try:
        with open(STATUS_PATH, "w") as f:
            f.write("K230 red_cube_measure start\n")
    except BaseException:
        pass

    # 打开CSV；已有文件则追加，保留之前的距离段。
    try:
        need_header = False
        try:
            need_header = (os.stat(CSV_PATH)[6] == 0)
        except OSError:
            need_header = True
        csv_file = open(CSV_PATH, "a")
        if need_header:
            csv_file.write("tick_ms,state,cx,cy,w,h,bbox_x,bbox_y,pixels,fill_permille\n")
        status_log("CSV_READY: %s" % CSV_PATH)
    except BaseException as e:
        csv_file = None
        status_log("CSV_WRITE_WARNING: %s" % e)

    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, to_ide=True)
    MediaManager.init()
    sensor.run()
    status_log("READY: red-only measurement, sample every %dms, press stop in IDE to finish" % SAMPLE_INTERVAL_MS)
    first_preview = True

    while True:
        os.exitpoint()
        img = sensor.snapshot()
        if img is None:
            continue

        # 只找红色，不和蓝色混在一起，也不按面积挑蓝块。
        blobs = img.find_blobs([RED], area_threshold=MIN_PIXELS,
                               pixels_threshold=MIN_PIXELS, merge=True)

        if blobs:
            b = max(blobs, key=lambda z: z.pixels())
            cx = int(b.cx())
            cy = int(b.cy())
            w = int(b.w())
            h = int(b.h())
            bx, by, bw, bh = [int(v) for v in b.rect()]
            pixels = int(b.pixels())
            box_area = max(1, w * h)
            fill_permille = (pixels * 1000) // box_area
            last = (cx, cy, w, h, bx, by, pixels, fill_permille)

            # 只用已经验证可用的红框和十字；不画任何文字。
            try:
                img.draw_rectangle(b.rect(), color=(255, 0, 0), thickness=3)
                img.draw_cross(cx, cy, color=(0, 255, 0), size=12)
            except BaseException as e:
                if not paint_warn:
                    paint_warn = True
                    status_log("DRAW_WARNING: %s: %s" % (type(e).__name__, e))

            now = time.ticks_ms()
            if time.ticks_diff(now, last_sample) >= SAMPLE_INTERVAL_MS:
                last_sample = now
                row = "%d,1,%d,%d,%d,%d,%d,%d,%d,%d\n" % (now, cx, cy, w, h, bx, by, pixels, fill_permille)
                if csv_file is not None:
                    try:
                        csv_file.write(row)
                        csv_file.flush()
                    except BaseException as e:
                        status_log("CSV_WRITE_ERROR: %s" % e)
                print("RED_MEASURE t=%d cx=%d cy=%d w=%d h=%d bbox_x=%d bbox_y=%d pixels=%d fill_permille=%d" %
                      (now, cx, cy, w, h, bx, by, pixels, fill_permille))
        else:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_sample) >= SAMPLE_INTERVAL_MS:
                last_sample = now
                last = None
                if csv_file is not None:
                    try:
                        csv_file.write("%d,0,0,0,0,0,0,0,0,0\n" % now)
                        csv_file.flush()
                    except BaseException:
                        pass
                print("RED_MEASURE t=%d state=NO_RED" % now)

        # 预览始终显示到 K230 的板载屏和 IDE。
        Display.show_image(img)
        if first_preview:
            first_preview = False
            status_log("PREVIEW_VISIBLE: first frame sent to LCD/IDE (no text drawing)")
        time.sleep_ms(10)

except BaseException as e:
    status_log("RED_MEASURE_STOPPED: %s: %s" % (type(e).__name__, e))
finally:
    try:
        if csv_file is not None:
            csv_file.close()
    except BaseException:
        pass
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
