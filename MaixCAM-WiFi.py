from maix import camera, display, image, nn, app, time, touchscreen, uart, pinmap
from maix import gpio, sys, err
import struct
import math
import numpy as np
import cv2

# ==================== 照明灯常亮（MaixCAM-Pro 用 B3，MaixCAM2 用 B25） ====================
light_pin = "B25" if sys.device_id() == "maixcam2" else "B3"
light_gpio = "GPIO" + light_pin
err.check_raise(pinmap.set_pin_function(light_pin, light_gpio), "set light pin failed")
fill_light = gpio.GPIO(light_gpio, gpio.Mode.OUT)
fill_light.value(0)

# ==================== 串口初始化 ====================
# UART_PORT = 0 -> /dev/ttyS0，引脚 A16(TX) / A17(RX)
#     ★ 这是系统的"日志串口"，开机 log、系统报错、maix_comm 协议都会往这根线上写，
#       会和你的 17 字节数据帧混在一起，PC 端就会收到"多余的 / 对不上"的字节。
# UART_PORT = 1 -> /dev/ttyS1，引脚 A19(TX) / A18(RX)
#     ★ 官方推荐自定义通信用这个口，独占，不会被系统日志污染。
UART_PORT = 0
UART_BAUD = 115200

if UART_PORT == 0:
    UART_DEV = "/dev/ttyS0"
    ser = uart.UART(UART_DEV, UART_BAUD,
                    uart.BITS.BITS_8, uart.PARITY.PARITY_NONE, uart.STOP.STOP_1)
else:
    pinmap.set_pin_function("A19", "UART1_TX")
    pinmap.set_pin_function("A18", "UART1_RX")
    UART_DEV = "/dev/ttyS1"
    ser = uart.UART(UART_DEV, UART_BAUD,
                    uart.BITS.BITS_8, uart.PARITY.PARITY_NONE, uart.STOP.STOP_1)

time.sleep_ms(200)
print("UART:", UART_DEV, UART_BAUD)

# ==================== 模型加载 ====================
model = nn.YOLO26(model="/root/model_gc/yolo26n.mud", dual_buff=True)

# ==================== 摄像头 & 显示 ====================
# 按 MaixCAM Pro 屏幕的 4:3 比例采集，下位机仍按原有的两套坐标接收数据。
CAM_W, CAM_H = 640, 480
RING_W, RING_H = 320, 240
MAT_W, MAT_H = 160, 160
AIM_X, AIM_Y = MAT_W // 2, MAT_H // 2  # 标定后可同步修改屏幕准星
DEBUG_W, DEBUG_H = 144, 108
cam = camera.Camera(CAM_W, CAM_H, fps=30)
dis = display.Display()
ts = touchscreen.TouchScreen()
cam.skip_frames(30)
print("Camera:", cam.width(), cam.height(), "LCD:", dis.width(), dis.height())

def to_preview(src_w, src_h, x, y, w=-1, h=-1):
    # 与下方小图 resize 的 FIT_FILL 一致，物料图的横纵缩放比例不同。
    return image.resize_map_pos(src_w, src_h, CAM_W, CAM_H,
                                image.Fit.FIT_FILL, x, y, w, h)

def draw_debug(img, debug):
    x, y = CAM_W - DEBUG_W - 6, CAM_H - DEBUG_H - 6
    img.draw_image(x, y, debug)
    img.draw_rect(x, y, DEBUG_W, DEBUG_H, image.COLOR_WHITE, thickness=2)

# ==================== YOLO 过滤参数 ====================
MIN_AREA_BALL = 100
CONF_TH = 0.5
IOU_TH = 0.45

# ==================== 物料 HSV 阈值 ====================
MATERIAL_HSV_COLORS = [
     # 索引0  红色  (H 跨越 0，用两段)
     ([(0,   80, 80,  10, 255, 255),    
       (174, 135, 58, 180, 237, 198)],  "红",   1),
     # 索引1  绿色

     ([(41,  117,38,  70, 201, 183)],  "绿",   4),
     # 索引2  蓝色
     ([(81, 94, 10, 129, 255, 132)],  "蓝",   3),

     # 索引3  黑色  (低亮度，色相任意)
     ([(0,    0,  17, 135, 79,  40)],  "黑",   5),
     # 索引4  黄色

     ([(12, 117, 114, 34, 224, 209)],  "黄",   2),
     # 索引5  浅蓝

     ([(72, 71, 63, 180, 163, 209)],  "浅蓝", 6),
 ]

# 阈值固定，启动时转换一次，避免在每帧的颜色循环中重复创建数组。
HSV_BOUNDS = [
    [(np.array(r[:3], dtype=np.uint8), np.array(r[3:], dtype=np.uint8)) for r in ranges]
    for ranges, _, _ in MATERIAL_HSV_COLORS
]

DEBUG_COLOR_BGR = [
    (0,   0,   255),   # 0 红
    (0,   255, 0),     # 1 绿
    (255, 0,   0),     # 2 蓝
    (255, 255, 255),   # 3 黑
    (0,   255, 255),   # 4 黄
    (255, 255, 0),     # 5 浅蓝
]
# 预先生成纯色底图，按掩膜拷贝到调试图，减少每帧的数组分配。
DEBUG_TILES = [np.full((MAT_H, MAT_W, 3), color, dtype=np.uint8)
               for color in DEBUG_COLOR_BGR]

MATERIAL_PIXELS_MIN = 100
MATERIAL_ROI_Y0 = 15
MATERIAL_ROI_H = 120

# ==================== 圆环检测参数 ====================
RING_DARK_BINARY = [(0, 45, -30, 30, -30, 30)]
WHITE_THRESHOLD = [(100, 255)]
DILATE_SIZE = 4   # 膨胀 4
MEAN_SIZE = 1     # 平滑 1
ERODE_SIZE = 2    # 腐蚀 2
CENTER_USE_BBOX = False
BLOB_AREA_MIN = 100 

# ==================== 模式定义 & 触摸按钮 ====================
MODE_MATERIAL = 1                                   #初始模式
MODE_YOLO = 2
current_mode = MODE_MATERIAL

MODE_BTN = to_preview(RING_W, RING_H, 230, 6, 84, 26)
BTN_LABELS = {MODE_MATERIAL: "-> YOLO", MODE_YOLO: "-> thing"}
BTN_SIZES = {mode: image.string_size(label, scale=1.5) for mode, label in BTN_LABELS.items()}
ts_pressed_already = False
ts_last_x, ts_last_y = 0, 0

# ==================== 串口指令 ====================
CMD_MODE_MATERIAL = 0x01
CMD_MODE_YOLO     = 0x02
CMD_COLOR_MAP = {0x03: 0, 0x04: 1, 0x05: 2, 0x06: 3, 0x07: 4, 0x08: 5}
material_color_idx = -1

# ==================== 串口上报 ====================
DEBUG_UART_HEX = False   # True 时把发出去的帧按 HEX 打印，方便和 PC 端逐字节比对
PRINT_MATERIAL = False   # 需要在 MaixVision 逐帧查看坐标时打开，串口发送不受影响

def _send(frame):
    if DEBUG_UART_HEX:
        print("TX:", " ".join("%02X" % b for b in frame))
    ser.write(frame)

# 大端 17 字节。C1 物料、C2 圆环，每张处理完的画面上报一帧，序号自然回卷。
# B3 B3 cmd xH xL yH yL r或编号 color seq wH wL hH hL crcH crcL 5B
_seq = 0

def _crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc

def _report(cmd, x, y, aux, color, width, height):
    global _seq
    x, y = int(x), int(y)
    if not (0 <= x < width and 0 <= y < height):
        x = y = 0xFFFF
        aux = color = 0
    body = struct.pack(">BBBHHBBBHH", 0xb3, 0xb3, cmd, x, y, int(aux), int(color),
                       _seq, width, height)
    _send(body + struct.pack(">HB", _crc16(body), 0x5b))
    _seq = (_seq + 1) & 255

def send_ring(x, y, digit):
    _report(0xc2, x, y, digit, 0, RING_W, RING_H)

def send_material(x, y, r, color):
    if PRINT_MATERIAL:
        print(x, y, r, color)
    _report(0xc1, x, y, r, color, MAT_W, MAT_H)

# 接收缓冲：串口数据可能被拆成几段到达，直接取 data[0]/data[2] 会丢同步
_rx_buf = bytearray()

def read_cmd():
    global _rx_buf
    data = ser.read()
    if data:
        _rx_buf += data
    while len(_rx_buf) >= 3:
        i = _rx_buf.find(bytes([0xff]))
        if i < 0:
            _rx_buf.clear()
            return None
        if i > 0:
            del _rx_buf[:i]
            if len(_rx_buf) < 3:
                return None
        if _rx_buf[2] == 0xfe:
            cmd = _rx_buf[1]
            del _rx_buf[:3]
            return cmd
        del _rx_buf[:1]      # 不是完整帧头，丢一个字节重新找
    if len(_rx_buf) > 64:    # 防止脏数据把缓冲撑爆
        _rx_buf.clear()
    return None

def handle_cmd(cmd):
    global current_mode, material_color_idx
    if cmd == CMD_MODE_MATERIAL:
        material_color_idx = -1
        current_mode = MODE_MATERIAL
        print("串口切换 -> 物料(全部颜色)")
    elif cmd == CMD_MODE_YOLO:
        current_mode = MODE_YOLO
        print("串口切换 -> YOLO")
    elif cmd in CMD_COLOR_MAP:
        material_color_idx = CMD_COLOR_MAP[cmd]
        current_mode = MODE_MATERIAL
        name, _ = get_material_info(material_color_idx)
        print("串口切换 -> 物料(只识别 %s)" % name)
    else:
        print("未知串口指令: 0x%02x" % cmd)

# ==================== HSV 色块检测 (物料模式) ====================
class MatBlob:
    def __init__(self, x, y, w, h, cx, cy, area, color_idx):
        self._x, self._y, self._w, self._h = x, y, w, h
        self._cx, self._cy = cx, cy
        self._area = area
        self._color_idx = color_idx
    def x(self): return self._x
    def y(self): return self._y
    def w(self): return self._w
    def h(self): return self._h
    def cx(self): return self._cx
    def cy(self): return self._cy
    def area(self): return self._area
    def pixels(self): return self._area
    def code(self): return self._color_idx
    def rect(self): return (self._x, self._y, self._w, self._h)

def get_material_info(color_idx):
    if 0 <= color_idx < len(MATERIAL_HSV_COLORS):
        _, name, code = MATERIAL_HSV_COLORS[color_idx]
        return name, code
    return "?", 0

def find_material_blobs_hsv(img, color_filter_idx=-1, min_pixels=100):
    h, w = img.height(), img.width()
    arr = np.frombuffer(img.to_bytes(), dtype=np.uint8).reshape(h, w, 3)
    hsv = cv2.cvtColor(arr, cv2.COLOR_RGB2HSV)

    indices = (color_filter_idx,) if color_filter_idx >= 0 else range(len(HSV_BOUNDS))

    results = []
    debug = np.zeros((h, w, 3), dtype=np.uint8)

    for idx in indices:
        bounds = HSV_BOUNDS[idx]
        mask = cv2.inRange(hsv, *bounds[0])
        for lo, hi in bounds[1:]:
            cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi), dst=mask)

        if not cv2.countNonZero(mask):
            continue
        cv2.copyTo(DEBUG_TILES[idx][:h, :w], mask, debug)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_pixels:
                continue
            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            bx, by, bw, bh = cv2.boundingRect(cnt)
            results.append(MatBlob(bx, by, bw, bh, cx, cy, int(area), idx))
            cv2.rectangle(debug, (bx, by), (bx + bw, by + bh), (255, 255, 255), 1)

    debug_small = cv2.resize(debug, (DEBUG_W, DEBUG_H), interpolation=cv2.INTER_NEAREST)
    mask_maix = image.cv2image(debug_small, copy=True)
    return results, mask_maix


# ==================== ★ YOLO 模式下精确找圆环中心 (带调试图) ====================
def detect_ring_in_box(img, preview, box_x, box_y, box_w, box_h):
    pad_x = 5
    pad_y = 5
    x0 = max(0, box_x - pad_x)
    y0 = max(0, box_y - pad_y)
    x1 = min(img.width(), box_x + box_w + pad_x)
    y1 = min(img.height(), box_y + box_h + pad_y)
    roi_w, roi_h = x1 - x0, y1 - y0
    
    if roi_w < 20 or roi_h < 20:
        return None, None

    # 只在预览上画框，检测图不混入标记颜色。
    rect = to_preview(RING_W, RING_H, x0, y0, roi_w, roi_h)
    preview.draw_rect(*rect, color=image.COLOR_YELLOW, thickness=2)
        
    try:
        roi = img.crop(x0, y0, roi_w, roi_h)
    except Exception as e:
        print("crop 失败:", e)
        return None, None

    work = roi.copy()
    
    # 形态学处理
    work.binary(RING_DARK_BINARY)
    work.dilate(DILATE_SIZE)
    work.mean(MEAN_SIZE)
    work.erode(ERODE_SIZE)

    blobs = work.find_blobs(WHITE_THRESHOLD, merge=False, area_threshold=BLOB_AREA_MIN)
    
    if not blobs:
        return None, work

    best = max(blobs, key=lambda b: b.area())
    
    if CENTER_USE_BBOX:
        rc_x = best.x() + best.w() // 2
        rc_y = best.y() + best.h() // 2
    else:
        rc_x, rc_y = best.cx(), best.cy()

    # ★ 在调试图上也画一个红点，方便你确认找的中心对不对
    work.draw_cross(rc_x, rc_y, color=image.COLOR_RED, size=5, thickness=1)

    return (x0 + rc_x, y0 + rc_y), work


# ==================== 触摸交互 ====================
def draw_mode_button(img):
    label = BTN_LABELS[current_mode]
    x, y, w, h = MODE_BTN
    size = BTN_SIZES[current_mode]
    img.draw_rect(x, y, w, h, image.COLOR_YELLOW, 2)
    img.draw_string(x + (w - size.width()) // 2, y + (h - size.height()) // 2,
                    label, image.COLOR_YELLOW, scale=1.5)

def poll_touch():
    global ts_pressed_already, ts_last_x, ts_last_y, current_mode, material_color_idx
    x, y, pressed = ts.read()
    x, y = image.resize_map_pos_reverse(CAM_W, CAM_H, dis.width(), dis.height(),
                                        image.Fit.FIT_CONTAIN, x, y)
    if pressed:
        ts_pressed_already = True
        ts_last_x, ts_last_y = x, y
    elif ts_pressed_already:
        ts_pressed_already = False
        mb = MODE_BTN
        if (mb[0] <= ts_last_x < mb[0] + mb[2] and mb[1] <= ts_last_y < mb[1] + mb[3]):
            current_mode = (MODE_YOLO if current_mode == MODE_MATERIAL else MODE_MATERIAL)
            material_color_idx = -1
            print("触摸切换 ->", "thing" if current_mode == MODE_MATERIAL else "YOLO")


# ==================== 主循环 ====================
# ArmDesk · 在相机上运行本文件。仅在可信的局域网启用，HTTP 图传不带鉴权。
# 不改变 UART 的波特率或识别协议。改成 False 可关闭图传。
ARMDESK_WIFI = True
ARMDESK_FPS = 12
ARMDESK_QUALITY = 72
_arm_stream = None
_arm_last = 0
if ARMDESK_WIFI:
    try:
        from maix import http
        _arm_stream = http.JpegStreamer()
        _arm_stream.start()
        print("ArmDesk Wi-Fi: http://{}:{}/stream".format(_arm_stream.host(), _arm_stream.port()))
    except Exception as exc:
        _arm_stream = None
        print("ArmDesk stream unavailable:", exc)

def _arm_preview(frame):
    global _arm_last, _arm_stream
    if _arm_stream is None:
        return
    now = time.ticks_ms()
    if 0 <= now - _arm_last < 1000 // ARMDESK_FPS:
        return
    _arm_last = now
    try:
        _arm_stream.write(frame.to_jpeg(ARMDESK_QUALITY))
    except Exception as exc:
        print("ArmDesk stream stopped:", exc)
        _arm_stream = None

fps = 0.0
fps_start = time.ticks_ms()
fps_frames = 0
while not app.need_exit():
    show_img = cam.read()

    poll_touch()

    cmd = read_cmd()
    if cmd is not None:
        handle_cmd(cmd)

    # ============================================================
    # YOLO 模式
    # ============================================================
    if current_mode == MODE_YOLO:
        img = show_img.resize(RING_W, RING_H, image.Fit.FIT_FILL, image.ResizeMethod.BILINEAR)
        objs = model.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
        filtered_objs = [obj for obj in objs if (obj.w * obj.h) >= MIN_AREA_BALL]

        if filtered_objs:
            best_obj = max(filtered_objs, key=lambda obj: obj.score)
            x = int(best_obj.x)
            y = int(best_obj.y)
            w = int(best_obj.w)
            h = int(best_obj.h)
            
            # 1. 计算并画出 YOLO 框的中心（蓝色十字）
            yolo_cx = x + w // 2
            yolo_cy = y + h // 2
            px, py = to_preview(RING_W, RING_H, yolo_cx, yolo_cy)
            show_img.draw_cross(px, py, color=image.COLOR_BLUE, size=15, thickness=3)
            show_img.draw_string(min(px + 18, CAM_W - 80), max(0, py - 26),
                                 "YOLO", color=image.COLOR_BLUE, scale=1.3)

            # 2. 形态学找中心
            ring, work_img = detect_ring_in_box(img, show_img, x, y, w, h)
            final_cx, final_cy = ring if ring is not None else (yolo_cx, yolo_cy)
            if ring is not None:
                px, py = to_preview(RING_W, RING_H, final_cx, final_cy)
                show_img.draw_cross(px, py, color=image.COLOR_RED, size=19, thickness=3)
                show_img.draw_string(min(px + 18, CAM_W - 90), min(py + 6, CAM_H - 26),
                                     "Morph", color=image.COLOR_RED, scale=1.3)

            px, py = to_preview(RING_W, RING_H, x, y)
            show_img.draw_string(min(px, CAM_W - 68), max(0, py - 24), "%.2f" % best_obj.score, image.COLOR_RED, scale=1.3)

            # ★ 把形态学处理后的二值图缩小贴到右下角
            if work_img is not None:
                draw_debug(show_img, work_img.resize(DEBUG_W, DEBUG_H))

            # 发送最终结果（如果找到了形态学中心就发形态学中心，否则发 YOLO 中心）
            send_ring(final_cx, final_cy, 2)
        else:
            send_ring(-1, -1, 0)

    # ============================================================
    # 物料模式: HSV 阈值检测 + 调试图
    # ============================================================
    else:
        img = show_img.resize(MAT_W, MAT_H, image.Fit.FIT_FILL, image.ResizeMethod.BILINEAR)

        # ★ 根据当前模式决定 ROI 裁剪
        if material_color_idx >= 0:
            # 单色模式：跳过上方（y < MATERIAL_ROI_Y0），识别下方所有区域
            roi = img.crop(0, MATERIAL_ROI_Y0, MAT_W, MAT_H - MATERIAL_ROI_Y0)
            roi_offset_y = MATERIAL_ROI_Y0
        else:
            # 全部颜色模式：只识别中间指定区域
            roi = img.crop(0, MATERIAL_ROI_Y0, MAT_W, MATERIAL_ROI_H - MATERIAL_ROI_Y0)
            roi_offset_y = MATERIAL_ROI_Y0

        materials, mask_debug = find_material_blobs_hsv(
            roi,
            color_filter_idx=material_color_idx,
            min_pixels=MATERIAL_PIXELS_MIN)

        # 画识别范围分界线
        # 上边界始终画 (两种模式上面都不识别)
        top = MATERIAL_ROI_Y0 * CAM_H // MAT_H
        show_img.draw_line(0, top, CAM_W - 1, top, image.COLOR_RED, 2)
        
        # 只有全部颜色模式才有下边界 (单色模式识别到底)
        if material_color_idx < 0:
            bottom = MATERIAL_ROI_H * CAM_H // MAT_H
            show_img.draw_line(0, bottom, CAM_W - 1, bottom, image.COLOR_RED, 2)

        if materials:
            max_blob = max(materials, key=lambda b: b.area())
            mx = max_blob.cx()
            my = max_blob.cy() + roi_offset_y
            mr = min(max_blob.w(), max_blob.h()) // 2

            color_idx = max_blob.code()
            color_name, color_code = get_material_info(color_idx)

            bx, by, bw, bh = max_blob.rect()
            rect = to_preview(MAT_W, MAT_H, bx, by + roi_offset_y, bw, bh)
            px, py = to_preview(MAT_W, MAT_H, mx, my)
            show_img.draw_rect(*rect, color=image.COLOR_GREEN, thickness=2)
            show_img.draw_cross(px, py, color=image.COLOR_GREEN, size=14, thickness=3)
            show_img.draw_string(8, top + 5, "mat:(%d,%d) r:%d %s" % (mx, my, mr, color_name),
                                 image.COLOR_GREEN, scale=1.3)

            send_material(mx, my, mr, color_code)
        else:
            send_material(-1, -1, 0, 0)
            show_img.draw_string(8, top + 5, "NO TARGET", image.COLOR_RED, scale=1.3)

        # 保持检测图不受准星影响。黄色是抓取点，绿色是识别中心。
        ax, ay = to_preview(MAT_W, MAT_H, AIM_X, AIM_Y)
        show_img.draw_cross(ax, ay, color=image.COLOR_YELLOW, size=10, thickness=2)
        show_img.draw_string(8, CAM_H - 32, "AIM (%d,%d)  #%03d" %
                             (AIM_X, AIM_Y, (_seq - 1) & 255), image.COLOR_YELLOW, scale=1.2)

        draw_debug(show_img, mask_debug)

        # 屏幕显示当前模式
        mode_str = "ONE (Down)" if material_color_idx >= 0 else "ALL (Mid)"
        show_img.draw_string(135, 9, mode_str, image.COLOR_YELLOW, scale=1.3)

    # ---------- 按钮 + FPS ----------
    draw_mode_button(show_img)

    show_img.draw_string(8, 9, f"FPS:{fps:.1f}", image.COLOR_RED, scale=1.3)
    _arm_preview(show_img)
    dis.show(show_img)

    # 统计完整帧耗时，包含画面显示和预览传输。
    fps_frames += 1
    now = time.ticks_ms()
    if now - fps_start >= 500:
        fps = 1000 * fps_frames / (now - fps_start)
        fps_start = now
        fps_frames = 0
