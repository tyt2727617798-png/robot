# -*- coding: utf-8 -*-
import os, gc, time, math, sys
from libs.PlatTasks import DetectionApp
from libs.PipeLine import PipeLine
from libs.Utils import *
from media.display import *
from media.media import *
from machine import Pin, FPIOA
from machine import UART
import struct
import math

# ==================== 硬件初始化 ====================
fpioa = FPIOA()
fpioa.set_function(53, FPIOA.GPIO53)
button = Pin(53, Pin.IN, Pin.PULL_DOWN)
fpioa.set_function(5,FPIOA.UART2_TXD)
fpioa.set_function(6,FPIOA.UART2_RXD)
uart = UART(UART.UART2, baudrate=115200, bits=8, parity=0, stop=1)

# ==================== 用户配置 ====================
TARGET_REAL_WIDTH = 0.039        # 目标真实宽度（米）
CALIBRATION_DISTANCE = 0.45     # 标定时目标距离（米）
FX = 964.6                       # 初始焦距（像素），标定后会覆盖//808.2
FY = 964.6
CX = 425.13                      # 光学中心
CY = 228.18

# 自动测量配置
SEND_INTERVAL_MS = 300           # 发送间隔（毫秒）
FILTER_ALPHA = 0.3               # 指数滤波系数（宽度和中心）

# ==================== 状态定义 ====================
STATE_NORMAL = 0                 # 正常自动测量模式
STATE_CALIBRATING = 3            # 标定准备
STATE_CALIB_SAMPLING = 4         # 标定采样中

# ==================== 全局变量 ====================
measurement_state = STATE_NORMAL
frame_count = 0
current_time_ms = lambda: time.ticks_ms()

# ----- 显示缩放 -----
ORIGINAL_WIDTH, ORIGINAL_HEIGHT = 1280, 720
DISPLAY_WIDTH, DISPLAY_HEIGHT = 800, 480
SCALE_X, SCALE_Y = 1.0, 1.0

# ----- 测量相关 -----
filtered_width = None
filtered_cx = None
filtered_cy = None
last_send_time = 0                # 上次发送时间（ms）
last_coord_3d = None              # 最近一次3D坐标 (X, Y, Z)  顺序：X水平，Y深度，Z高度

USE_PITCH_CORRECTION = True
PITCH_ANGLE_DEG = -15.0

# ----- 标定相关 -----
calib_samples_needed = 10
calib_sample_count = 0
calib_width_samples = []
calibrated_fx = FX
calibrated_fy = FY
calib_start_time = 0

# ----- 按键消抖与长按 -----
last_press_time = 0
button_last_state = 0
debounce_delay = 50
long_press_threshold = 1500

# ----- 中值滤波滑动窗口 -----
width_window = []
cx_window = []
cy_window = []
WINDOW_SIZE = 5          # 窗口大小，可根据抖动程度调整（3~7）
X_OFFSET = 0.1           # 手动校准的X偏移（米），先设为0，测试后调整

# ==================== 按键检测 ====================
def get_button_event():
    global last_press_time, button_last_state
    current_state = button.value()
    current_time = time.ticks_ms()
    if current_state == 1 and button_last_state == 0:
        if time.ticks_diff(current_time, last_press_time) > debounce_delay:
            last_press_time = current_time
            button_last_state = current_state
            return 1
    if current_state == 0 and button_last_state == 1:
        press_duration = time.ticks_diff(current_time, last_press_time)
        button_last_state = current_state
        if press_duration >= long_press_threshold:
            return 2
        else:
            return 1
    button_last_state = current_state
    return 0

# ==================== 检测结果解析 ====================
def process_detection_result(detection_output):
    boxes, scores, cls_ids = [], [], []
    if isinstance(detection_output, (list, tuple)) and len(detection_output) == 3:
        boxes, scores, cls_ids = detection_output
    elif isinstance(detection_output, dict):
        try:
            boxes = detection_output.get('boxes', []).tolist() if hasattr(detection_output.get('boxes'), 'tolist') else []
            scores = detection_output.get('scores', []).tolist() if hasattr(detection_output.get('scores'), 'tolist') else []
            cls_ids = detection_output.get('idx', []).tolist() if hasattr(detection_output.get('idx'), 'tolist') else []
        except:
            return None
    else:
        return None
    if len(boxes) == 0 or len(scores) == 0:
        return None
    try:
        best_idx = max(range(len(scores)), key=lambda i: float(scores[i]))
    except:
        return None
    best_box = boxes[best_idx]
    if len(best_box) < 4:
        return None
    x1, y1, x2, y2 = float(best_box[0]), float(best_box[1]), float(best_box[2]), float(best_box[3])
    center_x = (x1 + x2) / 2.0
    center_y = (y1 + y2) / 2.0
    width = abs(x2 - x1)
    height = abs(y2 - y1)
    return center_x, center_y, width, height

# ==================== 距离计算 ====================
def distance_from_width(pixel_width):
    if pixel_width <= 0:
        return 0
    f_avg = (calibrated_fx + calibrated_fy) / 2
    return (TARGET_REAL_WIDTH * f_avg) / pixel_width

# ==================== 指数滤波更新 ====================
def update_filtered_value(old, new, alpha):
    if old is None:
        return new
    return alpha * new + (1 - alpha) * old

# ==================== 标定采样 ====================
def sample_width_for_calibration(detection_output, reset=False):
    global calib_sample_count, calib_width_samples
    if reset:
        calib_sample_count = 0
        calib_width_samples = []
        return None, False
    res = process_detection_result(detection_output)
    if res is None:
        return None, False
    _, _, w, _ = res
    calib_width_samples.append(w)
    calib_sample_count += 1
    print(f"[标定采样] {calib_sample_count}/{calib_samples_needed} 宽度={w:.1f}")
    if calib_sample_count >= calib_samples_needed:
        avg_w = sum(calib_width_samples) / len(calib_width_samples)
        return avg_w, True
    return None, False

# ==================== 坐标计算与发送 ====================
# 注意：此函数已不再使用，因为我们在主循环中直接内联计算了，但保留它不会影响程序。
def compute_and_send_coords(cx, cy, width):
    global last_coord_3d, last_send_time
    Z = distance_from_width(width)
    if Z <= 0:
        return
    X = (cx - CX) * Z / calibrated_fx
    Y = (cy - CY) * Z / calibrated_fy
    # 原始相机坐标
    cam_coord = (X, Y, Z)
    if USE_PITCH_CORRECTION:
        pitch_rad = math.radians(PITCH_ANGLE_DEG)
        world_coord = convert_pitch(X, Y, Z, pitch_rad)   # (Xw, Yw, Zw)
    else:
        world_coord = (X, Y, Z)
    # 重新排列为 (X, 深度, 高度)
    output_coord = (world_coord[0], world_coord[2], world_coord[1])   # (Xw, Zw, Yw)
    last_coord_3d = output_coord

    # 发送UART（自动转毫米）
    send_coords_via_uart(output_coord[0], output_coord[1], output_coord[2])
    last_send_time = current_time_ms()

    print(f"[自动测量] 发送坐标: X={output_coord[0]:.3f}m, Y={output_coord[1]:.3f}m, Z={output_coord[2]:.3f}m")

# ==================== 绘制UI ====================
def draw_ui(osd_img, state):
    state_names = {
        STATE_NORMAL: "自动测量",
        STATE_CALIBRATING: "标定准备",
        STATE_CALIB_SAMPLING: "标定采样中"
    }
    osd_img.draw_string_advanced(20, 20, 20,
                                 f"状态: {state_names.get(state, '未知')}",
                                 color=(255,255,0))
    osd_img.draw_string_advanced(20, 50, 14,
                                 f"焦距: {calibrated_fx:.1f}",
                                 color=(200,200,200))

    # 显示实时坐标（如果是自动模式且有坐标）
    if state == STATE_NORMAL and last_coord_3d is not None:
        X_out, Y_out, Z_out = last_coord_3d
        osd_img.draw_string_advanced(20, 90, 30,
                                     f"深度 Y: {Y_out:.3f} m",
                                     color=(0,255,255))
        osd_img.draw_string_advanced(20, 130, 16,
                                     f"X: {X_out:.3f} m   Z: {Z_out:.3f} m",
                                     color=(200,255,200))
        # 显示上次发送距今时间
        elapsed = current_time_ms() - last_send_time
        osd_img.draw_string_advanced(20, 160, 14,
                                     f"上次发送: {elapsed}ms前",
                                     color=(180,180,255))

    # 操作提示
    if state == STATE_NORMAL:
        osd_img.draw_string_advanced(20, 200, 14,
                                     "长按(>1.5s): 焦距标定",
                                     color=(180,180,180))
    elif state == STATE_CALIBRATING:
        osd_img.draw_string_advanced(20, 200, 14,
                                     f"请将目标置于 {CALIBRATION_DISTANCE} 米处，然后短按",
                                     color=(255,255,0))
    elif state == STATE_CALIB_SAMPLING:
        osd_img.draw_string_advanced(20, 200, 14,
                                     f"标定采样中... {calib_sample_count}/{calib_samples_needed}",
                                     color=(255,255,180))

# ==================== 串口发送 ====================
def send_coords_via_uart(x, y, z):
    x_mm = x * 1000.0
    y_mm = y * 1000.0
    z_mm = z * 1000.0
    header = b'\xAA\x55'
    data = struct.pack('<fff', x_mm, y_mm, z_mm)
    checksum = bytes([sum(header + data) & 0xFF])
    packet = header + data + checksum
    uart.write(packet)
    print(f"[UART] 发送毫米坐标: x={x_mm:.1f}mm, y={y_mm:.1f}mm, z={z_mm:.1f}mm")

# ==================== 俯仰转换 ====================
def convert_pitch(x_cam, y_cam, z_cam, pitch_rad):
    cos_p = math.cos(pitch_rad)
    sin_p = math.sin(pitch_rad)
    Xw = x_cam
    Yw = - (y_cam * cos_p - z_cam * sin_p)
    Zw = y_cam * sin_p + z_cam * cos_p
    return Xw, Yw, Zw

# ==================== 初始化流水线 ====================
display_mode = "lcd"
rgb888p_size = [1280, 720]
root_path = "/sdcard/mp_deployment_source2/"

try:
    deploy_conf = read_json(root_path + "/deploy_config.json")
    kmodel_path = root_path + deploy_conf["kmodel_path"]
    labels = deploy_conf["categories"]
    confidence_threshold = deploy_conf["confidence_threshold"]
    nms_threshold = deploy_conf["nms_threshold"]
    model_input_size = deploy_conf["img_size"]
    model_type = deploy_conf["model_type"]
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2] if model_type == "AnchorBaseDet" else []
except Exception as e:
    print(f"[错误] 加载配置文件失败：{e}")
    sys.exit(1)

inference_mode = "video"
debug_mode = 0

pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
pl.create()
display_size = pl.get_display_size()
DISPLAY_WIDTH, DISPLAY_HEIGHT = display_size
SCALE_X = DISPLAY_WIDTH / ORIGINAL_WIDTH
SCALE_Y = DISPLAY_HEIGHT / ORIGINAL_HEIGHT
print(f"[显示] 原始:{ORIGINAL_WIDTH}x{ORIGINAL_HEIGHT} 显示:{DISPLAY_WIDTH}x{DISPLAY_HEIGHT} 缩放:{SCALE_X:.3f},{SCALE_Y:.3f}")

det_app = DetectionApp(
    inference_mode, kmodel_path, labels, model_input_size,
    anchors, model_type, confidence_threshold, nms_threshold,
    rgb888p_size, display_size, debug_mode=debug_mode
)
det_app.config_preprocess()

# ==================== 主循环 ====================
print("\n=== 基于宽度的单目测距（自动连续测量）===")
print(f"目标真实宽度: {TARGET_REAL_WIDTH} 米")
print(f"初始焦距: FX={FX:.1f} FY={FY:.1f}")
print(f"发送间隔: {SEND_INTERVAL_MS}ms  滤波系数: {FILTER_ALPHA}")
print("长按(>1.5s) -> 焦距标定")
print("========================================\n")

try:
    while True:
        with ScopedTiming("total", 1):
            img = pl.get_frame()
            frame_count += 1
            detections = det_app.run(img)
            now = current_time_ms()
            btn_event = get_button_event()

            # ---------- 状态机 ----------
            if measurement_state == STATE_NORMAL:
                # 处理长按进入标定
                if btn_event == 2:
                    measurement_state = STATE_CALIBRATING
                    print("=== 进入标定模式，请将目标放置在指定距离 ===")
                    # 清空滤波值，避免影响标定
                    filtered_width = None
                    filtered_cx = None
                    filtered_cy = None
                    # 清空滑动窗口，避免旧数据干扰（可选）
                    width_window.clear()
                    cx_window.clear()
                    cy_window.clear()
                    # 跳过本次循环的自动测量部分
                    continue

                # 自动测量：检测目标，先中值滤波，再指数滤波，最后定时发送
                res = process_detection_result(detections)
                if res is not None:
                    cx, cy, w, _ = res

                    # ---- 滑动窗口 + 中值滤波 ----
                    width_window.append(w)
                    cx_window.append(cx)
                    cy_window.append(cy)
                    if len(width_window) > WINDOW_SIZE:
                        width_window.pop(0)
                        cx_window.pop(0)
                        cy_window.pop(0)
                    # 取中值（窗口不满时用原始值）
                    if len(width_window) >= WINDOW_SIZE:
                        w_median = sorted(width_window)[len(width_window)//2]
                        cx_median = sorted(cx_window)[len(cx_window)//2]
                        cy_median = sorted(cy_window)[len(cy_window)//2]
                    else:
                        w_median = w
                        cx_median = cx
                        cy_median = cy

                    # ---- 指数滤波平滑 ----
                    filtered_width = update_filtered_value(filtered_width, w_median, FILTER_ALPHA)
                    filtered_cx = update_filtered_value(filtered_cx, cx_median, FILTER_ALPHA)
                    filtered_cy = update_filtered_value(filtered_cy, cy_median, FILTER_ALPHA)

                    # ---- 定时发送 ----
                    if now - last_send_time >= SEND_INTERVAL_MS and filtered_width is not None:
                        # 计算距离 Z
                        Z = distance_from_width(filtered_width)
                        if Z > 0:
                            # 计算原始 X（带光心偏移）并减去 X_OFFSET
                            X_raw = (filtered_cx - CX) * Z / calibrated_fx
                            X = X_raw - X_OFFSET          # 手动偏移修正
                            Y = (filtered_cy - CY) * Z / calibrated_fy

                            # 俯仰角修正（只修正 Y 和 Z，X 不变）
                            if USE_PITCH_CORRECTION:
                                pitch_rad = math.radians(PITCH_ANGLE_DEG)
                                world_coord = convert_pitch(X, Y, Z, pitch_rad)   # (Xw, Yw, Zw)
                            else:
                                world_coord = (X, Y, Z)

                            # 重新排列为 (X, 深度, 高度)
                            output_coord = (world_coord[0], world_coord[2], world_coord[1])
                            last_coord_3d = output_coord

                            # 发送 UART（自动转毫米）
                            send_coords_via_uart(output_coord[0], output_coord[1], output_coord[2])
                            last_send_time = now

                            print(f"[自动测量] 发送坐标: X={output_coord[0]:.3f}m, Y={output_coord[1]:.3f}m, Z={output_coord[2]:.3f}m")
                # 没有检测到目标时，不发送，但保持滤波状态（不清空窗口）

            elif measurement_state == STATE_CALIBRATING:
                # 标定准备状态，短按开始采样
                if btn_event == 1:
                    measurement_state = STATE_CALIB_SAMPLING
                    calib_start_time = now
                    sample_width_for_calibration(detections, reset=True)
                    print("=== 开始标定采样 ===")
                # 也可以超时退出（可选）
                if btn_event == 2:   # 长按取消标定
                    measurement_state = STATE_NORMAL
                    print("取消标定，返回自动测量")

            elif measurement_state == STATE_CALIB_SAMPLING:
                avg_w, completed = sample_width_for_calibration(detections, reset=False)
                if completed:
                    if avg_w is not None:
                        f_new = (CALIBRATION_DISTANCE * avg_w) / TARGET_REAL_WIDTH
                        calibrated_fx = f_new
                        calibrated_fy = f_new
                        print(f"[标定] 标定完成！新焦距 = {f_new:.1f} px")
                    else:
                        print("[标定] 采样失败")
                    measurement_state = STATE_NORMAL
                    calib_sample_count = 0
                    # 清空滤波值，使用新焦距重新开始
                    filtered_width = None
                    filtered_cx = None
                    filtered_cy = None
                    last_send_time = 0
                    # 清空滑动窗口
                    width_window.clear()
                    cx_window.clear()
                    cy_window.clear()
                if calib_sample_count > 0 and time.ticks_diff(now, calib_start_time) > 5000:
                    print("[超时] 标定采样超时，返回自动测量")
                    measurement_state = STATE_NORMAL
                    calib_sample_count = 0

            # 绘制UI
            det_app.draw_result(pl.osd_img, detections)
            draw_ui(pl.osd_img, measurement_state)
            pl.show_image()

            if frame_count % 30 == 0:
                gc.collect()

except KeyboardInterrupt:
    print("\n用户中断")
except Exception as e:
    print(f"运行异常: {e}")
finally:
    det_app.deinit()
    pl.destroy()
    print("程序退出")
