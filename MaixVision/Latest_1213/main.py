"""MaixCAM / MaixCAM2 钢珠混合识别与图传。

沿管道方向校正取景后，正常帧使用 NPU YOLO26；丢失时才启用轻量模板跟踪、亮度归一化复检和
低频全画面模板重定位。程序只识别和发送位置，不参与运动控制。
"""

import gc
import socket
import struct

import cv2
import numpy as np

from maix import app, camera, display, err, i2c, image, nn, pinmap, sys, time

from ball_position import (
    AdaptiveAlphaBetaFilter,
    build_axis_scale,
    pipe_view_transform,
    position_from_marks,
    validate_calibration,
)
from hybrid_tracker import HybridBallTracker


# ============================== 功能开关 ==============================

DEBUG_LOG = False
DRAW_DEBUG = True
SHOW_FPS = True
# 每隔 DISPLAY_DIVIDER 帧刷新一次屏幕，避免每帧 UI 绘制和 disp.show 拖慢识别帧率。
DISPLAY_DIVIDER = 3
# Set False for camera-only tests with no STM32 connected.
USE_I2C = True
# 开启 320x180 硬件 H.264 WebRTC 图传（第 1 问实时显示与录像回放）；同局域网热点直接访问 http://<IP>:8000。
USE_WEBRTC = True
PRINT_PROTOCOL = False
LENS_CORR_ENABLE = False
LENS_CORR_STRENGTH = 0.6

# dual_buff=False：检测结果对应当前输入帧，降低位置反馈延迟。
LOW_LATENCY_MODE = True

# MaixVision 标定模式：显示 640×360 原图网格，暂停识别与有效位置发送。
CALIBRATION_PREVIEW = False
# 2026-11-13：按当前机位截图校正。机位或导轨位置改变时先关闭标定。
AXIS_CALIBRATED = True
CAPTURE_WIDTH, CAPTURE_HEIGHT = 640, 360
# 原始画面中的管身中心线两端，仅决定取景方向与范围。
PIPE_START_PX = (40, 320)
PIPE_END_PX = (541, 57)
# 原始画面白色上沿的刻线中心：(厘米, (x, y))。
PIPE_MARKS = (
    (-6, (140.0, 245.7)), (-5, (158.8, 235.8)), (-4, (178.3, 225.6)),
    (-1, (237.1, 194.6)), ( 0, (257.6, 183.8)), ( 1, (277.8, 173.2)),
    ( 4, (339.8, 140.5)), ( 5, (360.7, 129.5)), ( 6, (382.2, 118.2)),
)
STATUS_HEIGHT = 42


def draw_calibration_grid(frame):
    color = image.Color.from_rgb(150, 150, 150)
    for x in range(0, CAPTURE_WIDTH, 40):
        frame.draw_line(x, 0, x, CAPTURE_HEIGHT - 1, color, 1)
        frame.draw_string(x + 1, 1, str(x), color=color, scale=0.6)
    for y in range(0, CAPTURE_HEIGHT, 20):
        frame.draw_line(0, y, CAPTURE_WIDTH - 1, y, color, 1)
        frame.draw_string(1, y + 1, str(y), color=color, scale=0.6)


# ============================== STM32 I2C ===============================

I2C_SLAVE_ADDRESS = 0x12  # F407 7-bit address
I2C_FRAME_HEAD = b"\xAA\x55"
I2C_FRAME_SIZE = 13
# 100 kHz: 13 字节帧仅 ~1.3 ms，最大限度缩短在步进电机 EMI 脉冲下的暴露窗口。
I2C_FREQUENCY = 100_000
I2C_BACKOFF_AFTER_ERRORS = 5     # 偶发 1..4 次干扰下一帧立刻续发（0 退避），避免被拖成 200+ ms 断流
I2C_RETRY_BACKOFF_MS = 80        # 连续 >=5 次失败（如 STM32 存 Flash）再安静退避 80 ms
I2C_REBUILD_ERROR_THRESHOLD = 40 # 连续 ~3 s 全败才干净释放并重建一次，彻底杜绝 AX630C /dev/i2c-7 锁死

# MaixCAM2 2x6P 2.54mm header: A8=I2C7_SCL, A9=I2C7_SDA.
# Earlier MaixCAM/MaixCAM-Pro devices use their I2C5 pin pair.
DEVICE_NAME = sys.device_name().strip().lower().replace("-", "").replace(" ", "")
if DEVICE_NAME == "maixcam2":
    I2C_BUS_ID = 7
    I2C_PIN_FUNCTIONS = {
        "A8": "I2C7_SCL",
        "A9": "I2C7_SDA",
    }
else:
    I2C_BUS_ID = 5
    I2C_PIN_FUNCTIONS = {
        "A15": "I2C5_SCL",
        "A27": "I2C5_SDA",
    }

def configure_vision_i2c_pins():
    for pin, function in I2C_PIN_FUNCTIONS.items():
        err.check_raise(
            pinmap.set_pin_function(pin, function),
            'Failed to set {} to {}'.format(pin, function),
        )


def open_vision_i2c(reconfigure_pins=False):
    """Open I2C master cleanly at 100 kHz without hot-toggling pinmux during retries."""
    global i2c_active_freq
    if reconfigure_pins:
        configure_vision_i2c_pins()
    bus = i2c.I2C(I2C_BUS_ID, i2c.Mode.MASTER, freq=I2C_FREQUENCY)
    i2c_active_freq = I2C_FREQUENCY
    print('I2C{} opened at {} Hz'.format(I2C_BUS_ID, i2c_active_freq), flush=True)
    return bus


i2c_bus = None
i2c_active_freq = I2C_FREQUENCY
if USE_I2C:
    i2c_bus = open_vision_i2c(reconfigure_pins=True)
i2c_tx_ok_count = 0
i2c_tx_error_count = 0
i2c_pin_recovery_count = 0
i2c_consecutive_errors = 0
i2c_link_ok = False
i2c_next_retry_ms = 0
i2c_last_status_ms = 0
i2c_last_result = 0


# ============================== 模型与标定 ==============================

MAIXCAM_MODEL_PATH = (
    "/root/text/yolo26_ball_my.mud"
)
MAIXCAM2_MODEL_PATH = (
    "models/yolo26_all_maixcam2_yolo26_640_160/yolo26_all.mud"
)


def model_path_for_device(device_name):
    normalized = device_name.strip().lower()
    if normalized == "maixcam2":
        return MAIXCAM2_MODEL_PATH
    if normalized in ("maixcam", "maixcam-pro", "maixcam_pro"):
        return MAIXCAM_MODEL_PATH
    raise ValueError("unsupported device: {}".format(device_name))


detector = nn.YOLO26(
    model=model_path_for_device(sys.device_name()),
    dual_buff=not LOW_LATENCY_MODE,
)

FRAME_WIDTH = detector.input_width()
FRAME_HEIGHT = detector.input_height()

validate_calibration(PIPE_START_PX, PIPE_END_PX, 0, 1, CAPTURE_WIDTH, CAPTURE_HEIGHT)
warp, AXIS_START_PX, AXIS_END_PX = pipe_view_transform(
    PIPE_START_PX, PIPE_END_PX, FRAME_WIDTH, FRAME_HEIGHT
)
PIPE_WARP = np.array(warp, dtype=np.float32)
AXIS_SCALE = build_axis_scale(PIPE_MARKS, warp[0], FRAME_WIDTH, CAPTURE_WIDTH, CAPTURE_HEIGHT)
MAJOR_MARKS = (-5, 0, 5)


def debug_print(message):
    if DEBUG_LOG:
        print(message)


def clamp_int(value, lower, upper):
    return max(lower, min(upper, int(round(value))))


def build_ball_i2c_frame(
    valid, position_cm, velocity_pixel_s, quality, frame_time_ms
):
    """Build one fixed-length, little-endian frame for an I2C write."""
    if not valid:
        position_cm = 0.0
        velocity_pixel_s = 0.0
        quality = 0.0

    payload = struct.pack(
        "<BhhBI",
        1 if valid else 0,
        clamp_int(position_cm * 100.0, -32768, 32767),
        clamp_int(velocity_pixel_s * 10.0, -32768, 32767),
        clamp_int(quality * 100.0, 0, 100),
        int(frame_time_ms) & 0xFFFFFFFF,
    )
    frame = bytearray(I2C_FRAME_HEAD + payload)
    checksum = 0
    for byte in frame:
        checksum ^= byte
    frame.append(checksum)

    if len(frame) != I2C_FRAME_SIZE:
        raise RuntimeError("unexpected I2C frame size")
    return bytes(frame)


def send_ball_result(valid, position_cm, velocity_pixel_s, quality, now_ms):
    """Send a frame; negative MaixPy return values are errors, not exceptions.

    Never hot-toggle pinmap or overwrite an open I2C object on transient NACKs
    (such as STM32 Flash trace save), which previously wedged AX630C /dev/i2c-7.
    """
    global i2c_bus, i2c_tx_ok_count, i2c_tx_error_count, i2c_pin_recovery_count
    global i2c_consecutive_errors, i2c_link_ok, i2c_next_retry_ms, i2c_last_status_ms, i2c_last_result
    if i2c_bus is None or now_ms < i2c_next_retry_ms:
        return False
    frame = build_ball_i2c_frame(
        valid, position_cm, velocity_pixel_s, quality, now_ms
    )
    try:
        i2c_last_result = i2c_bus.writeto(I2C_SLAVE_ADDRESS, frame)
    except Exception as exc:
        i2c_last_result = -1
        print('I2C exception:', repr(exc), flush=True)
    i2c_link_ok = i2c_last_result == len(frame)
    if i2c_link_ok:
        i2c_tx_ok_count += 1
        i2c_consecutive_errors = 0
        i2c_next_retry_ms = 0
    else:
        i2c_tx_error_count += 1
        i2c_consecutive_errors += 1
        if i2c_consecutive_errors >= I2C_REBUILD_ERROR_THRESHOLD:
            try:
                old_bus = i2c_bus
                i2c_bus = None
                del old_bus
                gc.collect()
                time.sleep_ms(20)
                i2c_bus = open_vision_i2c(reconfigure_pins=False)
                i2c_pin_recovery_count += 1
            except Exception as exc:
                print('I2C rebuild failed:', repr(exc), flush=True)
            i2c_consecutive_errors = 0
            i2c_next_retry_ms = now_ms + I2C_RETRY_BACKOFF_MS
        elif i2c_consecutive_errors >= I2C_BACKOFF_AFTER_ERRORS:
            i2c_next_retry_ms = now_ms + I2C_RETRY_BACKOFF_MS
        else:
            # 偶发单次/双次 EMI 毛刺不加退避，下一帧 (~25 ms) 立即无缝续发。
            i2c_next_retry_ms = 0
    if (not i2c_link_ok or DEBUG_LOG) and now_ms - i2c_last_status_ms >= 2000:
        print(
            'I2C{}({}Hz) 0x{:02X} {} tx={} err={} rec={} cerr={} ret={} ball={} pos={:.2f}'.format(
                I2C_BUS_ID, i2c_active_freq, I2C_SLAVE_ADDRESS, 'OK' if i2c_link_ok else 'FAIL',
                i2c_tx_ok_count, i2c_tx_error_count, i2c_pin_recovery_count,
                i2c_consecutive_errors, i2c_last_result, int(bool(valid)), position_cm if valid else 0.0,
            ), flush=True,
        )
        i2c_last_status_ms = now_ms
    if PRINT_PROTOCOL:
        print('BALL I2C TX:', ' '.join('{:02X}'.format(byte) for byte in frame))
    return i2c_link_ok


def draw_installation_axis(frame, start, end):
    axis_color = image.Color.from_rgb(0, 220, 255)
    frame.draw_line(*start, *end, axis_color, 2)
    frame.draw_cross(*start, axis_color, 7, 2)
    frame.draw_cross(*end, axis_color, 7, 2)


def draw_scale_marks(frame, raw=False):
    tick_color = image.Color.from_rgb(0, 220, 255)
    if raw:
        for cm, (x, y) in PIPE_MARKS:
            x, y = round(x), round(y)
            frame.draw_cross(x, y, tick_color, 6 if cm in MAJOR_MARKS else 4, 1)
        return

    # Place the digital scale above the physical marks so both remain visible.
    for pixel, cm in AXIS_SCALE:
        x = round(pixel)
        major = cm in MAJOR_MARKS
        frame.draw_line(x, 31 if major else 38, x, 48, tick_color, 2 if major else 1)
        if major:
            label = "0" if cm == 0 else "{:+d}".format(cm)
            frame.draw_string(x - 8, 13, label, color=tick_color, scale=0.7)


cam = camera.Camera(CAPTURE_WIDTH, CAPTURE_HEIGHT, detector.input_format())
disp = display.Display()
tracker = HybridBallTracker(detector, FRAME_WIDTH, FRAME_HEIGHT)
position_filter = AdaptiveAlphaBetaFilter()

webrtc_server = None
page_server = None
page_thread = None
lan_url_text = ""
lan_ip_check_ms = 0

def detect_lan_url(http_port, server=None):
    """Return local Wi-Fi/hotspot URL without blocking or requiring Internet access."""
    if server is not None:
        try:
            urls = server.get_urls()
            if isinstance(urls, (list, tuple)):
                for u in urls:
                    if isinstance(u, str) and "127.0.0.1" not in u and "localhost" not in u:
                        return u.replace("http://", "")
            elif isinstance(urls, str) and "127.0.0.1" not in urls:
                return urls.replace("http://", "")
        except Exception:
            pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.05)
        s.connect(("192.168.137.1", 80))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith("127."):
            return "{}:{}".format(ip, http_port)
    except Exception:
        pass
    try:
        ip = socket.gethostbyname(socket.gethostname())
        if ip and not ip.startswith("127."):
            return "{}:{}".format(ip, http_port)
    except Exception:
        pass
    return "NO WIFI"

if USE_WEBRTC:
    from maix import webrtc
    from web_recording import (
        WEB_HTTP_PORT, WEB_SIGNALING_PORT, STUN_SERVER, STREAM_BITRATE,
        start_web_page_server, stop_web_page_server,
    )
    import atexit

    stream_channel = cam.add_channel(320, 180, image.Format.FMT_YVU420SP)
    try:
        webrtc_server = webrtc.WebRTC(
            port=WEB_HTTP_PORT, bitrate=STREAM_BITRATE,
            signaling_port=WEB_SIGNALING_PORT, stun_server=STUN_SERVER,
            http_server=False,
        )
        err.check_raise(webrtc_server.bind_camera(stream_channel), "WebRTC camera bind failed")
        err.check_raise(webrtc_server.start(), "WebRTC start failed")
        page_server, page_thread = start_web_page_server()
        lan_url_text = detect_lan_url(WEB_HTTP_PORT, webrtc_server)
        print("Video and recording page:", webrtc_server.get_urls(), flush=True)
        print("Open http://{} in Chrome or Edge".format(lan_url_text), flush=True)
        def stop_video_services():
            stop_web_page_server(page_server, page_thread)
            try:
                webrtc_server.stop()
            except Exception as exc:
                print("WebRTC stop failed:", repr(exc), flush=True)
        atexit.register(stop_video_services)
    except Exception as exc:
        if page_server is not None:
            stop_web_page_server(page_server, page_thread)
        if webrtc_server is not None:
            try:
                webrtc_server.stop()
            except Exception:
                pass
        print("Video service unavailable:", repr(exc), flush=True)

print(
    "Hybrid detector v1.2: camera={}x{}, model_view={}x{}, axis={}, model={}".format(
        CAPTURE_WIDTH, CAPTURE_HEIGHT, FRAME_WIDTH, FRAME_HEIGHT,
        "preview" if CALIBRATION_PREVIEW else ("calibrated" if AXIS_CALIBRATED else "approx"),
        model_path_for_device(sys.device_name()),
    )
)

if USE_I2C:
    # I2C6 requires remapping after ALL camera and WebRTC initialization.
    configure_vision_i2c_pins()
    print('Vision link ready: I2C{} 0x{:02X}; media initialized before final pinmap'.format(
        I2C_BUS_ID, I2C_SLAVE_ADDRESS), flush=True)
else:
    print('Vision link disabled: camera-only mode', flush=True)

panel_color = image.Color.from_rgb(0, 0, 0)
panel = image.Image(FRAME_WIDTH, FRAME_HEIGHT + STATUS_HEIGHT, detector.input_format())
projection_color = image.Color.from_rgb(255, 220, 0)
source_colors = {
    "Y": image.COLOR_GREEN,                    # 原图 YOLO
    "T": image.Color.from_rgb(255, 220, 0),   # 模板跟踪
    "E": image.Color.from_rgb(0, 220, 255),   # 增强图 YOLO
    "G": image.Color.from_rgb(255, 140, 0),   # 全画面模板重定位
}
last_loop_ms = None
fps_window_start_ms = None
fps_frame_count = 0
fps_max_loop_ms = 0
fps_text = "FPS:-- MAX:--ms"
display_frame_idx = 0


while not app.need_exit():
    loop_start_ms = time.ticks_ms()
    loop_cost_ms = 0 if last_loop_ms is None else loop_start_ms - last_loop_ms
    last_loop_ms = loop_start_ms
    if SHOW_FPS and not CALIBRATION_PREVIEW:
        if fps_window_start_ms is None:
            fps_window_start_ms = loop_start_ms
        else:
            fps_frame_count += 1
            fps_max_loop_ms = max(fps_max_loop_ms, loop_cost_ms)
            elapsed_ms = loop_start_ms - fps_window_start_ms
            if elapsed_ms >= 1000:
                fps = round(1000 * fps_frame_count / elapsed_ms)
                fps_text = "FPS:{} MAX:{}ms".format(fps, fps_max_loop_ms)
                fps_window_start_ms = loop_start_ms
                fps_frame_count = 0
                fps_max_loop_ms = 0

    raw_frame = cam.read()
    if LENS_CORR_ENABLE:
        raw_frame = raw_frame.lens_corr(strength=LENS_CORR_STRENGTH)

    if CALIBRATION_PREVIEW:
        send_ball_result(False, 0.0, 0.0, 0.0, time.ticks_ms())
        draw_calibration_grid(raw_frame)
        draw_installation_axis(raw_frame, PIPE_START_PX, PIPE_END_PX)
        draw_scale_marks(raw_frame, raw=True)
        raw_frame.draw_string(8, CAPTURE_HEIGHT - 19, "CAL: check axis and nine ruler marks",
                              color=image.COLOR_WHITE, scale=0.8)
        disp.show(raw_frame)
        continue

    raw_rgb = image.image2cv(raw_frame, ensure_bgr=False, copy=False)
    strip_rgb = cv2.warpAffine(
        raw_rgb, PIPE_WARP, (FRAME_WIDTH, FRAME_HEIGHT),
        flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
    )
    # Keep strip_rgb alive until both detection and display finish.
    frame = image.cv2image(strip_rgb, bgr=False, copy=False)
    detect_start_ms = time.ticks_ms()
    now_ms = detect_start_ms
    ball, debug = tracker.process(frame, now_ms)
    detect_cost_ms = time.ticks_ms() - detect_start_ms

    # 第一时间计算位置并通过 I2C 发送，彻底与 LCD 刷屏耗时解耦。
    filtered_x = 0.0
    filtered_y = 0.0
    position_cm = 0.0
    if ball is not None:
        filtered_x, filtered_y = position_filter.update(
            ball["cx"], ball["cy"], now_ms
        )
        position_cm = position_from_marks(filtered_x, AXIS_SCALE)
        send_ball_result(
            AXIS_CALIBRATED,
            position_cm,
            position_filter.vx,
            ball["score"],
            now_ms,
        )
    else:
        position_filter.mark_missing(now_ms)
        send_ball_result(False, 0.0, 0.0, 0.0, now_ms)

    debug_print(
        "source={} detect={}ms loop={}ms".format(
            debug["source"], detect_cost_ms, loop_cost_ms
        )
    )

    display_frame_idx += 1
    if display_frame_idx < DISPLAY_DIVIDER:
        continue
    display_frame_idx = 0

    draw_installation_axis(frame, AXIS_START_PX, AXIS_END_PX)
    if AXIS_CALIBRATED:
        draw_scale_marks(frame)
    status_color = image.COLOR_RED
    status_text = "BALL LOST"
    detail_text = ""

    if ball is not None:
        projected_x, projected_y = filtered_x, AXIS_START_PX[1]
        source = ball["source"]
        box_color = source_colors.get(source, image.COLOR_GREEN)
        draw_x = max(0, int(ball["x"]))
        draw_y = max(0, int(ball["y"]))
        draw_w = max(1, min(FRAME_WIDTH - draw_x, int(ball["w"])))
        draw_h = max(1, min(FRAME_HEIGHT - draw_y, int(ball["h"])))
        frame.draw_rect(draw_x, draw_y, draw_w, draw_h, box_color, 2)
        frame.draw_cross(
            int(round(filtered_x)), int(round(filtered_y)), box_color, 9, 2
        )
        frame.draw_cross(
            int(round(projected_x)),
            int(round(projected_y)),
            projection_color,
            6,
            2,
        )

        status_color = box_color
        if AXIS_CALIBRATED:
            status_text = "BALL {:+.2f}cm {}".format(position_cm, source)
        else:
            status_text = "BALL {}  CAL REQUIRED".format(source)
        detail_text = "Q{:.2f} ".format(ball["score"])
    else:
        if not AXIS_CALIBRATED:
            status_text += "  CAL REQUIRED"

    panel.draw_image(0, 0, frame)
    panel.draw_rect(0, FRAME_HEIGHT, FRAME_WIDTH, STATUS_HEIGHT, panel_color, -1)
    panel.draw_string(8, FRAME_HEIGHT + 3, status_text, color=status_color,
                      scale=1.0, thickness=2)

    if DRAW_DEBUG:
        detail_text += "Y{} E{} T{:.2f} G{:.2f} {}ms".format(
            debug["raw_objects"], debug["enhanced_objects"], debug["template_score"],
            debug["global_template_score"], detect_cost_ms,
        )
        panel.draw_string(8, FRAME_HEIGHT + 24, detail_text,
                          color=image.COLOR_WHITE, scale=0.7)

    if SHOW_FPS:
        text_width = image.string_size(fps_text, scale=1.0, thickness=1).width()
        panel.draw_string(FRAME_WIDTH - text_width - 5, FRAME_HEIGHT + 4,
                          fps_text, color=image.COLOR_GREEN, scale=1.0)

    if USE_WEBRTC and (not lan_url_text or lan_url_text == "NO WIFI") and (now_ms - lan_ip_check_ms >= 3000):
        lan_ip_check_ms = now_ms
        lan_url_text = detect_lan_url(WEB_HTTP_PORT, webrtc_server)

    if USE_WEBRTC and lan_url_text:
        url_color = image.COLOR_GREEN if lan_url_text != "NO WIFI" else image.COLOR_RED
        panel.draw_string(230, FRAME_HEIGHT + 4, lan_url_text, color=url_color, scale=0.8)

    if USE_I2C:
        i2c_text = 'I2C {} TX{}'.format('OK' if i2c_link_ok else 'FAIL', i2c_tx_ok_count)
        i2c_color = image.COLOR_GREEN if i2c_link_ok else image.COLOR_RED
    else:
        i2c_text = 'I2C OFF'
        i2c_color = image.COLOR_WHITE
    text_width = image.string_size(i2c_text, scale=0.7, thickness=1).width()
    panel.draw_string(
        FRAME_WIDTH - text_width - 5, FRAME_HEIGHT + 24, i2c_text,
        color=i2c_color, scale=0.7,
    )
    disp.show(panel)
