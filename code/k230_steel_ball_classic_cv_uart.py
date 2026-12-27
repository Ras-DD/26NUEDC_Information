from media.sensor import *
from media.display import *
from media.media import *

import gc
import os
import time

# Camera and display.
SENSOR_ID = 2
FRAME_W = 640
FRAME_H = 480
# "LCD": official 3.1-inch LushanPi MIPI screen (ST7701).
# "IDE": CanMV IDE virtual framebuffer over USB.
# "NONE": no display, fastest control-only operation.
DISPLAY_MODE = "LCD"
ENABLE_SCREEN_DISPLAY = True
PREVIEW_EVERY_N_FRAMES = 1
SHOW_STATUS_TEXT = True
H_MIRROR = True
# Rotate the camera view vertically. This changes only top/bottom; left/right
# position and the control sign remain unchanged.
V_FLIP = True

# Physical calibration. The 25 cm PPR groove should occupy most of the image.
# Set these two values to the visible left and right ends of the 25 cm groove.
PIPE_LEFT_X = 70
PIPE_RIGHT_X = 570

# The steel ball moves on this horizontal image line. Set it after mounting
# the camera vertically over the groove. It is normally close to FRAME_H / 2.
BALL_LINE_Y = 240
ROI_HALF_HEIGHT = 48

# Fixed-installation ROI. With the camera and pipe mounted rigidly, this avoids
# full-image pipe searching and removes the car, cables, and background from
# ball detection. Values below are a starting point for the supplied picture.
# Format: (left_x, top_y, width, height), in the 640 x 480 camera image.
USE_FIXED_PIPE_ROI = True
FIXED_PIPE_RECT = (78, 175, 548, 42)

PIPE_AUTO_DETECT = False
PIPE_DETECT_EVERY_N_FRAMES = 10
PIPE_THRESHOLDS = [(58, 100, -22, 19, -23, 26)]
PIPE_SEARCH_ROI = FIXED_PIPE_RECT
PIPE_MIN_WIDTH_PX = 220
PIPE_MAX_HEIGHT_PX = 150
PIPE_MIN_ASPECT_RATIO = 4.0
PIPE_PAIR_MAX_Y_GAP = 90
PIPE_SMOOTHING = 0.70
PIPE_ROI_HEIGHT_RATIO = 0.42
SHOW_PIPE_BOX = True
SHOW_PREVIEW_SCALE = True
SCALE_Y = FRAME_H - 34

# On-screen threshold menu. Requires the 6P touch cable in addition to the
# 31P MIPI display cable. Threshold values are changed in steps of two.
ENABLE_TOUCH_MENU = True
TOUCH_DEBOUNCE_MS = 220
TOUCH_ROTATE = -1
LCD_IMAGE_X = 80
MENU_Y = 4
MENU_BUTTON_H = 28
THRESH_ENTRY_X = 500
THRESH_ENTRY_Y = 6
THRESH_ENTRY_W = 132
THRESH_ENTRY_H = 36
SLIDER_X = 140
SLIDER_W = 480
SLIDER_ROWS = (150, 235, 320)

# The balance point O. TARGET_CM=0 means the center of the groove. Set it to
# 5 or -5 for the point-to-point requirement in the contest.
TARGET_CM = 0.0
X_SIGN = 1

# Blob threshold for a dark gray steel ball on a light PPR groove.
# RGB565 thresholds use L, A, B (not RGB). Use the CanMV IDE threshold editor
# to replace this value with the range measured on your own steel ball.
BALL_THRESHOLDS = [(39, 58, -20, 45, -32, 22)]

# Expected apparent ball diameter. With a 25 cm pipe filling about 500 pixels,
# a 1 cm ball is about 20 pixels wide. Tune after the first live preview.
EXPECTED_BALL_DIAMETER_PX = 20
MIN_BALL_DIAMETER_PX = 10
MAX_BALL_DIAMETER_PX = 36
MAX_ASPECT_RATIO = 1.75
MIN_BLOB_PIXELS = 45
MIN_BLOB_AREA = 65

# Tracker settings. Keep prediction short: it removes visual/control latency
# without inventing a position after a real loss of the ball.
TRACK_ALPHA = 0.88
TRACK_BETA = 0.42
PREDICT_AHEAD_MS = 22
MAX_MISSED_FRAMES = 4

# Velocity uses a time window rather than a fixed frame count, so it remains
# correct when FPS changes. At 50-60 FPS, 100 ms spans about 5-6 frames.
VELOCITY_WINDOW_MS = 100
VELOCITY_MIN_WINDOW_MS = 55
VELOCITY_FILTER_ALPHA = 0.55
VELOCITY_RESET_GAP_MS = 250

# Acceleration is the change in the already-smoothed velocity. Its window is
# longer because acceleration is much more sensitive to image-position noise.
ACCELERATION_WINDOW_MS = 160
ACCELERATION_MIN_WINDOW_MS = 90
ACCELERATION_FILTER_ALPHA = 0.35

# UART output: when a real ball detection is available, send
# "position_cm,velocity_cm_per_s,acceleration_cm_per_s2\\n", for example
# "-5.0,12.3,-8.4\n".
# Predicted/lost frames are deliberately not transmitted to the controller.
ENABLE_UART_OUTPUT = True
UART_BAUDRATE = 115200
UART_TX_PIN = 11
UART_RX_PIN = 12
# At roughly 50-60 FPS, 5 means about 10-12 serial messages per second.
UART_EVERY_N_FRAMES = 5
# Standard LushanPi K230-CanMV USER key: GPIO53, pull-down input, high when
# pressed. Press it once to turn off the display while keeping CV and UART TX.
USER_BUTTON_PIN = 53
USER_BUTTON_PRESS_LEVEL = 1

PRINT_FPS = True
FPS_PRINT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 60


def ticks_ms():
    try:
        return time.ticks_ms()
    except AttributeError:
        return int(time.time() * 1000)


def ticks_diff(new, old):
    try:
        return time.ticks_diff(new, old)
    except AttributeError:
        return new - old


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def make_manual_pipe_rect():
    if USE_FIXED_PIPE_ROI:
        x, y, w, h = FIXED_PIPE_RECT
        x = int(clamp(x, 0, FRAME_W - 1))
        y = int(clamp(y, 0, FRAME_H - 1))
        w = int(clamp(w, 1, FRAME_W - x))
        h = int(clamp(h, 1, FRAME_H - y))
        return [x, y, w, h]

    height = max(1, ROI_HALF_HEIGHT * 2)
    top = int(clamp(BALL_LINE_Y - height // 2, 0, FRAME_H - height))
    return [PIPE_LEFT_X, top, PIPE_RIGHT_X - PIPE_LEFT_X, height]


def pipe_geometry(pipe_rect=None):
    if pipe_rect is None:
        pipe_rect = make_manual_pipe_rect()

    left = pipe_rect[0]
    right = pipe_rect[0] + pipe_rect[2]
    center_x = (left + right) / 2.0
    center_y = pipe_rect[1] + pipe_rect[3] / 2.0
    return left, right, center_x, center_y


def pixels_per_cm(pipe_rect=None):
    left, right, center_x, center_y = pipe_geometry(pipe_rect)
    return abs(right - left) / 25.0


def balance_x(pipe_rect=None):
    left, right, center_x, center_y = pipe_geometry(pipe_rect)
    return center_x


def target_x(pipe_rect=None):
    return balance_x(pipe_rect) + X_SIGN * TARGET_CM * pixels_per_cm(pipe_rect)


def image_x_to_cm(x, pipe_rect=None):
    return X_SIGN * (x - balance_x(pipe_rect)) / pixels_per_cm(pipe_rect)


class PipeLocator:
    def __init__(self):
        self.rect = make_manual_pipe_rect()
        self.auto_valid = False

    def update(self, img, frame_count):
        if not PIPE_AUTO_DETECT or frame_count % PIPE_DETECT_EVERY_N_FRAMES != 0:
            return self.rect

        detected = find_pipe_rect(img)
        if detected is None:
            return self.rect

        if self.auto_valid:
            keep = PIPE_SMOOTHING
            self.rect = [
                int(round(self.rect[i] * keep + detected[i] * (1.0 - keep)))
                for i in range(4)
            ]
        else:
            self.rect = detected
        self.auto_valid = True
        return self.rect


class ThresholdMenu:
    names = ("L-", "L+", "A-", "A+", "B-", "B+")
    limits = ((0, 100), (0, 100), (-128, 127), (-128, 127), (-128, 127), (-128, 127))

    def __init__(self):
        self.group = 0
        self.index = 0
        self.last_touch_ms = 0
        self.message = ""
        self.open = False
        self.touch_down = False
        self.last_touch = None
        self.raw_touch = None
        self.active_slider = None

    def values(self):
        if self.group == 0:
            return list(BALL_THRESHOLDS[0])
        return list(PIPE_THRESHOLDS[0])

    def group_name(self):
        return "BALL" if self.group == 0 else "PIPE"

    def active_threshold(self):
        return [tuple(self.values())]

    def apply_values(self, values):
        global BALL_THRESHOLDS
        global PIPE_THRESHOLDS
        if self.group == 0:
            BALL_THRESHOLDS = [tuple(values)]
        else:
            PIPE_THRESHOLDS = [tuple(values)]

    def change(self, delta):
        values = self.values()
        low, high = self.limits[self.index]
        values[self.index] = int(clamp(values[self.index] + delta, low, high))
        # Keep each low/high pair valid while the user adjusts it on screen.
        pair_start = self.index if self.index % 2 == 0 else self.index - 1
        pair_end = pair_start + 1
        if values[pair_start] > values[pair_end]:
            if self.index == pair_start:
                values[pair_end] = values[pair_start]
            else:
                values[pair_start] = values[pair_end]
        self.apply_values(values)
        self.message = "{} {}={}".format(self.group_name(), self.names[self.index], values[self.index])

    def slider_value_to_x(self, value, channel):
        low, high = self.limits[channel * 2]
        return int(round(SLIDER_X + (value - low) * SLIDER_W / (high - low)))

    def slider_x_to_value(self, x, channel):
        low, high = self.limits[channel * 2]
        ratio = clamp((x - SLIDER_X) / SLIDER_W, 0.0, 1.0)
        return int(round(low + ratio * (high - low)))

    def set_slider_value(self, x):
        channel, endpoint = self.active_slider
        values = self.values()
        index = channel * 2 + endpoint
        values[index] = self.slider_x_to_value(x, channel)
        pair_start = channel * 2
        pair_end = pair_start + 1
        if values[pair_start] > values[pair_end]:
            if endpoint == 0:
                values[pair_end] = values[pair_start]
            else:
                values[pair_start] = values[pair_end]
        self.index = index
        self.apply_values(values)
        self.message = "{} {}={}".format(self.group_name(), self.names[index], values[index])

    def begin_slider(self, x, y):
        for channel in range(3):
            if abs(y - SLIDER_ROWS[channel]) <= 25:
                values = self.values()
                low_x = self.slider_value_to_x(values[channel * 2], channel)
                high_x = self.slider_value_to_x(values[channel * 2 + 1], channel)
                endpoint = 0 if abs(x - low_x) <= abs(x - high_x) else 1
                self.active_slider = (channel, endpoint)
                self.set_slider_value(x)
                return True
        return False

    def handle_touch(self, x, y, now_ms, is_new):
        self.last_touch = (x, y)
        if not self.open:
            if is_new and THRESH_ENTRY_X <= x < THRESH_ENTRY_X + THRESH_ENTRY_W and THRESH_ENTRY_Y <= y < THRESH_ENTRY_Y + THRESH_ENTRY_H:
                self.open = True
                self.message = "binary preview"
                self.last_touch_ms = now_ms
            return

        if self.active_slider is not None:
            self.set_slider_value(x)
            return

        if not is_new:
            return
        if now_ms - self.last_touch_ms < TOUCH_DEBOUNCE_MS:
            return

        if self.begin_slider(x, y):
            self.last_touch_ms = now_ms
            return
        if 4 <= x < 94 and MENU_Y <= y < MENU_Y + MENU_BUTTON_H:
            self.open = False
            self.message = "normal preview"
        elif 100 <= x < 185 and MENU_Y <= y < MENU_Y + MENU_BUTTON_H:
            self.group = 0
        elif 190 <= x < 275 and MENU_Y <= y < MENU_Y + MENU_BUTTON_H:
            self.group = 1
        elif 500 <= x < 620 and MENU_Y <= y < MENU_Y + MENU_BUTTON_H:
            print("BALL_THRESHOLDS =", BALL_THRESHOLDS)
            print("PIPE_THRESHOLDS =", PIPE_THRESHOLDS)
            self.message = "printed"
        else:
            return

        self.last_touch_ms = now_ms

    def release_touch(self):
        self.touch_down = False
        self.active_slider = None


def init_touch_menu():
    if not ENABLE_TOUCH_MENU or DISPLAY_MODE != "LCD":
        return None

    try:
        from machine import TOUCH
        return TOUCH(0, rotate=TOUCH_ROTATE)
    except Exception as e:
        print("touch disabled:", e)
        return None


def poll_touch_menu(touch, menu):
    if touch is None:
        return

    try:
        points = touch.read()
        if not points:
            menu.release_touch()
            return
        point = points[0]
        raw_x = int(point.x)
        raw_y = int(point.y)
        menu.raw_touch = (raw_x, raw_y)
        x = raw_x - LCD_IMAGE_X
        y = raw_y
        if 0 <= x < FRAME_W and 0 <= y < FRAME_H:
            menu.handle_touch(x, y, ticks_ms(), not menu.touch_down)
        menu.touch_down = True
    except Exception as e:
        print("touch read failed:", e)


def draw_threshold_entry(img, menu):
    color = (255, 210, 0)
    img.draw_rectangle(THRESH_ENTRY_X, THRESH_ENTRY_Y, THRESH_ENTRY_W, THRESH_ENTRY_H, color=color, thickness=2)
    img.draw_string_advanced(THRESH_ENTRY_X + 8, THRESH_ENTRY_Y + 9, 18, "THRESH", color=color)
    if menu.raw_touch is not None:
        img.draw_string_advanced(4, 4, 14, "raw:{},{}".format(menu.raw_touch[0], menu.raw_touch[1]), color=(0, 220, 255))


def draw_threshold_menu(img, menu):
    values = menu.values()
    color = (0, 255, 0)

    buttons = (
        (4, MENU_Y, 90, MENU_BUTTON_H, "BACK"),
        (100, MENU_Y, 85, MENU_BUTTON_H, "BALL"),
        (190, MENU_Y, 85, MENU_BUTTON_H, "PIPE"),
        (500, MENU_Y, 120, MENU_BUTTON_H, "PRINT"),
    )
    for x, y, w, h, text in buttons:
        active = text == menu.group_name()
        button_color = (255, 210, 0) if active else color
        img.draw_rectangle(x, y, w, h, color=button_color, thickness=2)
        img.draw_string_advanced(x + 4, y + 5, 16, text, color=button_color)

    img.draw_string_advanced(4, 42, 16, "{}: white = matched pixels".format(menu.group_name()), color=color)

    channels = ("L", "A", "B")
    for channel in range(3):
        row_y = SLIDER_ROWS[channel]
        low_i = channel * 2
        high_i = low_i + 1
        low_x = menu.slider_value_to_x(values[low_i], channel)
        high_x = menu.slider_value_to_x(values[high_i], channel)
        selected_low = menu.active_slider == (channel, 0)
        selected_high = menu.active_slider == (channel, 1)

        img.draw_string_advanced(8, row_y - 10, 22, channels[channel], color=(255, 210, 0))
        img.draw_line(SLIDER_X, row_y, SLIDER_X + SLIDER_W, row_y, color=(180, 180, 180), thickness=2)
        img.draw_line(low_x, row_y, high_x, row_y, color=(0, 255, 0), thickness=5)
        low_color = (255, 210, 0) if selected_low else (0, 220, 255)
        high_color = (255, 210, 0) if selected_high else (255, 80, 80)
        img.draw_circle(low_x, row_y, 9, color=low_color, thickness=3)
        img.draw_circle(high_x, row_y, 9, color=high_color, thickness=3)
        value_text = "{}: {} .. {}".format(channels[channel], values[low_i], values[high_i])
        img.draw_string_advanced(SLIDER_X, row_y + 15, 18, value_text, color=(255, 255, 255))

    if menu.message:
        img.draw_string_advanced(4, 370, 16, menu.message, color=(255, 210, 0))
    if menu.raw_touch is not None:
        img.draw_string_advanced(4, 392, 14, "raw:{},{} map:{},{}".format(
            menu.raw_touch[0], menu.raw_touch[1], menu.raw_touch[0] - LCD_IMAGE_X, menu.raw_touch[1]
        ), color=(0, 220, 255))

#滤波计算位置速度等
class AlphaBetaTracker:
    def __init__(self):
        self.valid = False
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.w = EXPECTED_BALL_DIAMETER_PX
        self.h = EXPECTED_BALL_DIAMETER_PX
        self.last_ms = 0
        self.miss_count = 0
        self.predicted = False

    def update(self, measurement, now_ms):
        mx, my, mw, mh = measurement

        if not self.valid:
            self.x = float(mx)
            self.y = float(my)
            self.vx = 0.0
            self.vy = 0.0
        else:
            dt = ticks_diff(now_ms, self.last_ms)
            if dt < 1 or dt > 300:
                dt = 25

            px = self.x + self.vx * dt
            py = self.y + self.vy * dt
            ex = mx - px
            ey = my - py
            self.x = px + TRACK_ALPHA * ex
            self.y = py + TRACK_ALPHA * ey
            self.vx = self.vx + TRACK_BETA * ex / dt
            self.vy = self.vy + TRACK_BETA * ey / dt

        self.w = mw
        self.h = mh
        self.last_ms = now_ms
        self.valid = True
        self.miss_count = 0
        self.predicted = False

    def miss(self, now_ms):
        if not self.valid:
            return False

        dt = ticks_diff(now_ms, self.last_ms)
        if dt < 1 or dt > 300:
            dt = 25

        self.x = self.x + self.vx * dt
        self.y = self.y + self.vy * dt
        self.last_ms = now_ms
        self.miss_count += 1
        self.predicted = True

        if self.miss_count > MAX_MISSED_FRAMES:
            self.valid = False
            self.predicted = False
        return self.valid

    def output(self):
        if not self.valid:
            return None
        return (
            self.x + self.vx * PREDICT_AHEAD_MS,
            self.y + self.vy * PREDICT_AHEAD_MS,
            self.w,
            self.h,
        )


class WindowVelocityEstimator:
    """Estimate filtered velocity (cm/s) and acceleration (cm/s^2)."""
    def __init__(self):
        self.samples = []
        self.velocity_samples = []
        self.velocity_cm_s = 0.0
        self.acceleration_cm_s2 = 0.0
        self.valid = False
        self.acceleration_valid = False
        self.last_ms = 0

    def reset(self):
        self.samples = []
        self.velocity_samples = []
        self.velocity_cm_s = 0.0
        self.acceleration_cm_s2 = 0.0
        self.valid = False
        self.acceleration_valid = False
        self.last_ms = 0

    def update(self, position_cm, now_ms):
        if self.last_ms and ticks_diff(now_ms, self.last_ms) > VELOCITY_RESET_GAP_MS:
            self.reset()

        self.samples.append((now_ms, position_cm))
        self.last_ms = now_ms

        # Keep the oldest sample just outside the window. It gives a useful
        # multi-frame baseline without assuming a particular camera FPS.
        while (len(self.samples) > 2 and
               ticks_diff(now_ms, self.samples[1][0]) > VELOCITY_WINDOW_MS):
            self.samples.pop(0)

        if len(self.samples) < 2:
            return self.velocity_cm_s, self.acceleration_cm_s2

        start_ms, start_cm = self.samples[0]
        dt_ms = ticks_diff(now_ms, start_ms)
        if dt_ms < VELOCITY_MIN_WINDOW_MS:
            return self.velocity_cm_s, self.acceleration_cm_s2

        raw_velocity = (position_cm - start_cm) * 1000.0 / dt_ms
        if not self.valid:
            self.velocity_cm_s = raw_velocity
            self.valid = True
        else:
            alpha = VELOCITY_FILTER_ALPHA
            self.velocity_cm_s += alpha * (raw_velocity - self.velocity_cm_s)

        self.velocity_samples.append((now_ms, self.velocity_cm_s))
        while (len(self.velocity_samples) > 2 and
               ticks_diff(now_ms, self.velocity_samples[1][0]) > ACCELERATION_WINDOW_MS):
            self.velocity_samples.pop(0)

        if len(self.velocity_samples) >= 2:
            start_ms, start_velocity = self.velocity_samples[0]
            acceleration_dt_ms = ticks_diff(now_ms, start_ms)
            if acceleration_dt_ms >= ACCELERATION_MIN_WINDOW_MS:
                raw_acceleration = (
                    (self.velocity_cm_s - start_velocity) * 1000.0 /
                    acceleration_dt_ms
                )
                if not self.acceleration_valid:
                    self.acceleration_cm_s2 = raw_acceleration
                    self.acceleration_valid = True
                else:
                    alpha = ACCELERATION_FILTER_ALPHA
                    self.acceleration_cm_s2 += alpha * (
                        raw_acceleration - self.acceleration_cm_s2
                    )

        return self.velocity_cm_s, self.acceleration_cm_s2

    def miss(self, now_ms):
        if self.last_ms and ticks_diff(now_ms, self.last_ms) > VELOCITY_RESET_GAP_MS:
            self.reset()
        return self.velocity_cm_s, self.acceleration_cm_s2


def make_uart():
    if not ENABLE_UART_OUTPUT:
        return None

    try:
        from machine import FPIOA
        from machine import UART

        fpioa = FPIOA()
        fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
        fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
        return UART(
            UART.UART2,
            baudrate=UART_BAUDRATE,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE,
        )
    except Exception as e:
        print("uart init failed:", e)
        return None


def rect_union(a, b):
    left = min(a[0], b[0])
    top = min(a[1], b[1])
    right = max(a[0] + a[2], b[0] + b[2])
    bottom = max(a[1] + a[3], b[1] + b[3])
    return [left, top, right - left, bottom - top]


def x_overlap(a, b):
    left = max(a[0], b[0])
    right = min(a[0] + a[2], b[0] + b[2])
    return max(0, right - left)


def pipe_candidate_score(rect):
    w = rect[2]
    h = rect[3]
    if h <= 0:
        return -1000000
    aspect = w / h
    return w * 2.0 + aspect * 30.0 - abs(h - 60) * 2.0


def find_pipe_rect(img):
    blobs = img.find_blobs(
        PIPE_THRESHOLDS,
        roi=PIPE_SEARCH_ROI,
        x_stride=4,
        y_stride=2,
        pixels_threshold=80,
        area_threshold=100,
        merge=False,
    )

    strips = []
    for blob in blobs:
        rect = [blob.x(), blob.y(), blob.w(), blob.h()]
        if rect[2] < PIPE_MIN_WIDTH_PX or rect[3] <= 0:
            continue
        if rect[3] > PIPE_MAX_HEIGHT_PX:
            continue
        if rect[2] / rect[3] < PIPE_MIN_ASPECT_RATIO:
            continue
        strips.append(rect)

    best = None
    best_score = None

    # A white PPR groove often appears as two long bright edge strips. Combine
    # a compatible upper/lower pair into one pipe rectangle.
    for i in range(len(strips)):
        for j in range(i + 1, len(strips)):
            a = strips[i]
            b = strips[j]
            overlap = x_overlap(a, b)
            if overlap < min(a[2], b[2]) * 0.60:
                continue
            ay = a[1] + a[3] // 2
            by = b[1] + b[3] // 2
            if abs(ay - by) > PIPE_PAIR_MAX_Y_GAP:
                continue
            merged = rect_union(a, b)
            if merged[3] > PIPE_MAX_HEIGHT_PX:
                continue
            score = pipe_candidate_score(merged) + overlap
            if best is None or score > best_score:
                best = merged
                best_score = score

    for rect in strips:
        score = pipe_candidate_score(rect)
        if best is None or score > best_score:
            best = rect
            best_score = score

    return best


def ball_search_roi(pipe_rect):
    left, right, center_x, center_y = pipe_geometry(pipe_rect)
    half_height = int(clamp(pipe_rect[3] * PIPE_ROI_HEIGHT_RATIO, 12, ROI_HALF_HEIGHT))
    x = int(clamp(left, 0, FRAME_W - 1))
    y = int(clamp(center_y - half_height, 0, FRAME_H - 1))
    w = int(clamp(right - x, 1, FRAME_W - x))
    h = int(clamp(half_height * 2, 1, FRAME_H - y))
    return (x, y, w, h), center_y


def find_ball_blob(img, tracker, pipe_rect):
    roi, line_y = ball_search_roi(pipe_rect)

    blobs = img.find_blobs(
        BALL_THRESHOLDS,
        roi=roi,
        x_stride=2,
        y_stride=1,
        pixels_threshold=MIN_BLOB_PIXELS,
        area_threshold=MIN_BLOB_AREA,
        merge=True,
        margin=2,
    )

    reference_x = tracker.x if tracker.valid else target_x(pipe_rect)
    best = None
    best_score = None

    for blob in blobs:
        x = blob.x()
        y = blob.y()
        w = blob.w()
        h = blob.h()
        cx = blob.cx()
        cy = blob.cy()

        if w < MIN_BALL_DIAMETER_PX or h < MIN_BALL_DIAMETER_PX:
            continue
        if w > MAX_BALL_DIAMETER_PX or h > MAX_BALL_DIAMETER_PX:
            continue

        min_side = min(w, h)
        max_side = max(w, h)
        if min_side <= 0 or max_side / min_side > MAX_ASPECT_RATIO:
            continue

        # A real ball is close to the groove center line, nearly round, close
        # to the known diameter, and usually close to the last accepted ball.
        size_error = abs((w + h) / 2.0 - EXPECTED_BALL_DIAMETER_PX)
        shape_error = abs(w - h)
        line_error = abs(cy - line_y)
        motion_error = abs(cx - reference_x)
        score = (
            blob.pixels() * 0.12
            - size_error * 3.0
            - shape_error * 4.0
            - line_error * 2.0
            - motion_error * 0.16
        )

        if best is None or score > best_score:
            best = (cx, cy, w, h, x, y)
            best_score = score

    return best, roi


def get_control_result(tracker, pipe_rect):
    out = tracker.output()
    if out is None:
        return None

    x, y, w, h = out
    x = int(round(x))
    y = int(round(y))
    pos_cm = image_x_to_cm(x, pipe_rect)
    error_cm = pos_cm - TARGET_CM
    return x, y, int(round(w)), int(round(h)), pos_cm, error_cm


def draw_preview_scale(img, pipe_rect, result):
    left, right, center_x, center_y = pipe_geometry(pipe_rect)
    left = int(left)
    right = int(right)
    center_x = int(round(center_x))
    scale_y = int(clamp(SCALE_Y, 18, FRAME_H - 18))
    px_per_cm = pixels_per_cm(pipe_rect)

    img.draw_line(left, scale_y, right, scale_y, color=(220, 220, 220), thickness=1)
    for cm in range(-12, 13):
        x = int(round(center_x + X_SIGN * cm * px_per_cm))
        if x < left or x > right:
            continue
        major = cm % 5 == 0
        tick = 12 if major else 6
        img.draw_line(x, scale_y - tick // 2, x, scale_y + tick // 2, color=(220, 220, 220), thickness=1)

    img.draw_string_advanced(left, scale_y - 30, 16, "-12.5", color=(220, 220, 220))
    img.draw_string_advanced(center_x - 5, scale_y - 30, 16, "0", color=(220, 220, 220))
    img.draw_string_advanced(right - 38, scale_y - 30, 16, "+12.5", color=(220, 220, 220))
    img.draw_line(center_x, scale_y - 13, center_x, scale_y + 13, color=(255, 0, 0), thickness=2)

    if result is not None:
        x = result[0]
        img.draw_circle(x, scale_y, 6, color=(0, 255, 0), thickness=2)
        img.draw_cross(x, scale_y, color=(0, 255, 0), size=8, thickness=2)


def draw_overlay(img, tracker, pipe_rect, roi, measured, result, velocity_cm_s, acceleration_cm_s2):
    left, right, center_x, center_y = pipe_geometry(pipe_rect)
    bx = int(round(center_x))
    tx = int(round(target_x(pipe_rect)))
    line_y = int(round(center_y))

    # Yellow: detected pipe. Blue: ball ROI inside the pipe. Red: target O.
    if SHOW_PIPE_BOX:
        img.draw_rectangle(tuple(pipe_rect), color=(255, 210, 0), thickness=2)
        img.draw_line(int(left), line_y, int(right), line_y, color=(0, 220, 255), thickness=1)
    img.draw_rectangle(roi, color=(0, 70, 255), thickness=1)
    img.draw_line(int(left), line_y, int(right), line_y, color=(0, 70, 255), thickness=1)
    img.draw_line(bx, 0, bx, FRAME_H - 1, color=(255, 0, 0), thickness=1)
    img.draw_cross(tx, line_y, color=(255, 0, 0), size=14, thickness=2)

    if SHOW_PREVIEW_SCALE:
        draw_preview_scale(img, pipe_rect, result)

    if result is None:
        if SHOW_STATUS_TEXT:
            text_y = 72 if ENABLE_TOUCH_MENU and DISPLAY_MODE == "LCD" else 2
            img.draw_string_advanced(2, text_y, 20, "BALL: LOST", color=(255, 0, 0))
        return

    x, y, w, h, pos_cm, error_cm = result
    left = int(clamp(x - w // 2, 0, FRAME_W - 1))
    top = int(clamp(y - h // 2, 0, FRAME_H - 1))
    w = int(clamp(w, 1, FRAME_W - left))
    h = int(clamp(h, 1, FRAME_H - top))

    color = (0, 255, 0) if measured else (255, 210, 0)
    img.draw_rectangle(left, top, w, h, color=color, thickness=2)
    img.draw_cross(x, y, color=color, size=12, thickness=2)
    img.draw_line(tx, line_y, x, y, color=color, thickness=2)

    if SHOW_STATUS_TEXT:
        status = "M" if measured else "P"
        label = "{} p:{:.1f} v:{:.1f} a:{:.1f}".format(
            status, pos_cm, velocity_cm_s, acceleration_cm_s2
        )
        text_y = 72 if ENABLE_TOUCH_MENU and DISPLAY_MODE == "LCD" else 2
        img.draw_string_advanced(2, text_y, 20, label, color=color)


def send_uart_motion(uart, candidate, tracker, pipe_rect, velocity_cm_s, acceleration_cm_s2, frame_count):
    """Send filtered position, velocity, and acceleration to one decimal."""
    if (uart is None or candidate is None or not tracker.valid or pipe_rect is None or
            frame_count % UART_EVERY_N_FRAMES != 0):
        return

    # tracker.x is the current filtered position, not the future predicted
    # display point. The pipe center maps to 0 cm.
    position_cm = image_x_to_cm(tracker.x, pipe_rect)
    text = "{:.1f},{:.1f},{:.1f}\n".format(
        position_cm, velocity_cm_s, acceleration_cm_s2
    )

    try:
        uart.write(text)
    except Exception as e:
        print("uart write failed:", e)


def init_screen_off_button():
    """Configure the standard LushanPi K230 USER key as a GPIO input."""
    try:
        from machine import FPIOA
        from machine import Pin

        fpioa = FPIOA()
        gpio_function = getattr(FPIOA, "GPIO{}".format(USER_BUTTON_PIN))
        fpioa.set_function(USER_BUTTON_PIN, gpio_function)
        return Pin(USER_BUTTON_PIN, Pin.IN, Pin.PULL_DOWN)
    except Exception as e:
        print("USER button init failed:", e)
        return None


def screen_off_button_pressed(button):
    if button is None:
        return False
    try:
        return button.value() == USER_BUTTON_PRESS_LEVEL
    except Exception as e:
        print("USER button read failed:", e)
        return False


def init_camera():
    sensor = Sensor(id=SENSOR_ID, width=FRAME_W, height=FRAME_H)
    sensor.reset()
    sensor.set_framesize(chn=CAM_CHN_ID_0, width=FRAME_W, height=FRAME_H)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    sensor.set_hmirror(H_MIRROR)
    sensor.set_vflip(V_FLIP)

    display_started = ENABLE_SCREEN_DISPLAY and DISPLAY_MODE != "NONE"
    if display_started:
        if DISPLAY_MODE == "LCD":
            # Official 3.1-inch MIPI LCD, native resolution 800x480.
            Display.init(Display.ST7701, width=800, height=480, to_ide=False)
        elif DISPLAY_MODE == "IDE":
            Display.init(Display.VIRT, width=FRAME_W, height=FRAME_H, fps=60, to_ide=True)
        else:
            raise ValueError("DISPLAY_MODE must be LCD, IDE, or NONE")

    MediaManager.init()
    sensor.run()
    return sensor, display_started


def main():
    sensor = None
    display_started = False
    uart = None
    screen_off_button = None
    touch = None
    tracker = AlphaBetaTracker()
    velocity_estimator = WindowVelocityEstimator()
    pipe_locator = PipeLocator()
    threshold_menu = ThresholdMenu()
    frame_count = 0
    fps_count = 0
    last_fps_ms = ticks_ms()

    try:
        sensor, display_started = init_camera()
        uart = make_uart()
        screen_off_button = init_screen_off_button()
        touch = init_touch_menu()
        print("steel ball classic CV started")
        print("manual px/cm:", round(pixels_per_cm(), 2), "target cm:", TARGET_CM)

        while True:
            os.exitpoint()
            now_ms = ticks_ms()
            if display_started and screen_off_button_pressed(screen_off_button):
                # Stop only the display pipeline. Detection, tracking, and
                # serial motion output below remain active.
                try:
                    Display.deinit()
                except Exception as e:
                    print("screen deinit failed:", e)
                display_started = False
                print("screen turned off by USER button")
            poll_touch_menu(touch, threshold_menu)
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            pipe_rect = pipe_locator.update(img, frame_count)
            candidate, roi = find_ball_blob(img, tracker, pipe_rect)
            measured = candidate is not None
            if measured:
                tracker.update(candidate[:4], now_ms)
                # Use the alpha-beta filtered current position as the input to
                # the multi-frame velocity estimator. It reduces blob jitter.
                velocity_cm_s, acceleration_cm_s2 = velocity_estimator.update(
                    image_x_to_cm(tracker.x, pipe_rect), now_ms
                )
            else:
                tracker.miss(now_ms)
                velocity_cm_s, acceleration_cm_s2 = velocity_estimator.miss(now_ms)

            result = get_control_result(tracker, pipe_rect)
            if display_started:
                if ENABLE_TOUCH_MENU and DISPLAY_MODE == "LCD":
                    if threshold_menu.open:
                        # Detection above used the original frame. Transform
                        # this display frame only, matching IDE white=target.
                        img.binary(threshold_menu.active_threshold())
                        draw_threshold_menu(img, threshold_menu)
                    else:
                        draw_overlay(
                            img, tracker, pipe_rect, roi, measured, result,
                            velocity_cm_s, acceleration_cm_s2
                        )
                        draw_threshold_entry(img, threshold_menu)
                else:
                    draw_overlay(
                        img, tracker, pipe_rect, roi, measured, result,
                        velocity_cm_s, acceleration_cm_s2
                    )
                if frame_count % PREVIEW_EVERY_N_FRAMES == 0:
                    if DISPLAY_MODE == "LCD":
                        # Center the 640x480 detection frame on the 800x480 LCD.
                        Display.show_image(img, x=80, y=0)
                    else:
                        Display.show_image(img)
            # Only a current-frame detection is sent. Tracker-only predicted
            # results remain visible on screen but never drive the controller.
            send_uart_motion(
                uart, candidate, tracker, pipe_rect, velocity_cm_s,
                acceleration_cm_s2, frame_count
            )

            frame_count += 1
            fps_count += 1
            if PRINT_FPS:
                elapsed = ticks_diff(now_ms, last_fps_ms)
                if elapsed >= FPS_PRINT_INTERVAL_MS:
                    print(
                        "fps:",
                        round(fps_count * 1000 / elapsed, 1),
                        "valid:",
                        tracker.valid,
                        "pipe:",
                        "auto" if pipe_locator.auto_valid else "manual",
                        "miss:",
                        tracker.miss_count,
                    )
                    fps_count = 0
                    last_fps_ms = now_ms

            if frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()

    except KeyboardInterrupt:
        print("stopped")
    except BaseException as e:
        print("error:", e)
    finally:
        if sensor is not None:
            sensor.stop()
        if display_started:
            Display.deinit()
        if touch is not None:
            touch.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()


if __name__ == "__main__":
    main()
