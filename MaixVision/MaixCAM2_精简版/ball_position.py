"""钢珠像素位置换算和低延时 alpha-beta 滤波。"""

import math


def project_onto_axis(point, axis_start, axis_end):
    px, py = point
    x0, y0 = axis_start
    x1, y1 = axis_end
    dx = x1 - x0
    dy = y1 - y0
    length_squared = dx * dx + dy * dy
    if length_squared <= 0:
        raise ValueError("calibration endpoints must be different")
    ratio = ((px - x0) * dx + (py - y0) * dy) / float(length_squared)
    projected_x = x0 + ratio * dx
    projected_y = y0 + ratio * dy
    return ratio, math.hypot(px - projected_x, py - projected_y)


def axis_point(ratio, axis_start, axis_end):
    x0, y0 = axis_start
    x1, y1 = axis_end
    return x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)


def position_from_pixel(point, axis_start, axis_end, start_cm, end_cm):
    if start_cm == end_cm:
        raise ValueError("physical calibration positions must be different")
    ratio, distance = project_onto_axis(point, axis_start, axis_end)
    return start_cm + ratio * (end_cm - start_cm), ratio, distance


def pipe_view_transform(axis_start, axis_end, width, height, side_margin=16):
    """Return the source-to-model affine transform and horizontal endpoints."""
    x0, y0 = axis_start
    x1, y1 = axis_end
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    max_span = width - 1 - 2 * side_margin
    if length < 1 or max_span < 1 or height < 1:
        raise ValueError("invalid pipe endpoints or model view size")

    # Keep the original pixel scale as closely as possible; only shrink long
    # tracks to fit. Use one scale for both axes so the ball stays round.
    span = min(round(length), max_span)
    left = (width - 1 - span) // 2
    center_y = height // 2
    a, b = span * dx / (length * length), span * dy / (length * length)
    matrix = (
        (a, b, left - a * x0 - b * y0),
        (-b, a, center_y + b * x0 - a * y0),
    )
    return matrix, (left, center_y), (left + span, center_y)


def build_axis_scale(marks, warp_x, width, capture_width, capture_height):
    """Project ruler marks to detector x and validate the calibration table."""
    a, b, offset = warp_x
    scale = []
    for cm, (x, y) in marks:
        if not math.isfinite(cm) or not (0 <= x < capture_width and 0 <= y < capture_height):
            raise ValueError("invalid ruler mark")
        pixel = a * x + b * y + offset
        if not 0 <= pixel < width:
            raise ValueError("ruler mark is outside the model view")
        if scale and (pixel <= scale[-1][0] or cm <= scale[-1][1]):
            raise ValueError("ruler marks must increase in both x and centimeters")
        scale.append((pixel, cm))
    if len(scale) < 2:
        raise ValueError("at least two ruler marks are required")
    return tuple(scale)


def position_from_marks(x, scale):
    """Interpolate between ruler marks; extrapolate past the end groups."""
    if x < scale[0][0]:
        left, right = scale[0], scale[min(2, len(scale) - 1)]
    elif x > scale[-1][0]:
        left, right = scale[max(0, len(scale) - 3)], scale[-1]
    else:
        for left, right in zip(scale, scale[1:]):
            if x <= right[0]:
                break
    x0, cm0 = left
    x1, cm1 = right
    return cm0 + (x - x0) * (cm1 - cm0) / (x1 - x0)


class AdaptiveAlphaBetaFilter:
    def __init__(self, reset_ms=250):
        self.reset_ms = reset_ms
        self.reset()

    def reset(self):
        self.x = None
        self.y = None
        self.vx = 0.0
        self.vy = 0.0
        self.last_ms = None

    def update(self, measured_x, measured_y, now_ms):
        if self.x is None:
            self.x = float(measured_x)
            self.y = float(measured_y)
            self.last_ms = now_ms
            return self.x, self.y

        dt = max(0.005, min(0.100, (now_ms - self.last_ms) * 0.001))
        predicted_x = self.x + self.vx * dt
        predicted_y = self.y + self.vy * dt
        error_x = measured_x - predicted_x
        error_y = measured_y - predicted_y
        error = math.hypot(error_x, error_y)
        motion = min(1.0, error / 10.0) ** 2
        alpha = 0.20 + (0.95 - 0.20) * motion
        beta = 0.01 + (0.12 - 0.01) * motion
        self.x = predicted_x + alpha * error_x
        self.y = predicted_y + alpha * error_y
        self.vx += beta * error_x / dt
        self.vy += beta * error_y / dt
        self.last_ms = now_ms
        return self.x, self.y

    def mark_missing(self, now_ms):
        if self.last_ms is not None and now_ms - self.last_ms >= self.reset_ms:
            self.reset()


def validate_calibration(axis_start, axis_end, start_cm, end_cm, width, height):
    if width <= 0 or height <= 0:
        raise ValueError("image dimensions must be positive")
    for point in (axis_start, axis_end):
        if not (0 <= point[0] < width and 0 <= point[1] < height):
            raise ValueError("calibration point is outside the image")
    position_from_pixel(axis_start, axis_start, axis_end, start_cm, end_cm)
