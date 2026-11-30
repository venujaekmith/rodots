from collections import deque
import math

from utils import LINE_FRACTION, START_BOX_RADIUS


def has_split_clusters(bits):
    """Return True when active IR bits contain two separate line clusters."""
    transitions = 0
    prev = False
    for bit in bits:
        if bit and not prev:
            transitions += 1
        prev = bit
    return transitions >= 2


def classify_rgb(r, g, b):
    top = max(r, g, b)
    low = min(r, g, b)
    if top < 45.0 or (top - low) / top <= 0.20:
        return None
    rn, gn, bn = r / top, g / top, b / top
    if rn > 0.78 and gn > 0.55 and bn < 0.48 and top >= 125.0 and abs(rn - gn) < 0.42:
        return "YELLOW"
    if rn > 0.72 and top >= 150.0 and rn > gn * 1.18 and rn > bn * 1.25:
        return "RED"
    if gn > 0.68 and top >= 125.0 and gn > rn * 1.12 and gn > bn * 1.12:
        return "GREEN"
    if bn > 0.62 and top >= 125.0 and bn > rn * 1.08 and bn > gn * 1.08:
        return "BLUE"
    return None


class SensorProcessor:
    def __init__(self):
        self.black_ref = 100.0
        self.ground_ref = 285.0
        self.ir_threshold = 165.0
        self.ground_calibrated = False
        self.front_buf = deque(maxlen=3)

    def read_ir_valid(self, values):
        return [
            value if (math.isfinite(value) and value > 1.0) else float("nan")
            for value in values
        ]

    def calibrate_initial(self, samples):
        valid = sorted(value for row in samples for value in row if math.isfinite(value))
        if len(valid) >= 7:
            self.black_ref = valid[0]
            self.ground_ref = valid[len(valid) // 2]
            self.ir_threshold = self.black_ref + LINE_FRACTION * (self.ground_ref - self.black_ref)

    def refine_ground_calibration(self, values, bits, on_pad, x, y):
        if self.ground_calibrated or on_pad or math.hypot(x, y) < START_BOX_RADIUS:
            return
        if sum(bits) in (1, 2):
            off_line = [value for value, bit in zip(values, bits) if not bit and math.isfinite(value)]
            if len(off_line) >= 4:
                self.ground_ref = sorted(off_line)[len(off_line) // 2]
                self.ir_threshold = self.black_ref + LINE_FRACTION * (self.ground_ref - self.black_ref)
                self.ground_calibrated = True

    def get_line_bits(self, values):
        return [math.isfinite(value) and (value <= self.ir_threshold) for value in values]

    def read_front_median(self, value):
        self.front_buf.append(value if math.isfinite(value) else 0.0)
        readings = sorted(self.front_buf)
        return readings[len(readings) // 2]

    def reset_front_filter(self):
        self.front_buf.clear()

    def detect_pad_color(self, camera_samples):
        for sample in camera_samples:
            if sample is None:
                continue
            color = classify_rgb(*sample)
            if color is not None:
                return color
        return None
