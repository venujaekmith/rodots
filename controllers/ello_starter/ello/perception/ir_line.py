"""IR line sensing: threshold calibration, line bits, and the weighted line error."""

import math

from ..config import CFG
from ..geometry import clamp


def line_error(bits):
    """Weighted line position (negative = line on the robot's left), or None if no usable line.

    "No usable line" means zero sensors on, or more than `max_line_sensors` (a wide blob, not a line).
    """
    count = sum(bits)
    if count == 0 or count > CFG.ir.max_line_sensors:
        return None
    return sum(w for w, b in zip(CFG.robot.ir_weights, bits) if b) / count


class IRLine:
    def __init__(self, hw):
        self.hw = hw
        self.black_ref = CFG.ir.black_ref
        self.ground_ref = CFG.ir.ground_ref
        self.threshold = CFG.ir.default_threshold
        self.ground_calibrated = False
        self._samples = []

    def read(self):
        return self.hw.read_ir()

    def bits(self, vals):
        return [math.isfinite(v) and (v <= self.threshold) for v in vals]

    # --- calibration ---
    def collect_calibration(self, vals):
        """Feed start-up samples. Returns True while still sampling (robot must stay still)."""
        if len(self._samples) >= CFG.ir.calibration_steps:
            return False
        self._samples.append(vals)
        if len(self._samples) == CFG.ir.calibration_steps:
            self._calibrate_initial()
        return True

    def _calibrate_initial(self):
        valid = sorted(v for row in self._samples for v in row if math.isfinite(v))
        if len(valid) >= CFG.ir.min_calibration_samples:
            self.black_ref = valid[0]
            box_floor = valid[len(valid) // 2]
            self._set_threshold(CFG.ir.initial_box_fraction, box_floor)

    def refine_ground(self, vals, bits, on_pad, dist_from_start):
        """Re-estimate the threshold from real arena floor once we have left the start box."""
        if self.ground_calibrated or on_pad or dist_from_start < CFG.mission.start_box_radius:
            return
        if sum(bits) in (1, 2):
            off_line = [v for v, b in zip(vals, bits) if not b and math.isfinite(v)]
            if len(off_line) >= 4:
                self.ground_ref = sorted(off_line)[len(off_line) // 2]
                self._set_threshold(CFG.ir.floor_line_fraction, self.ground_ref)
                self.ground_calibrated = True

    def _set_threshold(self, fraction, floor):
        raw = self.black_ref + fraction * (floor - self.black_ref)
        self.threshold = clamp(raw, CFG.ir.threshold_min, CFG.ir.threshold_max)
