"""In-place rotation toward a target yaw (the one implementation behind every turn and sweep)."""

from ..config import CFG
from ..geometry import angle_wrap, clamp


class Rotator:
    def __init__(self, hw, odo):
        self.hw = hw
        self.odo = odo

    def error_to(self, target_heading):
        return angle_wrap(target_heading - self.odo.heading)

    def within_tolerance(self, err):
        return abs(err) <= CFG.motion.turn_tolerance

    def spin(self, err, max_speed=None):
        """Spin in place toward a signed yaw error (positive = counter-clockwise)."""
        motion = CFG.motion
        w = clamp(motion.turn_gain * abs(err), motion.turn_min_speed, max_speed or motion.turn_max_speed)
        w = w if err > 0 else -w
        self.hw.set_wheels(-w, w)

    def sweep_toward(self, target_heading, offset):
        """Spin slowly toward `target_heading + offset`. Returns True once there (no wheel command issued)."""
        err = self.error_to(angle_wrap(target_heading + offset))
        if abs(err) > CFG.motion.turn_tolerance:
            self.spin(err, CFG.motion.sweep_max_speed)
            return False
        return True
