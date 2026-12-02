"""Front obstacle sensor: median filter plus the three escalating thresholds."""

import math
from collections import deque

from ..config import CFG


class ObstacleDetector:
    def __init__(self, hw):
        self.hw = hw
        self._buf = deque(maxlen=CFG.obstacle.median_window)
        self.value = 0.0        # filtered reading
        self.hits = 0           # consecutive frames at/above the mid-path threshold

    def update(self):
        v = self.hw.read_front()
        self._buf.append(v if math.isfinite(v) else 0.0)
        s = sorted(self._buf)
        self.value = s[len(s) // 2]
        self.hits = self.hits + 1 if self.value >= CFG.obstacle.mid_path else 0

    @property
    def confirmed(self):
        """Obstacle seen for enough consecutive frames to trigger a hard stop + U-turn."""
        return self.hits >= CFG.obstacle.confirm_steps

    @property
    def slowing(self):
        return self.value >= CFG.obstacle.slowdown

    @property
    def blocks_entry(self):
        return self.value >= CFG.obstacle.pre_entry

    def reset_hits(self):
        self.hits = 0

    def reset(self):
        """Forget history (after a turn the sensor is looking at a new scene)."""
        self._buf.clear()
        self.hits = 0
