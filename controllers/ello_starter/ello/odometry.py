"""Differential-drive dead reckoning plus the discrete cardinal heading (`dir_idx`)."""

import math

from .config import CFG
from .geometry import DIR_HEADING, N, angle_wrap, heading_to_cardinal


class Odometry:
    def __init__(self, hw):
        self.hw = hw
        self.x = 0.0
        self.y = 0.0
        self.dir_idx = N                    # discrete corridor direction (start = N)
        self.heading = DIR_HEADING[N]       # continuous yaw (rad)
        self.travelled = 0.0                # total path length (m)
        self._last_enc = None
        # In an axis-aligned corridor the cross-axis coordinate is constant.
        self.anchor_x = 0.0
        self.anchor_y = 0.0

    def update(self):
        l_enc, r_enc = self.hw.read_encoders()
        if self._last_enc is None:
            self._last_enc = (l_enc, r_enc)
            return
        radius = CFG.robot.wheel_radius
        dl = (l_enc - self._last_enc[0]) * radius
        dr = (r_enc - self._last_enc[1]) * radius
        self._last_enc = (l_enc, r_enc)

        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / CFG.robot.axle_length
        mid = self.heading + 0.5 * dth
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.heading = angle_wrap(self.heading + dth)
        self.travelled += abs(ds)

    # --- queries ---
    def distance_to(self, x, y):
        return math.hypot(self.x - x, self.y - y)

    def distance_from_start(self):
        return math.hypot(self.x, self.y)

    def corridor_dir(self):
        """Corridor direction: trust `dir_idx` while the yaw is near it, else the nearest cardinal."""
        if abs(angle_wrap(DIR_HEADING[self.dir_idx] - self.heading)) < CFG.motion.cardinal_lock_max:
            return self.dir_idx
        return heading_to_cardinal(self.heading)

    # --- corrections ---
    def place(self, x, y):
        self.x, self.y = x, y

    def face(self, direction):
        """Force both the discrete and continuous heading to a cardinal direction."""
        self.dir_idx = direction
        self.heading = DIR_HEADING[direction]

    def apply_axis_snap(self):
        """Hold the cross-axis coordinate at its anchor while tracking a cardinal corridor."""
        card = self.dir_idx
        if abs(angle_wrap(DIR_HEADING[card] - self.heading)) > CFG.motion.cardinal_lock_max:
            return
        if card % 2 == 0:       # travelling along world x -> y is constant
            self.y = self.anchor_y
        else:
            self.x = self.anchor_x

    def update_axis_anchor(self, new_dir):
        """Call at turn completion (robot on the intersection centre, before `dir_idx` changes)."""
        if new_dir % 2 == self.dir_idx % 2:
            return              # U-turn keeps the same corridor axis
        if new_dir % 2 == 0:
            self.anchor_y = self.y
        else:
            self.anchor_x = self.x
