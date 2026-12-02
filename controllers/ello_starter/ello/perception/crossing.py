"""Junction (crossing) detection from the IR array.

Two phases share one set of counters:
  watch()      while FOLLOWing: wait for a contiguous crossbar to appear;
  accumulate() while in APPROACH: keep sampling until the axle is over the centre, then resolve()
               which exits (left / straight / right) the crossing really has.
"""

from dataclasses import dataclass
from typing import List

from ..config import CFG
from ..geometry import turn_back, turn_left, turn_right


@dataclass(frozen=True)
class CrossingScan:
    has_left: bool
    has_straight: bool
    has_right: bool

    def exits(self, arrival_dir):
        """Absolute cardinal exits implied by this scan for a robot that arrived heading `arrival_dir`."""
        entry_dir = turn_back(arrival_dir)
        avail = [entry_dir]
        if self.has_left:
            avail.append(turn_left(arrival_dir))
        if self.has_straight:
            avail.append(arrival_dir)
        if self.has_right:
            avail.append(turn_right(arrival_dir))
        avail = list(dict.fromkeys(avail))
        return Exits(arrival_dir, entry_dir, avail, [d for d in avail if d != entry_dir])


@dataclass
class Exits:
    arrival_dir: int
    entry_dir: int
    avail_dirs: List[int]       # every open direction, including the way we came in
    outgoing: List[int]         # open directions excluding the way we came in

    @property
    def is_pass_through(self):
        """No perpendicular exits: just a straight bit of corridor."""
        return not self.outgoing or (len(self.outgoing) == 1 and self.outgoing[0] == self.arrival_dir)

    @property
    def is_corner(self):
        return len(self.outgoing) == 1

    @property
    def is_multiway(self):
        return len(self.outgoing) >= 2


class CrossingDetector:
    CLEARED_NEVER = -10.0

    def __init__(self):
        self.outer_votes = 0
        self.left_hits = 0
        self.right_hits = 0
        self.straight_hits = 0
        self.approach_start_dist = 0.0
        self.last_turn_dist = self.CLEARED_NEVER

    # --- turn cooldown (don't re-detect the crossing we just turned on) ---
    def mark_turn(self, travelled):
        self.last_turn_dist = travelled

    def clear_cooldown(self):
        self.last_turn_dist = self.CLEARED_NEVER

    # --- FOLLOW phase ---
    def watch(self, bits, travelled, on_pad):
        """True once a crossbar has been seen for enough consecutive frames (and APPROACH should begin)."""
        cfg = CFG.crossing
        cleared = (travelled - self.last_turn_dist) >= cfg.cooldown_dist
        pad_covers_bar = on_pad and sum(bits) >= cfg.pad_cover_sensors

        left_bar = bits[0] and bits[1] and (bits[2] or bits[3])
        right_bar = bits[6] and bits[5] and (bits[4] or bits[3])
        full_bar = sum(bits) >= cfg.full_bar_sensors

        if cleared and not pad_covers_bar and (left_bar or right_bar or full_bar):
            self.outer_votes += 1
            if left_bar:
                self.left_hits += 1
            if right_bar:
                self.right_hits += 1
        else:
            self.outer_votes = 0
            self.left_hits = 0
            self.right_hits = 0

        if self.outer_votes >= cfg.outer_confirm_steps:
            self.outer_votes = 0
            self.straight_hits = 0
            self.approach_start_dist = travelled
            return True
        return False

    # --- APPROACH phase ---
    def accumulate(self, bits, travelled):
        """Sample one frame. Returns True once the axle has reached the crossing centre."""
        cfg = CFG.crossing
        dist_in = travelled - self.approach_start_dist
        if dist_in <= cfg.crossbar_window_end:
            if bits[0] and (bits[1] or bits[2]):
                self.left_hits += 1
            if bits[6] and (bits[5] or bits[4]):
                self.right_hits += 1
        if dist_in >= cfg.straight_window_start and any(bits[2:5]):
            self.straight_hits += 1
        return dist_in >= cfg.clear_dist

    def resolve(self):
        """Turn the accumulated hits into a CrossingScan and reset the counters."""
        cfg = CFG.crossing
        has_straight = self.straight_hits >= cfg.branch_min_hits
        has_left = self.left_hits >= cfg.branch_min_hits
        has_right = self.right_hits >= cfg.branch_min_hits

        if not has_straight and has_left and has_right:
            # Ambiguous crossbar: keep only the clearly dominant side.
            if self.left_hits >= self.right_hits + cfg.ambiguity_margin:
                has_right = False
            elif self.right_hits >= self.left_hits + cfg.ambiguity_margin:
                has_left = False

        self.left_hits = 0
        self.right_hits = 0
        self.straight_hits = 0
        return CrossingScan(has_left, has_straight, has_right)
