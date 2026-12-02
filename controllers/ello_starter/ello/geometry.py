"""Pure math: angles and the 4-way cardinal frame (Left = -1, Right = +1, U-turn = +2)."""

import math

HALF_PI = math.pi / 2.0

N, E, S, W = range(4)
DIR_NAMES = ("N", "E", "S", "W")
DIR_HEADING = (0.0, -HALF_PI, math.pi, HALF_PI)   # world yaw (rad) of each cardinal direction


def clamp(val, low, high):
    return max(low, min(high, val))


def angle_wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_to_cardinal(heading):
    """Map continuous heading (rad) to the nearest cardinal direction 0..3 (N, E, S, W)."""
    return int(round(-angle_wrap(heading) / HALF_PI)) % 4


def cardinal_delta(from_dir, to_dir):
    """Signed shortest cardinal turn in [-1, 0, +1, +2] (-1=Left, 0=Straight, +1=Right, +2=U-turn)."""
    d = (to_dir - from_dir) % 4
    return d - 4 if d > 2 else d


def turn_left(d):
    return (d - 1) % 4


def turn_right(d):
    return (d + 1) % 4


def turn_back(d):
    return (d + 2) % 4


def dirs_label(dirs):
    """'NES' style label for a collection of cardinal directions (log output)."""
    return "".join(DIR_NAMES[d] for d in sorted(dirs))
