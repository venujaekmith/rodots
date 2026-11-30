import math


IR_NAMES = [f"ir_line_{i}" for i in range(7)]
IR_WEIGHTS = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)

WHEEL_RADIUS = 0.10
AXLE_LENGTH = 0.34
SENSOR_FORWARD_OFFSET = 0.13
CROSSING_CLEAR_DIST = 0.17
QUARTER_PI = math.pi / 4.0
HALF_PI = math.pi / 2.0

N, NE, E, SE, S, SW, W, NW = range(8)
DIR_NAMES = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
DIR_HEADING = (
    0.0,
    -QUARTER_PI,
    -HALF_PI,
    -3.0 * QUARTER_PI,
    math.pi,
    3.0 * QUARTER_PI,
    HALF_PI,
    QUARTER_PI,
)

CRUISE_SPEED = 5.6
CURVE_MIN_SPEED = 2.2
APPROACH_SPEED = 2.8
TURN_MIN_SPEED = 1.0
TURN_MAX_SPEED = 2.8
TURN_GAIN = 2.9
TURN_TOLERANCE = 0.030
KP, KI, KD = 1.15, 0.015, 0.65

CALIBRATION_STEPS = 20
LINE_FRACTION = 0.36
MAX_LINE_SENSORS = 4
LOST_GRACE_STEPS = 10
SEARCH_SWEEP_STEPS = 85
SEARCH_SPEED = 1.4

OUTER_WINDOW_LEN = 3
OUTER_MIN_VOTES = 2
SIDE_MIN_HITS = 2
DIAG_MIN_HITS = 2
JUNCTION_COOLDOWN_DIST = 0.26
NODE_STRICT_RADIUS = 0.65
NODE_PORT_RADIUS = 1.25
BACKTRACK_SNAP_RADIUS = 1.65
MIN_SELF_LOOP_DIST = 0.85
TURN_MATCH_RADIUS = 0.35
ENTRY_SWEEP_ANGLE = math.radians(22)

OBSTACLE_PRE_ENTRY = 460.0
OBSTACLE_SLOWDOWN = 380.0
OBSTACLE_MID_PATH = 525.0
OBSTACLE_CONFIRM_STEPS = 2

WEIGHT_LEFT = 1.35
WEIGHT_RIGHT = 1.30
WEIGHT_STRAIGHT = 1.05
WEIGHT_SHARP = 1.15
WEIGHT_REVERSE = 0.15
START_RESISTANCE_MAX = 0.85
VISITED_REGION_PENALTY = 0.55
OUTWARD_FRONTIER_BONUS = 0.30
RESISTANCE_RAMP_DIST = 12.0
RESISTANCE_RAMP_TIME = 45.0

CHECKPOINTS = ("GREEN", "RED", "BLUE", "YELLOW")
LED_COLORS = {
    "GREEN": 0x00FF00,
    "RED": 0xFF0000,
    "BLUE": 0x0000FF,
    "YELLOW": 0xFFFF00,
    None: 0x000000,
}
PAD_CONFIRM_FRAMES = 3
PAD_EXIT_FRAMES = 4
START_BOX_RADIUS = 0.85
BLINK_HALF_STEPS = 10
BLINK_CYCLES = 3
YELLOW_CENTER_DRIVE = 0.42

UNTRIED = "UNTRIED"
EXPLORED = "EXPLORED"
BLOCKED = "BLOCKED"
REASON_DEAD_END = "DEAD_END"
REASON_OBSTACLE = "OBSTACLE"


def clamp(val, low, high):
    return max(low, min(high, val))


def angle_wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_to_octant(heading):
    """Map continuous heading (rad) to nearest octant 0..7."""
    return int(round(-angle_wrap(heading) / QUARTER_PI)) % 8


def octant_delta(from_oct, to_oct):
    """Signed shortest octant delta in [-4..+3]."""
    d = (to_oct - from_oct) % 8
    return d - 8 if d > 4 else d


def turn_left_90(d):
    return (d - 2) % 8


def turn_right_90(d):
    return (d + 2) % 8


def turn_left_45(d):
    return (d - 1) % 8


def turn_right_45(d):
    return (d + 1) % 8


def turn_back(d):
    return (d + 4) % 8
