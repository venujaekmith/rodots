"""Every tunable number in one place.

Constants are grouped into frozen dataclasses and exposed through the single `CFG` object, e.g.
`CFG.motion.cruise_speed`. Nothing else in the package defines a magic number.
"""

import math
from dataclasses import dataclass, field
from typing import Tuple


@dataclass(frozen=True)
class RobotSpec:
    """Hardware & geometry (docs/ROBOT_SPEC.md)."""
    ir_names: Tuple[str, ...] = tuple("ir_line_%d" % i for i in range(7))
    ir_weights: Tuple[float, ...] = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)  # index 0 = robot-left (+y)
    wheel_radius: float = 0.10      # m
    axle_length: float = 0.34       # m


@dataclass(frozen=True)
class Motion:
    """Wheel speeds, turning and line-loss recovery."""
    cruise_speed: float = 5.6
    curve_min_speed: float = 2.2
    approach_speed: float = 2.6
    turn_min_speed: float = 1.0
    turn_max_speed: float = 2.8
    sweep_max_speed: float = 1.8                          # slow spin used while sweeping for a line
    turn_gain: float = 2.9
    turn_tolerance: float = 0.028                         # rad (~1.6 deg)
    turn_capture_window: float = math.radians(10.0)       # line seen this close to target => stop turning
    cardinal_lock_max: float = math.radians(60.0)         # yaw lock / axis snap window around a corridor direction
    entry_sweep_offset: float = math.radians(22.0)
    # line-loss recovery
    lost_grace_steps: int = 5
    lost_grace_speed_factor: float = 0.45
    search_sweep_steps: int = 72
    search_speed: float = 1.35
    return_snap_radius: float = 0.55                      # m: "close enough to the stack top" when line is lost


@dataclass(frozen=True)
class PID:
    kp: float = 1.15
    ki: float = 0.015
    kd: float = 0.65
    integral_limit: float = 15.0
    stable_err: float = 0.30            # |err| below this (and |d_err| below next) counts as "centred"
    stable_d_err: float = 0.12
    stable_steps: int = 6               # centred steps before the cardinal yaw lock engages
    yaw_lock_gain: float = 0.15
    curve_err_scale: float = 1.5
    curve_d_err_weight: float = 0.35
    park_gain: float = 0.8              # steering gain while creeping onto the YELLOW pad


@dataclass(frozen=True)
class IR:
    """Telemetry-calibrated IR sensing (black ~100, floor ~200, green start pad ~290)."""
    black_ref: float = 100.0
    ground_ref: float = 200.0
    calibration_steps: int = 16
    initial_box_fraction: float = 0.25  # 100 + 0.25*(290-100) = 147.5 inside the green start box
    floor_line_fraction: float = 0.45   # 100 + 0.45*(200-100) = 145.0 on normal arena floor
    threshold_min: float = 130.0
    threshold_max: float = 158.0
    default_threshold: float = 145.0
    max_line_sensors: int = 4           # more than this many sensors "on" is not a single line
    min_calibration_samples: int = 7


@dataclass(frozen=True)
class Crossing:
    """Junction detection: contiguous crossbar -> approach -> classify exits."""
    clear_dist: float = 0.135           # m: aligns the wheel axle onto the intersection centre
    crossbar_window_end: float = 0.085  # m: window where the IR bar sweeps perpendicular arms
    straight_window_start: float = 0.090  # m: window past the crossbar that verifies a straight continuation
    outer_confirm_steps: int = 2        # consecutive crossbar frames needed to enter APPROACH
    branch_min_hits: int = 2
    ambiguity_margin: int = 2           # one side must beat the other by this to resolve a left/right tie
    full_bar_sensors: int = 5
    pad_cover_sensors: int = 6          # a coloured pad can black out this many sensors; not a crossbar
    cooldown_dist: float = 0.18         # m of travel required after a turn before the next crossing


@dataclass(frozen=True)
class Graph:
    """Topological map matching & routing."""
    loop_min_travel: float = 1.60       # m of corridor travel before a self-loop closure is allowed
    node_strict_radius: float = 0.40    # m: unconditional junction match (< min junction spacing 0.8 m)
    node_port_radius: float = 0.55      # m: loop-closure radius when the entry port is still UNTRIED
    backtrack_snap_radius: float = 0.70
    turn_match_radius: float = 0.35     # m: de-duplicate 90 deg corner TurnNodes
    min_edge_length: float = 0.35
    soft_block_penalty: float = 40.0
    revisit_penalty: float = 20.0       # per extra traversal of an edge when searching for a frontier
    goal_max_attempts: int = 3          # route plans to a remembered pad before the record is stale


@dataclass(frozen=True)
class Obstacle:
    """Front sensor (clear = 0.0, obstacle > 500)."""
    slowdown: float = 300.0             # early warning: throttle speed
    pre_entry: float = 420.0            # stationary check before entering a chosen branch
    mid_path: float = 480.0             # hard stop + U-turn
    confirm_steps: int = 2              # consecutive frames needed to filter single-frame spikes
    median_window: int = 3


@dataclass(frozen=True)
class Scoring:
    """Branch preference at a junction."""
    left: float = 1.35                  # delta = -1
    right: float = 1.30                 # delta = +1
    straight: float = 1.05              # delta =  0
    reverse: float = 0.15               # delta = +2
    start_resistance_max: float = 0.85
    visited_region_penalty: float = 0.40
    outward_frontier_bonus: float = 0.25
    failure_penalty: float = 0.50       # per previous failure of this exact edge
    resistance_ramp_dist: float = 12.0  # m
    resistance_ramp_time: float = 45.0  # s
    resistance_floor: float = 0.15      # ramp starts here...
    resistance_span: float = 0.85       # ...and grows by this much (floor + span = 1.0)
    near_origin_dist: float = 0.35
    visited_min_dist: float = 0.35
    visited_max_dist: float = 3.5
    visited_min_align: float = 0.88
    outward_min_dist: float = 0.25


@dataclass(frozen=True)
class Mission:
    """Checkpoints, parking, LED (docs/RULES.md)."""
    checkpoints: Tuple[str, ...] = ("GREEN", "RED", "BLUE", "YELLOW")
    pad_confirm_frames: int = 3
    pad_exit_frames: int = 4
    start_box_radius: float = 0.85      # m around (0, 0) ignored as the launch pad
    yellow_center_drive: float = 0.42   # m: centres the 0.35x0.38 m robot inside the 0.72x0.72 m YELLOW pad
    blink_half_steps: int = 10
    blink_cycles: int = 3
    entry_check_frames: int = 3         # stationary frames before judging a freshly entered branch


@dataclass(frozen=True)
class Plugins:
    """Optional modules that observe the controller (never required)."""
    optional_modules: Tuple[str, ...] = ("viz",)
    disable_env_var: str = "ELLO_VIZ"   # set to "0" to skip loading them


@dataclass(frozen=True)
class Config:
    robot: RobotSpec = field(default_factory=RobotSpec)
    motion: Motion = field(default_factory=Motion)
    pid: PID = field(default_factory=PID)
    ir: IR = field(default_factory=IR)
    crossing: Crossing = field(default_factory=Crossing)
    graph: Graph = field(default_factory=Graph)
    obstacle: Obstacle = field(default_factory=Obstacle)
    scoring: Scoring = field(default_factory=Scoring)
    mission: Mission = field(default_factory=Mission)
    plugins: Plugins = field(default_factory=Plugins)


CFG = Config()

LED_COLORS = {
    "GREEN": 0x00FF00,
    "RED": 0xFF0000,
    "BLUE": 0x0000FF,
    "YELLOW": 0xFFFF00,
    None: 0x000000,
}
