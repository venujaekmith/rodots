"""85% perfect without diagnoal lines"""

"""eLLo Zero-Scan Stack + Graph Maze Solver with Discrete (-1 / +1) Cardinal Heading.

Direction Algebra (North = 0 at spawn (x=0.0, y=0.0)):
- 0: NORTH (+x,  0.0 rad)
- 1: EAST  (-y, -pi/2 rad)  -> Right turn (+1)
- 2: SOUTH (-x,  pi rad)    -> U-turn     (+2 / -2)
- 3: WEST  (+y, +pi/2 rad)  -> Left turn  (-1)
"""

from collections import deque
from dataclasses import dataclass
import math
import sys

from controller import Camera, Robot


# --- Hardware & Geometry (ROBOT_SPEC.md) ---
IR_NAMES = [f"ir_line_{i}" for i in range(7)]
IR_WEIGHTS = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)  # index 0 = robot-left (+y)

WHEEL_RADIUS = 0.10            # m
AXLE_LENGTH = 0.34             # m
SENSOR_FORWARD_OFFSET = 0.13   # m: IR array & cameras sit +0.13 m ahead of axle
HALF_PI = math.pi / 2.0

# --- Discrete Cardinal Directions (Left = -1, Right = +1) ---
NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
DIR_NAMES = ("NORTH", "EAST", "SOUTH", "WEST")
DIR_HEADING = (0.0, -HALF_PI, math.pi, HALF_PI)

# --- Speeds & PID ---
CRUISE_SPEED = 5.6
CURVE_MIN_SPEED = 2.2
APPROACH_SPEED = 2.8
TURN_MIN_SPEED = 1.0
TURN_MAX_SPEED = 2.8
TURN_GAIN = 2.9
TURN_TOLERANCE = 0.030         # rad (~1.7 deg)
KP, KI, KD = 1.15, 0.015, 0.65

# --- Sensing & Node Matching ---
CALIBRATION_STEPS = 20
LINE_FRACTION = 0.36
MAX_LINE_SENSORS = 4
LOST_GRACE_STEPS = 10
SEARCH_SWEEP_STEPS = 85
SEARCH_SPEED = 1.4

OUTER_CONFIRM_STEPS = 3        # steps to confirm side/cross line entry
SIDE_MIN_HITS = 2              # minimum outer-IR hits to confirm a side branch
JUNCTION_COOLDOWN_DIST = 0.18  # m: travel required after a normal turn before next crossing
NODE_MATCH_RADIUS = 0.60       # m: unconditional loop-closure / return snap radius
NODE_SIG_MATCH_RADIUS = 1.20   # m: snap radius when junction branch signature also matches
TURN_MATCH_RADIUS = 0.35       # m: deduplicate TURN nodes

# --- Three-Stage Obstacle Detection ---
OBSTACLE_PRE_ENTRY = 430.0     # stationary check before entering a chosen branch
OBSTACLE_SLOWDOWN = 340.0      # early warning zone to throttle speed smoothly
OBSTACLE_MID_PATH = 490.0      # hard stop + U-turn threshold in corridor

# --- Exploration Weights & Visited-Region Avoidance ---
WEIGHT_LEFT = 1.35             # delta = -1
WEIGHT_RIGHT = 1.30            # delta = +1
WEIGHT_STRAIGHT = 1.00         # delta =  0
WEIGHT_REVERSE = 0.15          # delta = ±2
START_RESISTANCE_MAX = 0.85
VISITED_REGION_PENALTY = 0.35  # discourages turning toward already-mapped junctions
RESISTANCE_RAMP_DIST = 12.0    # m
RESISTANCE_RAMP_TIME = 45.0    # s

# --- Checkpoints & Parking (RULES.md) ---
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
START_BOX_RADIUS = 0.85        # m around (0, 0) ignored as launch pad
BLINK_HALF_STEPS = 10
BLINK_CYCLES = 3
YELLOW_CENTER_DRIVE = 0.42     # m: centers 0.35x0.38 m robot inside 0.72x0.72 m YELLOW pad

# --- Branch States ---
UNTRIED = "UNTRIED"
EXPLORED = "EXPLORED"
BLOCKED = "BLOCKED"


def clamp(val, low, high):
    return max(low, min(high, val))


def angle_wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def turn_left(d):
    return (d - 1) % 4


def turn_right(d):
    return (d + 1) % 4


def turn_back(d):
    return (d + 2) % 4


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


@dataclass
class TurnNode:
    node_id: int
    x: float
    y: float
    delta: int                 # -1 for Left, +1 for Right
    from_dir: int
    to_dir: int


class JunctionNode:
    def __init__(self, node_id, x, y, available_dirs):
        self.node_id = node_id
        self.x = x
        self.y = y
        self.branches = {d: UNTRIED for d in available_dirs}
        # dir -> (neighbor_node_id, neighbor_entry_dir)
        self.links = {}

    def add_dirs(self, dirs):
        for d in dirs:
            if d not in self.branches:
                self.branches[d] = UNTRIED

    def mark_branch(self, d, state):
        if self.branches.get(d) != BLOCKED:
            self.branches[d] = state

    def untried_dirs(self):
        return [d for d, st in self.branches.items() if st == UNTRIED]


@dataclass
class StackFrame:
    node_id: int
    x: float
    y: float
    entry_dir: int             # Cardinal direction pointing BACK toward parent node
    chosen_dir: int            # Cardinal direction taken OUT of this node


class ElloDiscreteStackController:
    FOLLOW = "FOLLOW"
    APPROACH = "APPROACH"
    TURN = "TURN"
    CHECK_ENTRY = "CHECK_ENTRY"
    ABORT_TURN = "ABORT_TURN"
    FINISH = "FINISH"
    STOPPED = "STOPPED"

    def __init__(self, robot):
        self.robot = robot
        self.step_ms = int(robot.getBasicTimeStep())

        # Devices
        self.left_motor = robot.getDevice("left_wheel_motor")
        self.right_motor = robot.getDevice("right_wheel_motor")
        self.left_enc = robot.getDevice("left_wheel_encoder")
        self.right_enc = robot.getDevice("right_wheel_encoder")
        self.front_sensor = robot.getDevice("front_obstacle_sensor")
        self.cam_left = robot.getDevice("checkpoint_color_left")
        self.cam_right = robot.getDevice("checkpoint_color_right")
        self.led = robot.getDevice("rgb_status_led")
        self.ir = [robot.getDevice(name) for name in IR_NAMES]

        if any(d is None for d in (
            self.left_motor, self.right_motor, self.left_enc, self.right_enc,
            self.front_sensor, self.cam_left, self.cam_right, self.led, *self.ir
        )):
            raise RuntimeError("Missing required eLLo device(s).")

        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)
        limits = [m for m in (self.left_motor.getMaxVelocity(), self.right_motor.getMaxVelocity()) if m > 0]
        self.max_vel = min(limits) if limits else 8.0

        self.left_enc.enable(self.step_ms)
        self.right_enc.enable(self.step_ms)
        self.front_sensor.enable(self.step_ms)
        self.cam_left.enable(self.step_ms)
        self.cam_right.enable(self.step_ms)
        for s in self.ir:
            s.enable(self.step_ms)

        # Odometry & Discrete Cardinal Heading (Start = NORTH = 0 at (0.0, 0.0))
        self.x = 0.0
        self.y = 0.0
        self.dir_idx = NORTH
        self.heading = DIR_HEADING[NORTH]
        self.travelled = 0.0
        self.last_enc = None
        self.front_buf = deque(maxlen=3)
        self.front_val = 0.0

        # IR Calibration
        self.black_ref = 100.0
        self.ground_ref = 285.0
        self.ir_threshold = 165.0
        self.ground_calibrated = False

        # Line Following & Crossing Detection
        self.integral = 0.0
        self.prev_err = 0.0
        self.last_side = 1.0
        self.lost_steps = 0
        self.straight_stable_steps = 0
        self.outer_votes = 0
        self.left_hits = 0
        self.right_hits = 0
        self.last_turn_dist = -10.0

        # Graph & Cycle-Free Stack Memory (spawn (0,0) is NOT registered as a junction)
        self.junctions = {}        # node_id -> JunctionNode
        self.turns = []            # list[TurnNode]
        self.next_node_id = 0
        self.path_stack = []       # cycle-free list[StackFrame] for checkpoint LCA routing
        self.active_departure = None  # (origin_node_id, origin_dir) or None

        # Out-of-order Checkpoint Stack Snapshots & Guided Routes
        self.checkpoint_stacks = {}
        self.guided_route = []     # list[(node_id, next_dir)]

        # State Machine Registers
        self.state = self.FOLLOW
        self.approach_start_dist = 0.0
        self.arrival_dir = NORTH
        self.target_dir = NORTH
        self.target_heading = DIR_HEADING[NORTH]
        self.pending_node = None
        self.pending_dir = None
        self.entry_check_frames = 0

        # Checkpoints & LED
        self.target_idx = 0
        self.pad_votes = deque(maxlen=PAD_CONFIRM_FRAMES)
        self.active_pad = None
        self.pad_clear_count = 0
        self.blink_steps_left = 0
        self.blink_timer = 0
        self.blink_color = None
        self.finish_target_dist = 0.0
        self.steps = 0

    # --- Node Registry, Bidirectional Corridor Links & Cycle-Free Stack ---
    def register_junction(self, x, y, dirs):
        node = JunctionNode(self.next_node_id, x, y, dirs)
        self.junctions[self.next_node_id] = node
        self.next_node_id += 1
        return node

    def link_corridor(self, src_id, src_dir, dst_id, dst_entry_dir):
        if src_id == dst_id and src_dir == dst_entry_dir:
            return
        src = self.junctions.get(src_id)
        dst = self.junctions.get(dst_id)
        if src is not None and dst is not None:
            src.links[src_dir] = (dst_id, dst_entry_dir)
            dst.links[dst_entry_dir] = (src_id, src_dir)
            src.mark_branch(src_dir, EXPLORED)
            dst.mark_branch(dst_entry_dir, EXPLORED)

    def block_corridor(self, node_id, branch_dir):
        """Mark branch_dir BLOCKED on both endpoints of the corridor."""
        node = self.junctions.get(node_id)
        if node is None:
            return
        node.mark_branch(branch_dir, BLOCKED)
        if branch_dir in node.links:
            nbr_id, nbr_dir = node.links[branch_dir]
            nbr = self.junctions.get(nbr_id)
            if nbr is not None:
                nbr.mark_branch(nbr_dir, BLOCKED)

    def find_junction(self, x, y, avail_dirs=None):
        """Two-tier junction lookup:
        1) Unconditional match within NODE_MATCH_RADIUS (0.60 m).
        2) Signature-aware match within NODE_SIG_MATCH_RADIUS (1.20 m) when branch sets overlap.
        """
        best_close = None
        best_close_dist = NODE_MATCH_RADIUS
        best_sig = None
        best_sig_dist = NODE_SIG_MATCH_RADIUS
        cand_set = set(avail_dirs) if avail_dirs else set()

        for node in self.junctions.values():
            d = math.hypot(node.x - x, node.y - y)
            if d <= best_close_dist:
                best_close_dist = d
                best_close = node
            if cand_set and len(cand_set) >= 3 and d <= best_sig_dist:
                overlap = len(set(node.branches.keys()) & cand_set)
                if overlap >= 3:
                    best_sig_dist = d
                    best_sig = node

        return best_close if best_close is not None else best_sig

    def record_turn_node(self, x, y, delta, from_dir, to_dir):
        for t in self.turns:
            if math.hypot(t.x - x, t.y - y) <= TURN_MATCH_RADIUS:
                return t
        tn = TurnNode(self.next_node_id, x, y, delta, from_dir, to_dir)
        self.next_node_id += 1
        self.turns.append(tn)
        return tn

    def update_simple_stack(self, node, entry_dir):
        """Maintain a cycle-free path from the first junction to `node`."""
        for idx, frame in enumerate(self.path_stack):
            if frame.node_id == node.node_id:
                del self.path_stack[idx + 1:]
                return
        self.path_stack.append(StackFrame(node.node_id, node.x, node.y, entry_dir, 0))

    def bfs_route_to_untried(self, start_id):
        """Shortest path over unblocked graph links to nearest junction with an UNTRIED branch."""
        queue = deque([start_id])
        parent = {start_id: None}  # node_id -> (prev_id, exit_dir)

        while queue:
            curr_id = queue.popleft()
            curr = self.junctions[curr_id]
            if curr_id != start_id and curr.untried_dirs():
                steps = []
                nid = curr_id
                while parent[nid] is not None:
                    prev_id, via_dir = parent[nid]
                    steps.append((prev_id, via_dir))
                    nid = prev_id
                steps.reverse()
                return steps

            for d, (nbr_id, _) in curr.links.items():
                if curr.branches.get(d) == BLOCKED:
                    continue
                if nbr_id not in parent:
                    parent[nbr_id] = (curr_id, d)
                    queue.append(nbr_id)
        return None

    def build_guided_route_to_checkpoint(self, color):
        """Compute Lowest Common Ancestor (LCA) on `path_stack` to reach saved checkpoint."""
        target_stack = self.checkpoint_stacks.get(color)
        if not target_stack:
            return False

        lca_idx = 0
        limit = min(len(self.path_stack), len(target_stack))
        while lca_idx < limit and self.path_stack[lca_idx].node_id == target_stack[lca_idx].node_id:
            lca_idx += 1
        lca_idx -= 1
        if lca_idx < 0:
            return False

        route = []
        for i in range(len(self.path_stack) - 1, lca_idx, -1):
            frame = self.path_stack[i]
            route.append((frame.node_id, frame.entry_dir))
        for i in range(lca_idx, len(target_stack)):
            saved = target_stack[i]
            route.append((saved.node_id, saved.chosen_dir))

        self.guided_route = route
        return len(route) > 0

    # --- Motion & Odometry ---
    def set_wheels(self, left_v, right_v):
        self.left_motor.setVelocity(clamp(left_v, -self.max_vel, self.max_vel))
        self.right_motor.setVelocity(clamp(right_v, -self.max_vel, self.max_vel))

    def update_odometry(self):
        l_enc = float(self.left_enc.getValue())
        r_enc = float(self.right_enc.getValue())
        if self.last_enc is None:
            self.last_enc = (l_enc, r_enc)
            return
        dl = (l_enc - self.last_enc[0]) * WHEEL_RADIUS
        dr = (r_enc - self.last_enc[1]) * WHEEL_RADIUS
        self.last_enc = (l_enc, r_enc)

        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / AXLE_LENGTH
        mid = self.heading + 0.5 * dth
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.heading = angle_wrap(self.heading + dth)
        self.travelled += abs(ds)

    # --- Sensors ---
    def read_ir_valid(self):
        vals = []
        for s in self.ir:
            v = float(s.getValue())
            vals.append(v if (math.isfinite(v) and v > 1.0) else float("nan"))
        return vals

    def calibrate_initial(self, samples):
        valid = sorted(v for row in samples for v in row if math.isfinite(v))
        if len(valid) >= 7:
            self.black_ref = valid[0]
            self.ground_ref = valid[len(valid) // 2]
            self.ir_threshold = self.black_ref + LINE_FRACTION * (self.ground_ref - self.black_ref)

    def refine_ground_calibration(self, vals, bits, on_pad):
        if self.ground_calibrated or on_pad or math.hypot(self.x, self.y) < START_BOX_RADIUS:
            return
        if sum(bits) in (1, 2):
            off_line = [v for v, b in zip(vals, bits) if not b and math.isfinite(v)]
            if len(off_line) >= 4:
                self.ground_ref = sorted(off_line)[len(off_line) // 2]
                self.ir_threshold = self.black_ref + LINE_FRACTION * (self.ground_ref - self.black_ref)
                self.ground_calibrated = True

    def get_line_bits(self, vals):
        return [math.isfinite(v) and (v <= self.ir_threshold) for v in vals]

    def read_front_median(self):
        v = float(self.front_sensor.getValue())
        self.front_buf.append(v if math.isfinite(v) else 0.0)
        s = sorted(self.front_buf)
        return s[len(s) // 2]

    def detect_pad_color(self):
        for cam in (self.cam_left, self.cam_right):
            img = cam.getImage()
            if img is None:
                continue
            w, h = cam.getWidth(), cam.getHeight()
            r = g = b = 0.0
            cnt = 0
            for y in range(h // 2 - h // 8, h // 2 + h // 8):
                for x in range(w // 2 - w // 8, w // 2 + w // 8):
                    r += Camera.imageGetRed(img, w, x, y)
                    g += Camera.imageGetGreen(img, w, x, y)
                    b += Camera.imageGetBlue(img, w, x, y)
                    cnt += 1
            if cnt > 0:
                color = classify_rgb(r / cnt, g / cnt, b / cnt)
                if color is not None:
                    return color
        return None

    # --- Discrete (-1 / +1) Branch Scoring with Visited-Region Avoidance ---
    def score_branch(self, node_id, node_x, node_y, arrival_dir, cand_dir):
        """Score an UNTRIED cardinal direction while penalizing both return-to-origin
        and directions aimed directly into clusters of already-visited junctions."""
        delta = (cand_dir - arrival_dir) % 4
        if delta == 3:        # -1 mod 4 = Left
            base = WEIGHT_LEFT
        elif delta == 1:      # +1 mod 4 = Right
            base = WEIGHT_RIGHT
        elif delta == 0:      #  0 = Straight
            base = WEIGHT_STRAIGHT
        else:                 #  2 = Reverse
            base = WEIGHT_REVERSE

        br_heading = DIR_HEADING[cand_dir]
        hx, hy = math.cos(br_heading), math.sin(br_heading)

        # 1. Ramping resistance against heading back toward (0, 0)
        dist_origin = math.hypot(node_x, node_y)
        if dist_origin > 0.35:
            to_start_x, to_start_y = -node_x / dist_origin, -node_y / dist_origin
        else:
            to_start_x, to_start_y = -1.0, 0.0
        origin_align = max(0.0, hx * to_start_x + hy * to_start_y)

        elapsed_s = (self.steps * self.step_ms) / 1000.0
        ramp = clamp(
            0.15 + 0.85 * max(self.travelled / RESISTANCE_RAMP_DIST, elapsed_s / RESISTANCE_RAMP_TIME),
            0.15,
            1.0,
        )

        # 2. Penalize branches pointing closely toward already-discovered junctions
        visited_align = 0.0
        for other_id, other in self.junctions.items():
            if other_id == node_id:
                continue
            dx, dy = other.x - node_x, other.y - node_y
            dist = math.hypot(dx, dy)
            if 0.40 < dist <= 3.5:
                align = (hx * dx + hy * dy) / dist
                if align > 0.85:
                    visited_align = max(visited_align, align)

        return base - ramp * START_RESISTANCE_MAX * origin_align - VISITED_REGION_PENALTY * visited_align

    # --- Graph + Stack Decision Engine ---
    def command_turn(self, node, next_dir, check_obstacle=False):
        self.target_dir = next_dir
        self.target_heading = DIR_HEADING[next_dir]
        self.active_departure = (node.node_id, next_dir)
        self.pending_node = node if check_obstacle else None
        self.pending_dir = next_dir if check_obstacle else None
        self.state = self.TURN

    def decide_at_junction(self, node, entry_dir):
        """Explore local UNTRIED branches first; otherwise BFS-route to nearest UNTRIED frontier."""
        self.update_simple_stack(node, entry_dir)

        # 1. Active guided route (checkpoint LCA path or BFS shortest path to next frontier)
        if self.guided_route:
            expected_id, next_dir = self.guided_route[0]
            if node.node_id == expected_id and node.branches.get(next_dir) != BLOCKED:
                self.guided_route.pop(0)
                if self.path_stack:
                    self.path_stack[-1].chosen_dir = next_dir
                self.command_turn(node, next_dir, check_obstacle=False)
                return
            self.guided_route.clear()

        # 2. Choose highest-scoring local UNTRIED direction at this junction
        untried = node.untried_dirs()
        if untried:
            best_dir = max(
                untried,
                key=lambda d: self.score_branch(node.node_id, node.x, node.y, self.arrival_dir, d),
            )
            node.mark_branch(best_dir, EXPLORED)
            if self.path_stack:
                self.path_stack[-1].chosen_dir = best_dir
            delta = -1 if (best_dir - self.arrival_dir) % 4 == 3 else (
                1 if (best_dir - self.arrival_dir) % 4 == 1 else 0
            )
            print(f"Junction {node.node_id} ({node.x:.2f}, {node.y:.2f}) "
                  f"-> {DIR_NAMES[best_dir]} (delta={delta:+d})")
            self.command_turn(node, best_dir, check_obstacle=True)
            return

        # 3. All local branches exhausted -> shortest BFS route to nearest junction with UNTRIED dirs
        route = self.bfs_route_to_untried(node.node_id)
        if route:
            self.guided_route = route[1:]
            first_dir = route[0][1]
            if self.path_stack:
                self.path_stack[-1].chosen_dir = first_dir
            print(f"BFS frontier route from Junction {node.node_id} -> {DIR_NAMES[first_dir]} "
                  f"({len(route)} hop(s))")
            self.command_turn(node, first_dir, check_obstacle=False)
            return

        print("All reachable maze branches explored: stopping.")
        self.state = self.STOPPED

    # --- PID Line Following & Dead-End ---
    def follow_line(self, bits):
        count = sum(bits)
        if count == 0 or count > MAX_LINE_SENSORS:
            self.straight_stable_steps = 0
            self.lost_steps += 1
            if self.lost_steps <= LOST_GRACE_STEPS:
                self.set_wheels(CRUISE_SPEED * 0.45, CRUISE_SPEED * 0.45)
            elif self.lost_steps <= LOST_GRACE_STEPS + SEARCH_SWEEP_STEPS:
                self.set_wheels(SEARCH_SPEED * self.last_side, -SEARCH_SPEED * self.last_side)
            else:
                self.handle_dead_end()
            return

        self.lost_steps = 0
        err = sum(w for w, b in zip(IR_WEIGHTS, bits) if b) / count
        if err != 0.0:
            self.last_side = -1.0 if err < 0 else 1.0

        d_err = err - self.prev_err
        self.prev_err = err
        self.integral = clamp(self.integral + err, -15.0, 15.0)
        turn = KP * err + KI * self.integral + KD * d_err

        # Wide-capture cardinal yaw lock when tracking centered on a straight corridor
        if abs(err) <= 0.30 and abs(d_err) <= 0.12:
            self.straight_stable_steps += 1
            if self.straight_stable_steps >= 4:
                cardinal_err = angle_wrap(DIR_HEADING[self.dir_idx] - self.heading)
                if abs(cardinal_err) < math.radians(42):
                    self.heading = angle_wrap(self.heading + 0.15 * cardinal_err)
        else:
            self.straight_stable_steps = 0

        curve = min(1.0, abs(err) / 1.5 + 0.35 * abs(d_err))
        speed = CRUISE_SPEED - (CRUISE_SPEED - CURVE_MIN_SPEED) * curve

        if self.front_val >= OBSTACLE_SLOWDOWN:
            speed = min(speed, APPROACH_SPEED)

        self.set_wheels(speed + turn, speed - turn)

    def park_on_yellow(self, bits):
        count = sum(bits)
        if 1 <= count <= MAX_LINE_SENSORS:
            err = sum(w for w, b in zip(IR_WEIGHTS, bits) if b) / count
            self.set_wheels(APPROACH_SPEED + 0.8 * err, APPROACH_SPEED - 0.8 * err)
        else:
            self.set_wheels(APPROACH_SPEED, APPROACH_SPEED)

    def trigger_midpath_abort(self, reason):
        self.set_wheels(0.0, 0.0)
        if self.active_departure is not None:
            src_id, src_dir = self.active_departure
            self.block_corridor(src_id, src_dir)
            print(f"{reason}: marked {DIR_NAMES[src_dir]} BLOCKED at Junction {src_id}")
            self.active_departure = None
        self.guided_route.clear()
        self.target_dir = turn_back(self.dir_idx)
        self.target_heading = DIR_HEADING[self.target_dir]
        self.state = self.ABORT_TURN

    def handle_dead_end(self):
        if self.target_idx >= len(CHECKPOINTS) or self.state in (self.FINISH, self.STOPPED):
            self.set_wheels(0.0, 0.0)
            self.state = self.STOPPED
            return
        self.trigger_midpath_abort(f"Dead end at ({self.x:.2f}, {self.y:.2f})")

    # --- Checkpoints & LED ---
    def update_led(self):
        if self.blink_steps_left > 0:
            self.blink_timer -= 1
            if self.blink_timer <= 0:
                lit = (self.blink_steps_left % 2 == 0)
                self.led.set(LED_COLORS[self.blink_color if lit else None])
                self.blink_steps_left -= 1
                self.blink_timer = BLINK_HALF_STEPS
            return
        if self.target_idx >= len(CHECKPOINTS):
            self.led.set(LED_COLORS["YELLOW"])
            return
        self.led.set(LED_COLORS[CHECKPOINTS[self.target_idx]])

    def process_checkpoint(self, color):
        if color == "GREEN" and math.hypot(self.x, self.y) < START_BOX_RADIUS:
            return

        if color not in self.checkpoint_stacks:
            self.checkpoint_stacks[color] = [
                StackFrame(f.node_id, f.x, f.y, f.entry_dir, f.chosen_dir)
                for f in self.path_stack
            ]
            print(f"Saved stack path to {color} (depth {len(self.path_stack)})")

        expected = CHECKPOINTS[self.target_idx] if self.target_idx < len(CHECKPOINTS) else None
        if color == expected:
            self.target_idx += 1
            self.blink_color = color
            self.blink_steps_left = BLINK_CYCLES * 2
            self.blink_timer = 0
            print(f"CHECKPOINT {color} CONFIRMED ({self.target_idx}/{len(CHECKPOINTS)})")
            if color == "YELLOW":
                self.finish_target_dist = self.travelled + YELLOW_CENTER_DRIVE
                self.state = self.FINISH
                return

            next_color = CHECKPOINTS[self.target_idx] if self.target_idx < len(CHECKPOINTS) else None
            if next_color and next_color in self.checkpoint_stacks:
                self.build_guided_route_to_checkpoint(next_color)

    # --- Main Control Loop ---
    def run(self):
        cal_samples = []
        self.update_led()

        while self.robot.step(self.step_ms) != -1:
            self.steps += 1
            self.update_odometry()
            vals = self.read_ir_valid()

            if len(cal_samples) < CALIBRATION_STEPS:
                cal_samples.append(vals)
                self.set_wheels(0.0, 0.0)
                if len(cal_samples) == CALIBRATION_STEPS:
                    self.calibrate_initial(cal_samples)
                continue

            raw_pad = self.detect_pad_color()
            self.pad_votes.append(raw_pad)
            if (
                len(self.pad_votes) == PAD_CONFIRM_FRAMES
                and self.pad_votes[0] is not None
                and all(v == self.pad_votes[0] for v in self.pad_votes)
            ):
                confirmed = self.pad_votes[0]
                self.pad_clear_count = 0
                if confirmed != self.active_pad:
                    self.active_pad = confirmed
                    self.process_checkpoint(confirmed)
            elif raw_pad is None:
                self.pad_clear_count += 1
                if self.pad_clear_count >= PAD_EXIT_FRAMES:
                    self.active_pad = None

            self.update_led()
            on_pad = (raw_pad is not None) or (self.active_pad is not None)
            bits = self.get_line_bits(vals)
            self.refine_ground_calibration(vals, bits, on_pad)
            self.front_val = self.read_front_median()

            if self.target_idx >= len(CHECKPOINTS) and self.state not in (self.FINISH, self.STOPPED):
                self.set_wheels(0.0, 0.0)
                self.led.set(LED_COLORS["YELLOW"])
                self.state = self.STOPPED

            # --- State Machine ---
            if self.state == self.FOLLOW:
                if self.front_val >= OBSTACLE_MID_PATH:
                    self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f})")
                    continue

                cleared_last_turn = (self.travelled - self.last_turn_dist) >= JUNCTION_COOLDOWN_DIST
                if cleared_last_turn and not on_pad and (bits[0] or bits[6] or sum(bits) >= 5):
                    self.outer_votes += 1
                    if bits[0] or bits[1]:
                        self.left_hits += 1
                    if bits[5] or bits[6]:
                        self.right_hits += 1
                else:
                    self.outer_votes = 0
                    self.left_hits = 0
                    self.right_hits = 0

                if self.outer_votes >= OUTER_CONFIRM_STEPS:
                    self.outer_votes = 0
                    self.approach_start_dist = self.travelled
                    self.arrival_dir = self.dir_idx
                    self.state = self.APPROACH
                    continue

                self.follow_line(bits)

            elif self.state == self.APPROACH:
                if self.front_val >= OBSTACLE_MID_PATH:
                    self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f}) during approach")
                    continue

                if not on_pad:
                    if bits[0] or bits[1]:
                        self.left_hits += 1
                    if bits[5] or bits[6]:
                        self.right_hits += 1

                if self.travelled - self.approach_start_dist >= SENSOR_FORWARD_OFFSET:
                    self.set_wheels(0.0, 0.0)
                    seen_straight = any(bits[2:5])
                    left_flag = self.left_hits >= SIDE_MIN_HITS
                    right_flag = self.right_hits >= SIDE_MIN_HITS
                    self.left_hits = 0
                    self.right_hits = 0

                    entry_dir = turn_back(self.arrival_dir)
                    avail_dirs = [entry_dir]
                    if left_flag:
                        avail_dirs.append(turn_left(self.arrival_dir))
                    if seen_straight:
                        avail_dirs.append(self.arrival_dir)
                    if right_flag:
                        avail_dirs.append(turn_right(self.arrival_dir))

                    known = self.find_junction(self.x, self.y, avail_dirs)
                    if known is not None:
                        self.x, self.y = known.x, known.y
                        known.add_dirs(avail_dirs)
                        known.mark_branch(entry_dir, EXPLORED)
                        if self.active_departure is not None:
                            src_id, src_dir = self.active_departure
                            self.link_corridor(src_id, src_dir, known.node_id, entry_dir)
                        self.decide_at_junction(known, entry_dir)
                        continue

                    outgoing_count = int(left_flag) + int(seen_straight) + int(right_flag)

                    if outgoing_count == 0 or (outgoing_count == 1 and seen_straight):
                        self.state = self.FOLLOW
                        continue

                    if outgoing_count == 1 and not seen_straight:
                        if left_flag:
                            delta = -1
                            next_dir = turn_left(self.arrival_dir)
                        else:
                            delta = +1
                            next_dir = turn_right(self.arrival_dir)
                        self.record_turn_node(self.x, self.y, delta, self.arrival_dir, next_dir)
                        self.target_dir = next_dir
                        self.target_heading = DIR_HEADING[next_dir]
                        self.pending_node = None
                        self.pending_dir = None
                        self.state = self.TURN
                        continue

                    node = self.register_junction(self.x, self.y, avail_dirs)
                    node.mark_branch(entry_dir, EXPLORED)
                    if self.active_departure is not None:
                        src_id, src_dir = self.active_departure
                        self.link_corridor(src_id, src_dir, node.node_id, entry_dir)
                    self.decide_at_junction(node, entry_dir)
                else:
                    self.set_wheels(APPROACH_SPEED, APPROACH_SPEED)

            elif self.state == self.TURN:
                err = angle_wrap(self.target_heading - self.heading)
                if abs(err) <= TURN_TOLERANCE:
                    self.set_wheels(0.0, 0.0)
                    self.dir_idx = self.target_dir
                    self.heading = self.target_heading
                    self.last_turn_dist = self.travelled
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.lost_steps = 0
                    self.straight_stable_steps = 0
                    self.front_buf.clear()
                    if self.pending_node is not None and self.pending_dir is not None:
                        self.entry_check_frames = 3
                        self.state = self.CHECK_ENTRY
                    else:
                        self.state = self.FOLLOW
                else:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, TURN_MAX_SPEED)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)

            elif self.state == self.CHECK_ENTRY:
                self.set_wheels(0.0, 0.0)
                self.entry_check_frames -= 1
                if self.entry_check_frames <= 0:
                    node = self.pending_node
                    chosen_d = self.pending_dir
                    self.pending_node = None
                    self.pending_dir = None
                    if self.front_val >= OBSTACLE_PRE_ENTRY:
                        print(f"Pre-entry obstacle at Junction {node.node_id} {DIR_NAMES[chosen_d]}; "
                              f"marking BLOCKED.")
                        self.block_corridor(node.node_id, chosen_d)
                        entry_d = self.path_stack[-1].entry_dir if self.path_stack else SOUTH
                        self.decide_at_junction(node, entry_d)
                    else:
                        self.state = self.FOLLOW

            elif self.state == self.ABORT_TURN:
                err = angle_wrap(self.target_heading - self.heading)
                if abs(err) <= TURN_TOLERANCE:
                    self.set_wheels(0.0, 0.0)
                    self.dir_idx = self.target_dir
                    self.heading = self.target_heading
                    self.last_turn_dist = -10.0  # Immediate junction sensing after U-turn
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.lost_steps = 0
                    self.straight_stable_steps = 0
                    self.front_buf.clear()
                    self.state = self.FOLLOW
                else:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, TURN_MAX_SPEED)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)

            elif self.state == self.FINISH:
                if self.front_val >= OBSTACLE_MID_PATH or self.travelled >= self.finish_target_dist:
                    self.set_wheels(0.0, 0.0)
                    self.led.set(LED_COLORS["YELLOW"])
                    print(f"MISSION COMPLETE at ({self.x:.2f}, {self.y:.2f}); wheels stopped.")
                    self.state = self.STOPPED
                else:
                    self.park_on_yellow(bits)

            else:  # STOPPED
                self.set_wheels(0.0, 0.0)


def main():
    try:
        ElloDiscreteStackController(Robot()).run()
    except RuntimeError as exc:
        print(f"CONTROLLER ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())