"""eLLo Stack-Anchored 4-Way Cardinal Topological Maze Solver.

Features:
- Telemetry-calibrated IR sensing (black ~100, floor ~200, green start pad ~290, threshold 145.0)
"""

from collections import deque
from dataclasses import dataclass
import heapq
import math
import sys

from controller import Camera, Robot

import graph_export  # VIZ-REMOVE: optional debug viz (also delete the graph_export.update call in run())


# --- Hardware & Geometry (ROBOT_SPEC.md) ---
IR_NAMES = [f"ir_line_{i}" for i in range(7)]
IR_WEIGHTS = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)  # index 0 = robot-left (+y)

WHEEL_RADIUS = 0.10            # m
AXLE_LENGTH = 0.34             # m
SENSOR_FORWARD_OFFSET = 0.13   # m: IR array & cameras sit +0.13 m ahead of axle
CROSSING_CLEAR_DIST = 0.135    # m: aligns wheel axle directly onto intersection center
CROSSBAR_WINDOW_END = 0.085    # m: distance window where IR bar sweeps perpendicular arms
STRAIGHT_WINDOW_START = 0.090  # m: distance window past crossbar to verify straight continuation
HALF_PI = math.pi / 2.0

# --- 4-Way Cardinal Directions (Left = -1, Right = +1, U-turn = +2) ---
N, E, S, W = range(4)
DIR_NAMES = ("N", "E", "S", "W")
DIR_HEADING = (
    0.0,
    -HALF_PI,
    math.pi,
    HALF_PI,
)

# --- Speeds & PID ---
CRUISE_SPEED = 5.6
CURVE_MIN_SPEED = 2.2
APPROACH_SPEED = 2.6
TURN_MIN_SPEED = 1.0
TURN_MAX_SPEED = 2.8
TURN_GAIN = 2.9
TURN_TOLERANCE = 0.028         # rad (~1.6 deg)
TURN_CAPTURE_WINDOW = math.radians(10.0)  # line seen this close to target => stop turning (0.13 m lever arm)
KP, KI, KD = 1.15, 0.015, 0.65

# --- Telemetry-Calibrated IR & Crossing Parameters ---
CALIBRATION_STEPS = 16
INITIAL_BOX_FRACTION = 0.25    # 100 + 0.25*(290-100) = 147.5 inside green start box
FLOOR_LINE_FRACTION = 0.45     # 100 + 0.45*(200-100) = 145.0 on normal arena floor
IR_THRESHOLD_MIN = 130.0
IR_THRESHOLD_MAX = 158.0
DEFAULT_IR_THRESHOLD = 145.0

MAX_LINE_SENSORS = 4
LOST_GRACE_STEPS = 5
SEARCH_SWEEP_STEPS = 72
SEARCH_SPEED = 1.35
ENTRY_SWEEP_OFFSET = math.radians(22.0)

OUTER_CONFIRM_STEPS = 2        # consecutive frames of contiguous crossbar to enter APPROACH
BRANCH_MIN_HITS = 2            # minimum hits in crossbar/straight windows
JUNCTION_COOLDOWN_DIST = 0.18  # m: travel required after a turn before next crossing
LOOP_MIN_TRAVEL = 1.60         # m: minimum corridor travel before self-loop closure is allowed
NODE_STRICT_RADIUS = 0.40      # m: unconditional junction match radius (< min junction spacing 0.8 m)
NODE_PORT_RADIUS = 0.55        # m: loop-closure radius when entry port is still UNTRIED
BACKTRACK_SNAP_RADIUS = 0.70   # m: snap radius when returning to known stack node
TURN_MATCH_RADIUS = 0.35       # m: deduplicate 90° corner TurnNodes
CARDINAL_LOCK_MAX = math.radians(60.0)  # yaw lock / axis snap while tracking a line within this of the corridor direction

# --- Three-Stage Obstacle Detection (Clear = 0.0, Obstacle > 500) ---
OBSTACLE_SLOWDOWN = 300.0      # early warning zone to throttle speed smoothly
OBSTACLE_PRE_ENTRY = 420.0     # stationary check before entering a chosen branch
OBSTACLE_MID_PATH = 480.0      # hard stop + U-turn threshold
OBSTACLE_CONFIRM_STEPS = 2     # consecutive steps required to filter single-frame spikes

# --- Exploration Weights & Outward Frontier Bias ---
WEIGHT_LEFT = 1.35             # delta = -1 (-90°)
WEIGHT_RIGHT = 1.30            # delta = +1 (+90°)
WEIGHT_STRAIGHT = 1.05         # delta =  0 (0°)
WEIGHT_REVERSE = 0.15          # delta = +2 (180°)
START_RESISTANCE_MAX = 0.85
VISITED_REGION_PENALTY = 0.40  # discourages turning toward already-mapped junctions
OUTWARD_FRONTIER_BONUS = 0.25  # rewards pushing away from explored map centroid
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

# --- Out-of-order checkpoint memory ---
GOAL_MAX_ATTEMPTS = 3          # route plans to a remembered pad before the record is declared stale

# --- Branch States ---
UNTRIED = "UNTRIED"
EXPLORED = "EXPLORED"
BLOCKED = "BLOCKED"


def clamp(val, low, high):
    return max(low, min(high, val))


def angle_wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_to_cardinal(heading):
    """Map continuous heading (rad) to nearest cardinal direction 0..3 (N, E, S, W)."""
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
    delta: int
    from_dir: int
    to_dir: int


@dataclass
class CheckpointRecord:
    """A pad seen out of order, anchored to the graph edge it sits on (odometry-drift safe)."""
    color: str
    node_id: int        # junction the pad's edge leaves from (dfs_stack[-1] at sighting)
    out_dir: int        # cardinal exit dir of that edge
    offset: float       # path length travelled from that node to the pad
    x: float            # raw odometry position (display / sanity only)
    y: float
    attempts: int = 0   # route plans issued toward this pad


class JunctionNode:
    def __init__(self, node_id, x, y, available_dirs):
        self.node_id = node_id
        self.x = x
        self.y = y
        self.branches = {d: UNTRIED for d in available_dirs if d in (N, E, S, W)}
        self.links = {}

    def add_dirs(self, dirs):
        for d in dirs:
            if d in (N, E, S, W) and d not in self.branches and len(self.branches) < 4:
                self.branches[d] = UNTRIED

    def mark_branch(self, d, state):
        if d in self.branches and (self.branches.get(d) != BLOCKED or state == UNTRIED):
            self.branches[d] = state

    def untried_dirs(self):
        return [d for d, st in self.branches.items() if st == UNTRIED]


@dataclass
class StackFrame:
    node_id: int
    x: float
    y: float
    return_dir: int            # Cardinal direction pointing BACK toward parent node on stack
    active_dir: int            # Cardinal direction currently/last taken OUT of this node


class ElloCardinalStackController:
    FOLLOW = "FOLLOW"
    APPROACH = "APPROACH"
    TURN = "TURN"
    CHECK_ENTRY = "CHECK_ENTRY"
    ALIGN_LINE = "ALIGN_LINE"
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

        # Odometry & 4-Way Discrete Heading (Start = N = 0 at (0.0, 0.0))
        self.x = 0.0
        self.y = 0.0
        self.dir_idx = N
        self.heading = DIR_HEADING[N]
        self.travelled = 0.0
        self.last_enc = None
        self.front_buf = deque(maxlen=3)
        self.front_val = 0.0
        self.obstacle_hits = 0

        # IR Calibration (black ~100, floor ~200, green start pad ~290)
        self.black_ref = 100.0
        self.ground_ref = 200.0
        self.ir_threshold = DEFAULT_IR_THRESHOLD
        self.ground_calibrated = False

        # Line Following & Contiguous Crossbar Crossing Detection
        self.integral = 0.0
        self.prev_err = 0.0
        self.last_side = 1.0
        self.lost_steps = 0
        self.straight_stable_steps = 0
        self.outer_votes = 0
        self.left_hits = 0
        self.right_hits = 0
        self.straight_hits = 0
        self.last_turn_dist = -10.0
        self.last_decision_dist = -10.0

        # Axis anchors: in an axis-aligned corridor the cross-axis coordinate is constant
        self.anchor_x = 0.0
        self.anchor_y = 0.0
        self.corridor_pts = []           # corner points passed since leaving the last node
        self.edge_paths = {}             # (node_id, dir) -> [(x, y), ...] polyline out of that node

        # Topological Graph, Failure Ledger & Strict DFS Call Stack
        self.junctions = {}              # node_id -> JunctionNode
        self.turns = []                  # list[TurnNode]
        self.next_node_id = 0
        self.failed_edges = {}           # (node_id, cardinal_dir) -> failure count
        self.edge_traversals = {}        # (node_id, cardinal_dir) -> traversal count

        root = self.register_junction(0.0, 0.0, [N])
        root.mark_branch(N, EXPLORED)
        self.dfs_stack = [
            StackFrame(node_id=root.node_id, x=0.0, y=0.0, return_dir=S, active_dir=N)
        ]
        self.returning_to_top = False
        self.backtrack_target_id = None

        # Shortest-path guided routes to unexplored frontiers
        self.guided_route = []           # list[(node_id, next_dir)]

        # Out-of-order checkpoint memory
        self.checkpoint_map = {}         # color -> CheckpointRecord (pads seen before they were due)
        self.goal_checkpoint = None      # CheckpointRecord we are currently routing back to

        # State Machine Registers
        self.state = self.FOLLOW
        self.approach_start_dist = 0.0
        self.arrival_dir = N
        self.target_dir = N
        self.target_heading = DIR_HEADING[N]
        self.pending_node = None
        self.pending_dir = None
        self.entry_check_phase = 0
        self.entry_check_frames = 0
        self.align_phase = 0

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

    # --- Node Registry, Edge Linking & Failure Ledger ---
    def register_junction(self, x, y, dirs):
        node = JunctionNode(self.next_node_id, x, y, dirs)
        self.junctions[self.next_node_id] = node
        self.next_node_id += 1
        return node

    def link_corridor(self, src_id, src_dir, dst_id, dst_entry_dir):
        if src_id == dst_id:
            return
        src = self.junctions.get(src_id)
        dst = self.junctions.get(dst_id)
        if src is None or dst is None:
            return

        if src_dir in src.links:
            old_id, old_dir = src.links[src_dir]
            if old_id != dst_id:
                old_node = self.junctions.get(old_id)
                if old_node and old_node.links.get(old_dir) == (src_id, src_dir):
                    del old_node.links[old_dir]

        if dst_entry_dir in dst.links:
            old_id, old_dir = dst.links[dst_entry_dir]
            if old_id != src_id:
                old_node = self.junctions.get(old_id)
                if old_node and old_node.links.get(old_dir) == (dst_id, dst_entry_dir):
                    del old_node.links[old_dir]

        path = [(src.x, src.y)] + list(self.corridor_pts) + [(dst.x, dst.y)]
        self.edge_paths[(src_id, src_dir)] = path
        self.edge_paths[(dst_id, dst_entry_dir)] = path[::-1]
        self.corridor_pts = []

        src.links[src_dir] = (dst_id, dst_entry_dir)
        dst.links[dst_entry_dir] = (src_id, src_dir)
        src.mark_branch(src_dir, EXPLORED)
        dst.mark_branch(dst_entry_dir, EXPLORED)

    def record_failed_branch(self, node_id, branch_dir):
        node = self.junctions.get(node_id)
        if node is None:
            return
        key = (node_id, branch_dir)
        self.failed_edges[key] = self.failed_edges.get(key, 0) + 1
        node.mark_branch(branch_dir, BLOCKED)

        if branch_dir in node.links:
            nbr_id, nbr_dir = node.links[branch_dir]
            nbr_key = (nbr_id, nbr_dir)
            self.failed_edges[nbr_key] = self.failed_edges.get(nbr_key, 0) + 1
            nbr = self.junctions.get(nbr_id)
            if nbr is not None:
                nbr.mark_branch(nbr_dir, BLOCKED)

    def find_loop_closure_junction(self, x, y, entry_dir, exclude_id=None):
        best_strict = None
        best_strict_dist = NODE_STRICT_RADIUS
        best_port = None
        best_port_dist = NODE_PORT_RADIUS

        for node in self.junctions.values():
            if node.node_id == 0 or node.node_id == exclude_id:
                continue
            d = math.hypot(node.x - x, node.y - y)
            if d <= best_strict_dist:
                best_strict_dist = d
                best_strict = node
            port_state = node.branches.get(entry_dir)
            if d <= best_port_dist and port_state in (None, UNTRIED):
                best_port_dist = d
                best_port = node

        return best_strict if best_strict is not None else best_port

    def record_turn_node(self, x, y, delta, from_dir, to_dir):
        for t in self.turns:
            if math.hypot(t.x - x, t.y - y) <= TURN_MATCH_RADIUS:
                return t
        tn = TurnNode(self.next_node_id, x, y, delta, from_dir, to_dir)
        self.next_node_id += 1
        self.turns.append(tn)
        return tn

    def rebuild_stack_to_node(self, target_id):
        queue = deque([0])
        parent = {0: None}

        while queue:
            curr_id = queue.popleft()
            if curr_id == target_id:
                chain = []
                nid = target_id
                while parent[nid] is not None:
                    prev_id, exit_dir, entry_dir = parent[nid]
                    chain.append((nid, entry_dir, exit_dir))
                    nid = prev_id
                chain.reverse()

                root = self.junctions[0]
                new_stack = [StackFrame(0, root.x, root.y, S, N)]
                for nid, entry_dir, prev_exit_dir in chain:
                    new_stack[-1].active_dir = prev_exit_dir
                    jnode = self.junctions[nid]
                    new_stack.append(StackFrame(nid, jnode.x, jnode.y, entry_dir, 0))
                self.dfs_stack = new_stack
                return

            curr = self.junctions[curr_id]
            for d, (nbr_id, nbr_entry) in curr.links.items():
                if curr.branches.get(d) == BLOCKED:
                    continue
                if nbr_id not in parent:
                    parent[nbr_id] = (curr_id, d, nbr_entry)
                    queue.append(nbr_id)

    def edge_length(self, node_id, d, nbr, curr):
        """Travelled length of a corridor (through its corners), straight-line fallback."""
        path = self.edge_paths.get((node_id, d))
        if not path:
            return math.hypot(nbr.x - curr.x, nbr.y - curr.y)
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))

    def dijkstra_shortest_path(self, start_id, goal_id, allow_soft_blocked=False, allow_root=False):
        """Return (total_distance_cost, [(node_id, exit_dir), ...]) between two junction nodes."""
        if start_id == goal_id:
            return 0.0, []
        dist = {start_id: 0.0}
        parent = {start_id: None}
        pq = [(0.0, start_id)]

        while pq:
            cost, curr_id = heapq.heappop(pq)
            if cost > dist.get(curr_id, float("inf")):
                continue
            if curr_id == goal_id:
                steps = []
                nid = curr_id
                while parent[nid] is not None:
                    prev_id, via_dir = parent[nid]
                    steps.append((prev_id, via_dir))
                    nid = prev_id
                steps.reverse()
                return cost, steps

            curr = self.junctions[curr_id]
            for d, (nbr_id, _) in curr.links.items():
                if nbr_id == 0 and not (allow_root and nbr_id == goal_id):
                    continue
                is_blocked = curr.branches.get(d) == BLOCKED
                fails = self.failed_edges.get((curr_id, d), 0)
                if is_blocked:
                    if not allow_soft_blocked or fails > 1:
                        continue
                    penalty = 40.0
                else:
                    penalty = 0.0

                nbr = self.junctions[nbr_id]
                seg_len = max(0.35, self.edge_length(curr_id, d, nbr, curr))
                new_cost = cost + seg_len + penalty
                if new_cost < dist.get(nbr_id, float("inf")):
                    dist[nbr_id] = new_cost
                    parent[nbr_id] = (curr_id, d)
                    heapq.heappush(pq, (new_cost, nbr_id))
        return float("inf"), None

    def dijkstra_route(self, start_id, target_id=None, allow_soft_blocked=False):
        if target_id is not None:
            _, path = self.dijkstra_shortest_path(start_id, target_id, allow_soft_blocked)
            return path

        dist = {start_id: 0.0}
        parent = {start_id: None}
        pq = [(0.0, start_id)]

        while pq:
            cost, curr_id = heapq.heappop(pq)
            if cost > dist.get(curr_id, float("inf")):
                continue
            curr = self.junctions[curr_id]

            if curr_id != 0 and curr_id != start_id and bool(curr.untried_dirs()):
                steps = []
                nid = curr_id
                while parent[nid] is not None:
                    prev_id, via_dir = parent[nid]
                    steps.append((prev_id, via_dir))
                    nid = prev_id
                steps.reverse()
                return steps

            for d, (nbr_id, _) in curr.links.items():
                if nbr_id == 0:
                    continue
                is_blocked = curr.branches.get(d) == BLOCKED
                fails = self.failed_edges.get((curr_id, d), 0)
                if is_blocked:
                    if not allow_soft_blocked or fails > 1:
                        continue
                    base_cost = 40.0
                else:
                    base_cost = 1.0

                traversals = self.edge_traversals.get((curr_id, d), 0)
                loop_penalty = 20.0 * max(0, traversals - 1)
                new_cost = cost + base_cost + loop_penalty
                if new_cost < dist.get(nbr_id, float("inf")):
                    dist[nbr_id] = new_cost
                    parent[nbr_id] = (curr_id, d)
                    heapq.heappush(pq, (new_cost, nbr_id))
        return None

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

    def apply_axis_snap(self):
        """Hold the cross-axis coordinate to its anchor while tracking a cardinal corridor."""
        if self.state not in (self.FOLLOW, self.APPROACH) or self.lost_steps > 0:
            return
        card = self.dir_idx
        if abs(angle_wrap(DIR_HEADING[card] - self.heading)) > CARDINAL_LOCK_MAX:
            return
        if card % 2 == 0:       # travelling along world x -> y is constant
            self.y = self.anchor_y
        else:
            self.x = self.anchor_x

    def update_axis_anchor(self, new_dir):
        """Call at turn completion (robot is on the intersection centre, before dir_idx changes)."""
        if new_dir % 2 == self.dir_idx % 2:
            return              # U-turn keeps the same corridor axis
        if new_dir % 2 == 0:
            self.anchor_y = self.y
        else:
            self.anchor_x = self.x

    # --- Sensors (Calibrated to 100 Black / 200 Floor / 290 Start Pad) ---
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
            box_floor = valid[len(valid) // 2]
            raw_thresh = self.black_ref + INITIAL_BOX_FRACTION * (box_floor - self.black_ref)
            self.ir_threshold = clamp(raw_thresh, IR_THRESHOLD_MIN, IR_THRESHOLD_MAX)

    def refine_ground_calibration(self, vals, bits, on_pad):
        if self.ground_calibrated or on_pad or math.hypot(self.x, self.y) < START_BOX_RADIUS:
            return
        if sum(bits) in (1, 2):
            off_line = [v for v, b in zip(vals, bits) if not b and math.isfinite(v)]
            if len(off_line) >= 4:
                self.ground_ref = sorted(off_line)[len(off_line) // 2]
                raw_thresh = self.black_ref + FLOOR_LINE_FRACTION * (self.ground_ref - self.black_ref)
                self.ir_threshold = clamp(raw_thresh, IR_THRESHOLD_MIN, IR_THRESHOLD_MAX)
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

    # --- 4-Way Cardinal Branch Scoring with Outward Frontier Bias ---
    def score_branch(self, node_id, node_x, node_y, arrival_dir, cand_dir):
        delta = cardinal_delta(arrival_dir, cand_dir)
        if delta == -1:
            base = WEIGHT_LEFT
        elif delta == 1:
            base = WEIGHT_RIGHT
        elif delta == 0:
            base = WEIGHT_STRAIGHT
        else:
            base = WEIGHT_REVERSE

        br_heading = DIR_HEADING[cand_dir]
        hx, hy = math.cos(br_heading), math.sin(br_heading)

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

        visited_align = 0.0
        for other_id, other in self.junctions.items():
            if other_id == node_id:
                continue
            dx, dy = other.x - node_x, other.y - node_y
            dist = math.hypot(dx, dy)
            if 0.35 < dist <= 3.5:
                align = (hx * dx + hy * dy) / dist
                if align > 0.88:
                    visited_align = max(visited_align, align)

        outward_bonus = 0.0
        if len(self.junctions) >= 2:
            cx = sum(j.x for j in self.junctions.values()) / len(self.junctions)
            cy = sum(j.y for j in self.junctions.values()) / len(self.junctions)
            ox, oy = node_x - cx, node_y - cy
            od = math.hypot(ox, oy)
            if od > 0.25:
                outward_bonus = OUTWARD_FRONTIER_BONUS * max(0.0, (hx * ox + hy * oy) / od)

        prior_fails = self.failed_edges.get((node_id, cand_dir), 0)

        return (
            base
            + outward_bonus
- ramp * START_RESISTANCE_MAX * origin_align
- VISITED_REGION_PENALTY * visited_align
- 0.50 * prior_fails
        )

    # --- Strict Stack-Anchored DFS Decision Engine ---
    def command_turn(self, node, next_dir, check_obstacle=False):
        self.target_dir = next_dir
        self.target_heading = DIR_HEADING[next_dir]
        self.last_decision_dist = self.travelled
        self.corridor_pts = []
        key = (node.node_id, next_dir)
        self.edge_traversals[key] = self.edge_traversals.get(key, 0) + 1
        self.pending_node = node if check_obstacle else None
        self.pending_dir = next_dir if check_obstacle else None
        self.state = self.TURN

    def step_dfs(self, node):
        # 1. Guided route (Dijkstra jump to distant UNTRIED frontier)
        if self.guided_route:
            expected_id, next_dir = self.guided_route[0]
            can_follow = node.node_id == expected_id and (
                node.branches.get(next_dir) != BLOCKED or self.is_goal_hop(node.node_id, next_dir)
            )
            if can_follow:
                self.guided_route.pop(0)
                if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
                    self.dfs_stack[-1].active_dir = next_dir
                if node.links.get(next_dir):
                    self.backtrack_target_id = node.links[next_dir][0]
                else:
                    self.backtrack_target_id = None
                self.command_turn(node, next_dir, check_obstacle=False)
                return
            self.guided_route.clear()

        # 1b. A remembered out-of-order pad is now the target -> route straight to it
        if self.goal_checkpoint is not None and self.plan_goal_route(node):
            return

        # 2. Explore highest-scoring local UNTRIED branch at `node`
        untried = node.untried_dirs()
        if untried:
            best_dir = max(
                untried,
                key=lambda d: self.score_branch(node.node_id, node.x, node.y, self.arrival_dir, d),
            )
            node.mark_branch(best_dir, EXPLORED)
            if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
                self.dfs_stack[-1].active_dir = best_dir
            self.returning_to_top = False
            self.backtrack_target_id = None
            delta = cardinal_delta(self.arrival_dir, best_dir)
            exits_str = "".join(DIR_NAMES[d] for d in sorted(node.branches))
            print(f"Stack[{len(self.dfs_stack)}] Node {node.node_id} [{exits_str}] "
                  f"({node.x:.2f}, {node.y:.2f}) -> {DIR_NAMES[best_dir]} (delta={delta:+d})")
            self.command_turn(node, best_dir, check_obstacle=True)
            return

        # 3. `node` has zero UNTRIED branches -> Pop stack and backtrack to parent junction
        if len(self.dfs_stack) > 1:
            exhausted = self.dfs_stack.pop()
            parent = self.dfs_stack[-1]
            ret_dir = exhausted.return_dir
            if node.branches.get(ret_dir) != BLOCKED:
                self.returning_to_top = False
                self.backtrack_target_id = parent.node_id
                print(f"Popped Node {exhausted.node_id} -> backtracking {DIR_NAMES[ret_dir]} "
                      f"to Parent Node {parent.node_id}")
                self.command_turn(node, ret_dir, check_obstacle=False)
                return

        # 4. Dijkstra to nearest UNTRIED node anywhere in map
        route = self.dijkstra_route(node.node_id, target_id=None, allow_soft_blocked=False)
        if route is None:
            route = self.dijkstra_route(node.node_id, target_id=None, allow_soft_blocked=True)
            if route:
                for nid, bdir in route:
                    if self.junctions[nid].branches.get(bdir) == BLOCKED:
                        self.junctions[nid].mark_branch(bdir, UNTRIED)

        if route:
            first_id, first_dir = route[0]
            if self.dfs_stack and self.dfs_stack[-1].node_id == first_id:
                self.dfs_stack[-1].active_dir = first_dir
            self.guided_route = route[1:]
            self.returning_to_top = False
            self.backtrack_target_id = self.junctions[first_id].links.get(first_dir, (None, None))[0]
            print(f"Frontier transfer from Node {node.node_id} -> {DIR_NAMES[first_dir]} "
                  f"({len(route)} hop(s))")
            self.command_turn(node, first_dir, check_obstacle=False)
            return

        print("All reachable maze branches explored: stopping.")
        self.state = self.STOPPED

    # --- Out-of-order checkpoint memory & return routing ---
    def record_checkpoint(self, color):
        """Remember a pad seen before it is due, anchored to the edge being explored."""
        if color not in CHECKPOINTS or color in self.checkpoint_map:
            return
        if CHECKPOINTS.index(color) < self.target_idx:
            return                                   # already completed
        # Only anchor while exploring forward: during backtracking/guided travel the stack
        # top's active_dir and last_decision_dist describe a different edge.
        if self.returning_to_top or self.backtrack_target_id is not None or not self.dfs_stack:
            return
        top = self.dfs_stack[-1]
        rec = CheckpointRecord(
            color=color,
            node_id=top.node_id,
            out_dir=top.active_dir,
            offset=max(0.0, self.travelled - self.last_decision_dist),
            x=self.x,
            y=self.y,
        )
        self.checkpoint_map[color] = rec
        print(f"CHECKPOINT {color} SEEN OUT OF ORDER: stored at Node {rec.node_id} "
              f"{DIR_NAMES[rec.out_dir]} +{rec.offset:.2f} m")

    def plan_next_checkpoint(self):
        """After a confirmation: if the next required color is already known, head back for it."""
        self.goal_checkpoint = None
        if self.target_idx >= len(CHECKPOINTS):
            return
        rec = self.checkpoint_map.get(CHECKPOINTS[self.target_idx])
        if rec is None:
            return
        rec.attempts = 0
        self.goal_checkpoint = rec
        self.guided_route.clear()
        print(f"Next checkpoint {rec.color} already known: routing to Node {rec.node_id} "
              f"{DIR_NAMES[rec.out_dir]}")
        if self.state == self.FOLLOW and not self.returning_to_top and self.backtrack_target_id is None:
            self.begin_goal_return()
        # else: the robot is already heading to a node; step_dfs there picks up the goal

    def begin_goal_return(self):
        """U-turn and drive back to the stack-top junction (no BLOCKED marking, unlike an abort)."""
        self.set_wheels(0.0, 0.0)
        self.obstacle_hits = 0
        self.guided_route.clear()
        self.corridor_pts = []
        self.returning_to_top = True
        self.dir_idx = heading_to_cardinal(self.heading)
        self.target_dir = turn_back(self.dir_idx)
        self.target_heading = DIR_HEADING[self.target_dir]
        self.state = self.ABORT_TURN

    def is_goal_hop(self, node_id, d):
        """True for the final hop onto the remembered pad's edge. That edge may be flagged BLOCKED
        only because it is a dead-end spur past the pad (handle_dead_end marks it), so it is
        still a valid target; GOAL_MAX_ATTEMPTS bounds a genuine obstacle."""
        g = self.goal_checkpoint
        return g is not None and g.node_id == node_id and g.out_dir == d

    def plan_goal_route(self, node):
        """Issue the first hop toward goal_checkpoint's edge. Returns True if a turn was commanded."""
        rec = self.goal_checkpoint
        if rec.attempts >= GOAL_MAX_ATTEMPTS:
            print(f"Checkpoint {rec.color} not found after {rec.attempts} tries: forgetting it.")
            self.checkpoint_map.pop(rec.color, None)
            self.goal_checkpoint = None
            return False
        route = None
        for soft in (False, True):
            _, route = self.dijkstra_shortest_path(node.node_id, rec.node_id, soft, allow_root=True)
            if route is not None:
                break
        if route is None:
            return False                              # unreachable for now: keep exploring
        steps = list(route) + [(rec.node_id, rec.out_dir)]
        first_id, first_dir = steps[0]
        if first_id != node.node_id:
            return False
        if node.branches.get(first_dir) == BLOCKED and not self.is_goal_hop(first_id, first_dir):
            return False
        rec.attempts += 1
        self.guided_route = steps[1:]
        if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
            self.dfs_stack[-1].active_dir = first_dir
        link = node.links.get(first_dir)
        self.backtrack_target_id = link[0] if link else None
        self.returning_to_top = False
        print(f"Goal route to {rec.color} from Node {node.node_id}: {len(steps)} hop(s), "
              f"try {rec.attempts}/{GOAL_MAX_ATTEMPTS}")
        self.command_turn(node, first_dir, check_obstacle=False)
        return True

    # --- PID Line Following & Bounded Line-Loss Recovery ---
    def follow_line(self, bits):
        count = sum(bits)
        if count == 0 or count > MAX_LINE_SENSORS:
            self.straight_stable_steps = 0
            self.lost_steps += 1
            if self.lost_steps <= LOST_GRACE_STEPS:
                self.set_wheels(CRUISE_SPEED * 0.45, CRUISE_SPEED * 0.45)
            elif self.lost_steps <= LOST_GRACE_STEPS + SEARCH_SWEEP_STEPS:
                sweep_step = self.lost_steps - LOST_GRACE_STEPS
                quarter = SEARCH_SWEEP_STEPS // 4
                if sweep_step <= quarter:
                    sweep_dir = self.last_side
                elif sweep_step <= 3 * quarter:
                    sweep_dir = -self.last_side
                else:
                    sweep_dir = self.last_side
                self.set_wheels(SEARCH_SPEED * sweep_dir, -SEARCH_SPEED * sweep_dir)
            else:
                if self.returning_to_top and self.dfs_stack:
                    top_node = self.junctions[self.dfs_stack[-1].node_id]
                    if math.hypot(self.x - top_node.x, self.y - top_node.y) <= 0.55:
                        self.set_wheels(0.0, 0.0)
                        self.lost_steps = 0
                        true_arrival = turn_back(self.dfs_stack[-1].active_dir)
                        self.arrival_dir = true_arrival
                        self.dir_idx = true_arrival
                        self.heading = DIR_HEADING[true_arrival]
                        self.x, self.y = top_node.x, top_node.y
                        self.returning_to_top = False
                        self.step_dfs(top_node)
                        return
                    self.lost_steps = LOST_GRACE_STEPS + 1
                    self.set_wheels(0.0, 0.0)
                    return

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

        # Cardinal yaw lock (within 18 deg) when tracking centered on a straight corridor
        if abs(err) <= 0.30 and abs(d_err) <= 0.12:
            self.straight_stable_steps += 1
            if self.straight_stable_steps >= 6:
                # Tracking a line stably => physical heading == corridor direction (dir_idx)
                card_err = angle_wrap(DIR_HEADING[self.dir_idx] - self.heading)
                if abs(card_err) < CARDINAL_LOCK_MAX:
                    self.heading = angle_wrap(self.heading + 0.15 * card_err)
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
        self.obstacle_hits = 0
        if self.dfs_stack and not self.returning_to_top:
            top = self.dfs_stack[-1]
            if self.backtrack_target_id is None and top.active_dir is not None:
                self.record_failed_branch(top.node_id, top.active_dir)
                print(f"{reason}: marked {DIR_NAMES[top.active_dir]} BLOCKED at Node {top.node_id}")
            elif self.backtrack_target_id is not None:
                self.backtrack_target_id = top.node_id
        self.guided_route.clear()
        self.corridor_pts = []
        self.returning_to_top = True
        self.dir_idx = heading_to_cardinal(self.heading)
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

        expected = CHECKPOINTS[self.target_idx] if self.target_idx < len(CHECKPOINTS) else None

        if color != expected:
            self.record_checkpoint(color)    # wrong order: remember where it is, keep exploring
            return

        if color == expected:
            self.target_idx += 1
            self.checkpoint_map.pop(color, None)
            self.blink_color = color
            self.blink_steps_left = BLINK_CYCLES * 2
            self.blink_timer = 0
            print(f"CHECKPOINT {color} CONFIRMED ({self.target_idx}/{len(CHECKPOINTS)})")

            # Synchronize DFS stack to current anchor so subsequent DFS or routing is clean
            if self.dfs_stack:
                active = self.dfs_stack[-1].active_dir
                self.rebuild_stack_to_node(self.dfs_stack[-1].node_id)
                self.dfs_stack[-1].active_dir = active   # rebuild resets it to N

            if color == "YELLOW":
                self.goal_checkpoint = None
                self.finish_target_dist = self.travelled + YELLOW_CENTER_DRIVE
                self.state = self.FINISH
                return

            self.plan_next_checkpoint()

    # --- Main Control Loop ---
    def run(self):
        cal_samples = []
        self.update_led()

        while self.robot.step(self.step_ms) != -1:
            self.steps += 1
            self.update_odometry()
            self.apply_axis_snap()
            graph_export.update(self)  # VIZ-REMOVE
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

            if self.front_val >= OBSTACLE_MID_PATH:
                self.obstacle_hits += 1
            else:
                self.obstacle_hits = 0

            if self.target_idx >= len(CHECKPOINTS) and self.state not in (self.FINISH, self.STOPPED):
                self.set_wheels(0.0, 0.0)
                self.led.set(LED_COLORS["YELLOW"])
                self.state = self.STOPPED

            # --- State Machine ---
            if self.state == self.FOLLOW:
                if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS:
                    self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f})")
                    continue

                cleared_last_turn = (self.travelled - self.last_turn_dist) >= JUNCTION_COOLDOWN_DIST
                pad_covers_bar = on_pad and sum(bits) >= 6

                left_bar = bits[0] and bits[1] and (bits[2] or bits[3])
                right_bar = bits[6] and bits[5] and (bits[4] or bits[3])
                full_bar = sum(bits) >= 5

                if cleared_last_turn and not pad_covers_bar and (left_bar or right_bar or full_bar):
                    self.outer_votes += 1
                    if left_bar:
                        self.left_hits += 1
                    if right_bar:
                        self.right_hits += 1
                else:
                    self.outer_votes = 0
                    self.left_hits = 0
                    self.right_hits = 0

                if self.outer_votes >= OUTER_CONFIRM_STEPS:
                    self.outer_votes = 0
                    self.straight_hits = 0
                    self.approach_start_dist = self.travelled
                    if abs(angle_wrap(DIR_HEADING[self.dir_idx] - self.heading)) < CARDINAL_LOCK_MAX:
                        self.arrival_dir = self.dir_idx       # trust the corridor direction
                    else:
                        self.arrival_dir = heading_to_cardinal(self.heading)
                    self.dir_idx = self.arrival_dir
                    self.state = self.APPROACH
                    continue

                self.follow_line(bits)

            elif self.state == self.APPROACH:
                if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS:
                    self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f}) during approach")
                    continue

                dist_in = self.travelled - self.approach_start_dist

                if dist_in <= CROSSBAR_WINDOW_END:
                    if bits[0] and (bits[1] or bits[2]):
                        self.left_hits += 1
                    if bits[6] and (bits[5] or bits[4]):
                        self.right_hits += 1

                if dist_in >= STRAIGHT_WINDOW_START:
                    if any(bits[2:5]):
                        self.straight_hits += 1

                if dist_in >= CROSSING_CLEAR_DIST:
                    self.set_wheels(0.0, 0.0)
                    seen_straight = self.straight_hits >= BRANCH_MIN_HITS
                    has_left = self.left_hits >= BRANCH_MIN_HITS
                    has_right = self.right_hits >= BRANCH_MIN_HITS

                    if not seen_straight and has_left and has_right:
                        if self.left_hits >= self.right_hits + 2:
                            has_right = False
                        elif self.right_hits >= self.left_hits + 2:
                            has_left = False

                    self.left_hits = 0
                    self.right_hits = 0
                    self.straight_hits = 0

                    entry_dir = turn_back(self.arrival_dir)
                    avail_dirs = [entry_dir]
                    if has_left:
                        avail_dirs.append(turn_left(self.arrival_dir))
                    if seen_straight:
                        avail_dirs.append(self.arrival_dir)
                    if has_right:
                        avail_dirs.append(turn_right(self.arrival_dir))
                    avail_dirs = list(dict.fromkeys(avail_dirs))
                    outgoing = [d for d in avail_dirs if d != entry_dir]

                    # A. Returning from dead end/obstacle/checkpoint -> arrive back at dfs_stack[-1]
                    if self.returning_to_top and self.dfs_stack:
                        top = self.dfs_stack[-1]
                        top_node = self.junctions[top.node_id]
                        if math.hypot(self.x - top_node.x, self.y - top_node.y) <= BACKTRACK_SNAP_RADIUS or len(outgoing) >= 2:
                            if top.active_dir is not None:
                                true_arrival = turn_back(top.active_dir)
                                shift = (true_arrival - self.arrival_dir) % 4
                                avail_dirs = list(dict.fromkeys((d + shift) % 4 for d in avail_dirs))
                                self.arrival_dir = true_arrival
                                self.dir_idx = true_arrival
                                self.heading = DIR_HEADING[true_arrival]
                            self.x, self.y = top_node.x, top_node.y
                            top_node.add_dirs(avail_dirs)
                            self.returning_to_top = False
                            self.step_dfs(top_node)
                            continue

                    # B. Backtracking or following guided shortest path -> snap to target node
                    if self.backtrack_target_id is not None and self.backtrack_target_id in self.junctions:
                        target_node = self.junctions[self.backtrack_target_id]
                        dist_to_target = math.hypot(self.x - target_node.x, self.y - target_node.y)
                        # Topology first: while backtracking, the first multi-way junction reached
                        # IS the target, whatever odometry says. Distance is only a fallback.
                        if dist_to_target <= BACKTRACK_SNAP_RADIUS or len(outgoing) >= 2:
                            if dist_to_target > BACKTRACK_SNAP_RADIUS:
                                print(f"Backtrack snap to Node {target_node.node_id}: odometry was "
                                      f"{dist_to_target:.2f} m off")
                            self.x, self.y = target_node.x, target_node.y
                            self.heading = DIR_HEADING[self.arrival_dir]
                            target_node.add_dirs(avail_dirs)
                            target_node.mark_branch(entry_dir, EXPLORED)
                            self.backtrack_target_id = None
                            self.rebuild_stack_to_node(target_node.node_id)
                            self.step_dfs(target_node)
                            continue

                    # Straight pass-through (no perpendicular exits)
                    if not outgoing or (len(outgoing) == 1 and outgoing[0] == self.arrival_dir):
                        self.state = self.FOLLOW
                        continue

                    # Pure 90° L-corner (no junction split) -> turn without pushing to stack
                    if len(outgoing) == 1:
                        next_dir = outgoing[0]
                        delta = cardinal_delta(self.arrival_dir, next_dir)
                        self.record_turn_node(self.x, self.y, delta, self.arrival_dir, next_dir)
                        self.corridor_pts.append((self.x, self.y))
                        self.target_dir = next_dir
                        self.target_heading = DIR_HEADING[next_dir]
                        self.pending_node = None
                        self.pending_dir = None
                        self.state = self.TURN
                        continue

                    # C. Multi-way Junction (3-way T or 4-way Cross) reached during forward exploration
                    parent_frame = self.dfs_stack[-1]
                    no_self_loop = (
                        parent_frame.node_id
                        if (self.travelled - self.last_decision_dist) < LOOP_MIN_TRAVEL
                        else None
                    )
                    known = self.find_loop_closure_junction(self.x, self.y, entry_dir, exclude_id=no_self_loop)
                    if known is not None:
                        self.x, self.y = known.x, known.y
                        known.add_dirs(avail_dirs)
                        self.link_corridor(parent_frame.node_id, parent_frame.active_dir, known.node_id, entry_dir)
                        print(f"Loop closure: Node {parent_frame.node_id}[{DIR_NAMES[parent_frame.active_dir]}] "
                              f"<-> Node {known.node_id}[{DIR_NAMES[entry_dir]}]; bouncing back.")
                        self.returning_to_top = True
                        self.backtrack_target_id = None
                        self.command_turn(known, entry_dir, check_obstacle=False)
                        continue

                    if self.backtrack_target_id is not None:
                        print(f"WARN: new junction while backtracking to Node {self.backtrack_target_id} "
                              f"at ({self.x:.2f}, {self.y:.2f})")

                    # Brand-new junction -> register, link to parent, and PUSH onto dfs_stack
                    node = self.register_junction(self.x, self.y, avail_dirs)
                    self.link_corridor(parent_frame.node_id, parent_frame.active_dir, node.node_id, entry_dir)
                    self.dfs_stack.append(
                        StackFrame(node_id=node.node_id, x=node.x, y=node.y, return_dir=entry_dir, active_dir=0)
                    )
                    self.step_dfs(node)
                else:
                    self.set_wheels(APPROACH_SPEED, APPROACH_SPEED)

            elif self.state == self.TURN:
                err = angle_wrap(self.target_heading - self.heading)
                line_captured = (
                    self.pending_node is None
                    and abs(err) <= TURN_CAPTURE_WINDOW
                    and 1 <= sum(bits[2:5]) <= 3
                )
                if abs(err) <= TURN_TOLERANCE or line_captured:
                    self.set_wheels(0.0, 0.0)
                    self.update_axis_anchor(self.target_dir)
                    self.dir_idx = self.target_dir
                    if abs(err) <= TURN_TOLERANCE:
                        self.heading = self.target_heading   # else keep measured yaw (line capture is coarse)
                    self.last_turn_dist = self.travelled
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.lost_steps = 0
                    self.straight_stable_steps = 0
                    self.front_buf.clear()
                    self.obstacle_hits = 0
                    if self.pending_node is not None and self.pending_dir is not None:
                        self.entry_check_phase = 0
                        self.entry_check_frames = 3
                        self.state = self.CHECK_ENTRY
                    elif any(bits[1:6]):
                        self.state = self.FOLLOW
                    else:
                        self.align_phase = 1
                        self.state = self.ALIGN_LINE
                else:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, TURN_MAX_SPEED)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)

            elif self.state == self.ALIGN_LINE:
                if any(bits[1:6]):
                    self.set_wheels(0.0, 0.0)
                    self.dir_idx = self.target_dir   # keep measured yaw; sweep offset is real
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.lost_steps = 0
                    self.state = self.FOLLOW
                    continue

                sweep_offset = (ENTRY_SWEEP_OFFSET, -ENTRY_SWEEP_OFFSET, 0.0)[self.align_phase - 1]
                sweep_target = angle_wrap(self.target_heading + sweep_offset)
                err = angle_wrap(sweep_target - self.heading)
                if abs(err) > TURN_TOLERANCE:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, 1.8)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)
                elif self.align_phase < 3:
                    self.align_phase += 1   # 1:+sweep, 2:-sweep, 3:return to target heading
                else:
                    self.set_wheels(0.0, 0.0)
                    self.heading = self.target_heading
                    self.state = self.FOLLOW

            elif self.state == self.CHECK_ENTRY:
                node = self.pending_node
                chosen_d = self.pending_dir

                if self.entry_check_phase == 0:
                    self.set_wheels(0.0, 0.0)
                    self.entry_check_frames -= 1
                    if self.entry_check_frames > 0:
                        continue

                    if self.front_val >= OBSTACLE_PRE_ENTRY:
                        self.pending_node = None
                        self.pending_dir = None
                        print(f"Pre-entry obstacle ({self.front_val:.0f}) at Node {node.node_id} "
                              f"{DIR_NAMES[chosen_d]}; marking BLOCKED.")
                        self.record_failed_branch(node.node_id, chosen_d)
                        self.step_dfs(node)
                        continue

                    if any(bits[1:6]):
                        self.pending_node = None
                        self.pending_dir = None
                        self.state = self.FOLLOW
                        continue

                    self.entry_check_phase = 1
                    continue

                if any(bits[1:6]):
                    self.set_wheels(0.0, 0.0)
                    self.pending_node = None
                    self.pending_dir = None
                    self.dir_idx = chosen_d
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.state = self.FOLLOW
                    continue

                sweep_offset = ENTRY_SWEEP_OFFSET if self.entry_check_phase == 1 else -ENTRY_SWEEP_OFFSET
                sweep_target = angle_wrap(self.target_heading + sweep_offset)
                err = angle_wrap(sweep_target - self.heading)
                if abs(err) > TURN_TOLERANCE:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, 1.8)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)
                elif self.entry_check_phase == 1:
                    self.entry_check_phase = 2
                else:
                    self.set_wheels(0.0, 0.0)
                    self.pending_node = None
                    self.pending_dir = None
                    if chosen_d not in node.links:
                        node.branches.pop(chosen_d, None)
                        print(f"Pruned phantom branch {DIR_NAMES[chosen_d]} at Node {node.node_id}.")
                    else:
                        print(f"No line at Node {node.node_id} {DIR_NAMES[chosen_d]} after sweep; marking BLOCKED.")
                        self.record_failed_branch(node.node_id, chosen_d)
                    self.step_dfs(node)

            elif self.state == self.ABORT_TURN:
                err = angle_wrap(self.target_heading - self.heading)
                line_captured = (
                    abs(err) <= TURN_CAPTURE_WINDOW
                    and 1 <= sum(bits[2:5]) <= 3
                )
                if abs(err) <= TURN_TOLERANCE or line_captured:
                    self.set_wheels(0.0, 0.0)
                    self.update_axis_anchor(self.target_dir)
                    self.dir_idx = self.target_dir
                    if abs(err) <= TURN_TOLERANCE:
                        self.heading = self.target_heading
                    self.last_turn_dist = -10.0
                    self.prev_err = 0.0
                    self.integral = 0.0
                    self.lost_steps = 0
                    self.straight_stable_steps = 0
                    self.front_buf.clear()
                    self.obstacle_hits = 0
                    if any(bits[1:6]):
                        self.state = self.FOLLOW
                    else:
                        self.align_phase = 1
                        self.state = self.ALIGN_LINE
                else:
                    w = clamp(TURN_GAIN * abs(err), TURN_MIN_SPEED, TURN_MAX_SPEED)
                    w = w if err > 0 else -w
                    self.set_wheels(-w, w)

            elif self.state == self.FINISH:
                if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS or self.travelled >= self.finish_target_dist:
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
        ElloCardinalStackController(Robot()).run()
    except RuntimeError as exc:
        print(f"CONTROLLER ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())