"""good for world with diagnoal and not with diagnoal but returning to starting point in complex mazes"""

"""eLLo Stack-Anchored 8-Octant Topological Maze Solver (Orthogonal + Diagonal).

Octant Algebra (N = 0 at spawn (x=0.0, y=0.0), step = pi/4 rad):
- 0: N  ( 0.0 rad,      +x)
- 1: NE (-pi/4 rad,     +x, -y) -> Front-Right (+1)
- 2: E  (-pi/2 rad,         -y) -> Right       (+2)
- 3: SE (-3*pi/4 rad,   -x, -y) -> Back-Right  (+3)
- 4: S  ( pi rad,       -x)     -> U-turn      (+4)
- 5: SW (+3*pi/4 rad,   -x, +y) -> Back-Left   (-3)
- 6: W  (+pi/2 rad,         +y) -> Left        (-2)
- 7: NW (+pi/4 rad,     +x, +y) -> Front-Left  (-1)
"""

from collections import deque
from dataclasses import dataclass
import heapq
import math
import sys

from controller import Camera, Robot


# --- Hardware & Geometry (ROBOT_SPEC.md) ---
IR_NAMES = [f"ir_line_{i}" for i in range(7)]
IR_WEIGHTS = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)  # index 0 = robot-left (+y)

WHEEL_RADIUS = 0.10            # m
AXLE_LENGTH = 0.34             # m
SENSOR_FORWARD_OFFSET = 0.13   # m: IR array & cameras sit +0.13 m ahead of axle
CROSSING_CLEAR_DIST = 0.17     # m: clears cross-tape width before sampling straight/diagonal exits
QUARTER_PI = math.pi / 4.0
HALF_PI = math.pi / 2.0

# --- 8-Octant Discrete Directions (Left = -1/-2, Right = +1/+2) ---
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

# --- Speeds & PID ---
CRUISE_SPEED = 5.6
CURVE_MIN_SPEED = 2.2
APPROACH_SPEED = 2.8
TURN_MIN_SPEED = 1.0
TURN_MAX_SPEED = 2.8
TURN_GAIN = 2.9
TURN_TOLERANCE = 0.030         # rad (~1.7 deg)
KP, KI, KD = 1.15, 0.015, 0.65

# --- Sensing & Topological Node Matching ---
CALIBRATION_STEPS = 20
LINE_FRACTION = 0.36
MAX_LINE_SENSORS = 4
LOST_GRACE_STEPS = 10
SEARCH_SWEEP_STEPS = 85
SEARCH_SPEED = 1.4

OUTER_CONFIRM_STEPS = 3        # steps to confirm side/cross line entry
SIDE_MIN_HITS = 2              # minimum early outer-IR hits to confirm a 90° branch
DIAG_MIN_HITS = 2              # minimum late outer-IR hits to confirm a 45° diagonal branch
JUNCTION_COOLDOWN_DIST = 0.18  # m: travel required after a normal turn before next crossing
NODE_STRICT_RADIUS = 0.48      # m: unconditional junction match radius
NODE_PORT_RADIUS = 0.95        # m: loop-closure radius when entry octant is still UNTRIED
BACKTRACK_SNAP_RADIUS = 1.40   # m: generous snap radius when returning to known stack node
TURN_MATCH_RADIUS = 0.35       # m: deduplicate TURN nodes

# --- Three-Stage Obstacle Detection ---
OBSTACLE_PRE_ENTRY = 460.0     # stationary check before entering a chosen branch
OBSTACLE_SLOWDOWN = 380.0      # early warning zone to throttle speed smoothly
OBSTACLE_MID_PATH = 525.0      # hard stop + U-turn threshold (real obstacles read 535-660)
OBSTACLE_CONFIRM_STEPS = 2     # consecutive steps required to filter single-frame spikes

# --- Exploration Weights & Outward Frontier Bias ---
WEIGHT_LEFT = 1.35             # delta = -1 (-45°) or -2 (-90°)
WEIGHT_RIGHT = 1.30            # delta = +1 (+45°) or +2 (+90°)
WEIGHT_STRAIGHT = 1.05         # delta =  0 (0°)
WEIGHT_SHARP = 1.15            # delta = ±3 (±135°)
WEIGHT_REVERSE = 0.15          # delta =  4 (180°)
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

# --- Branch States ---
UNTRIED = "UNTRIED"
EXPLORED = "EXPLORED"
BLOCKED = "BLOCKED"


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
    delta: int                 # Signed octant delta (-2=-90°, -1=-45°, +1=+45°, +2=+90°)
    from_dir: int
    to_dir: int


class JunctionNode:
    def __init__(self, node_id, x, y, available_dirs):
        self.node_id = node_id
        self.x = x
        self.y = y
        self.branches = {d: UNTRIED for d in available_dirs}
        # dir (0..7) -> (neighbor_node_id, neighbor_entry_dir)
        self.links = {}

    def add_dirs(self, dirs, prevent_aliasing=False):
        """Register newly observed octants. When `prevent_aliasing` is True (on revisit),
        ignore single octants within ±45° of an already-EXPLORED/BLOCKED branch so crooked
        entry angles never create phantom UNTRIED duplicates of an explored corridor."""
        for d in dirs:
            if d in self.branches:
                continue
            if prevent_aliasing:
                aliased = any(
                    abs(octant_delta(existing_d, d)) == 1 and st != UNTRIED
                    for existing_d, st in self.branches.items()
                )
                if aliased:
                    continue
            self.branches[d] = UNTRIED

    def mark_branch(self, d, state):
        if self.branches.get(d) != BLOCKED or state == UNTRIED:
            self.branches[d] = state

    def untried_dirs(self):
        return [d for d, st in self.branches.items() if st == UNTRIED]


@dataclass
class StackFrame:
    node_id: int
    x: float
    y: float
    return_dir: int            # Octant direction pointing BACK toward parent node on stack
    active_dir: int            # Octant direction currently/last taken OUT of this node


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

        # Odometry & 8-Octant Discrete Heading (Start = N = 0 at (0.0, 0.0))
        self.x = 0.0
        self.y = 0.0
        self.dir_idx = N
        self.heading = DIR_HEADING[N]
        self.travelled = 0.0
        self.last_enc = None
        self.front_buf = deque(maxlen=3)
        self.front_val = 0.0
        self.obstacle_hits = 0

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
        self.early_left_hits = 0
        self.early_right_hits = 0
        self.late_left_hits = 0
        self.late_right_hits = 0
        self.last_turn_dist = -10.0

        # Topological Graph, Failure Ledger & Strict DFS Call Stack
        self.junctions = {}              # node_id -> JunctionNode
        self.turns = []                  # list[TurnNode]
        self.next_node_id = 0
        self.failed_edges = {}           # (node_id, octant_dir) -> failure count
        self.edge_traversals = {}        # (node_id, octant_dir) -> traversal count

        root = self.register_junction(0.0, 0.0, [N])
        root.mark_branch(N, EXPLORED)
        self.dfs_stack = [
            StackFrame(node_id=root.node_id, x=0.0, y=0.0, return_dir=S, active_dir=N)
        ]
        # Stack localization flags: the robot ALWAYS knows which stack frame it is leaving/returning to
        self.returning_to_top = False    # True after dead-end/obstacle U-turn back to dfs_stack[-1]
        self.backtrack_target_id = None  # Parent node_id when popping an exhausted frame

        # Out-of-order Checkpoint Stack Snapshots & Guided Routes
        self.checkpoint_records = {}     # color -> (anchor_node_id, branch_dir, stack_copy)
        self.guided_route = []           # list[(node_id, next_dir)]
        self.guided_is_checkpoint = False

        # State Machine Registers
        self.state = self.FOLLOW
        self.approach_start_dist = 0.0
        self.arrival_dir = N
        self.target_dir = N
        self.target_heading = DIR_HEADING[N]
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

    # --- Node Registry, Edge Subdivision & Failure Ledger ---
    def register_junction(self, x, y, dirs):
        node = JunctionNode(self.next_node_id, x, y, dirs)
        self.junctions[self.next_node_id] = node
        self.next_node_id += 1
        return node

    def link_corridor(self, src_id, src_dir, dst_id, dst_entry_dir):
        """Link bidirectional corridor ports and prune stale shortcut links if subdivided."""
        if src_id == dst_id and src_dir == dst_entry_dir:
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

        src.links[src_dir] = (dst_id, dst_entry_dir)
        dst.links[dst_entry_dir] = (src_id, src_dir)
        src.mark_branch(src_dir, EXPLORED)
        dst.mark_branch(dst_entry_dir, EXPLORED)

    def record_failed_branch(self, node_id, branch_dir):
        """Record a failed/blocked branch in the ledger and mark both endpoints BLOCKED."""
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

    def find_loop_closure_junction(self, x, y, entry_dir):
        """Match an already-mapped junction during forward exploration.
        Uses strict radius (0.48 m) OR port-verified radius (0.95 m) when `entry_dir`
        is still UNTRIED on that node (guaranteeing we don't merge with an already-used port)."""
        best_strict = None
        best_strict_dist = NODE_STRICT_RADIUS
        best_port = None
        best_port_dist = NODE_PORT_RADIUS

        for node in self.junctions.values():
            if node.node_id == 0:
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
        """Reconstruct a cycle-free `dfs_stack` from Root(0) to `target_id` over graph links."""
        queue = deque([0])
        parent = {0: None}  # node_id -> (prev_id, exit_dir, entry_dir)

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

    def dijkstra_route(self, start_id, target_id=None, allow_soft_blocked=False):
        """Shortest path over mapped graph edges.
        - If `target_id` is None: routes to nearest node (excluding Root 0) with `untried_dirs()`.
        - If `target_id` is given: routes directly to `target_id`."""
        dist = {start_id: 0}
        parent = {start_id: None}  # node_id -> (prev_id, exit_dir)
        pq = [(0, start_id)]

        while pq:
            cost, curr_id = heapq.heappop(pq)
            if cost > dist.get(curr_id, float("inf")):
                continue
            curr = self.junctions[curr_id]

            reached = (
                (curr_id == target_id)
                if target_id is not None
                else (curr_id != 0 and curr_id != start_id and bool(curr.untried_dirs()))
            )
            if reached:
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
                    base_cost = 40
                else:
                    base_cost = 1

                traversals = self.edge_traversals.get((curr_id, d), 0)
                loop_penalty = 20 * max(0, traversals - 1)
                new_cost = cost + base_cost + loop_penalty
                if new_cost < dist.get(nbr_id, float("inf")):
                    dist[nbr_id] = new_cost
                    parent[nbr_id] = (curr_id, d)
                    heapq.heappush(pq, (new_cost, nbr_id))
        return None

    def build_guided_route_to_checkpoint(self, color):
        """Compute LCA route on `dfs_stack` (with Dijkstra fallback) to reach a saved checkpoint."""
        record = self.checkpoint_records.get(color)
        if not record:
            return False
        anchor_id, branch_dir, target_stack = record

        route = []
        lca_idx = 0
        limit = min(len(self.dfs_stack), len(target_stack))
        while lca_idx < limit and self.dfs_stack[lca_idx].node_id == target_stack[lca_idx].node_id:
            lca_idx += 1
        lca_idx -= 1

        if lca_idx >= 0:
            for i in range(len(self.dfs_stack) - 1, lca_idx, -1):
                frame = self.dfs_stack[i]
                route.append((frame.node_id, frame.return_dir))
            for i in range(lca_idx, len(target_stack) - 1):
                saved = target_stack[i]
                route.append((saved.node_id, saved.active_dir))
        elif self.dfs_stack:
            curr_id = self.dfs_stack[-1].node_id
            graph_path = self.dijkstra_route(curr_id, target_id=anchor_id, allow_soft_blocked=True)
            if graph_path is not None:
                route.extend(graph_path)

        if branch_dir is not None:
            route.append((anchor_id, branch_dir))

        self.guided_route = route
        self.guided_is_checkpoint = len(route) > 0
        return self.guided_is_checkpoint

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

    # --- 8-Octant Branch Scoring with Outward Frontier Bias ---
    def score_branch(self, node_id, node_x, node_y, arrival_dir, cand_dir):
        """Score an UNTRIED octant direction (orthogonal or diagonal) to push outward."""
        delta = octant_delta(arrival_dir, cand_dir)
        if delta in (-1, -2):         # Left 45° or 90°
            base = WEIGHT_LEFT + (0.03 if delta == -1 else 0.0)
        elif delta in (1, 2):        # Right 45° or 90°
            base = WEIGHT_RIGHT + (0.03 if delta == 1 else 0.0)
        elif delta == 0:             # Straight
            base = WEIGHT_STRAIGHT
        elif abs(delta) == 3:        # Sharp 135° diagonal
            base = WEIGHT_SHARP
        else:                        # 180° Reverse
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
            if 0.35 < dist <= 3.5:
                align = (hx * dx + hy * dy) / dist
                if align > 0.88:
                    visited_align = max(visited_align, align)

        # 3. Bonus for heading outward from the centroid of mapped junctions
        outward_bonus = 0.0
        if len(self.junctions) >= 2:
            cx = sum(j.x for j in self.junctions.values()) / len(self.junctions)
            cy = sum(j.y for j in self.junctions.values()) / len(self.junctions)
            ox, oy = node_x - cx, node_y - cy
            od = math.hypot(ox, oy)
            if od > 0.25:
                outward_bonus = OUTWARD_FRONTIER_BONUS * max(0.0, (hx * ox + hy * oy) / od)

        # 4. Penalize branches with prior failure history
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
        key = (node.node_id, next_dir)
        self.edge_traversals[key] = self.edge_traversals.get(key, 0) + 1
        self.pending_node = node if check_obstacle else None
        self.pending_dir = next_dir if check_obstacle else None
        self.state = self.TURN

    def step_dfs(self, node):
        """Execute one step of Stack-Anchored DFS at `node`:
        1) Follow active guided route (checkpoint LCA or frontier transfer).
        2) Pick highest-scoring local UNTRIED branch on `node`.
        3) Pop exhausted frame and backtrack deterministically to parent frame.
        4) Global Dijkstra recovery if a bridge edge was blocked or disconnected."""
        # 1. Guided route (checkpoint retrieval or graph transfer to distant UNTRIED frontier)
        if self.guided_route:
            expected_id, next_dir = self.guided_route[0]
            can_follow = (
                node.node_id == expected_id
                and (self.guided_is_checkpoint or node.branches.get(next_dir) != BLOCKED)
            )
            if can_follow:
                self.guided_route.pop(0)
                is_final_cp_spur = self.guided_is_checkpoint and not self.guided_route
                if not self.guided_route:
                    self.guided_is_checkpoint = False
                if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
                    self.dfs_stack[-1].active_dir = next_dir
                if not is_final_cp_spur and node.links.get(next_dir):
                    self.backtrack_target_id = node.links[next_dir][0]
                else:
                    self.backtrack_target_id = None
                self.command_turn(node, next_dir, check_obstacle=False)
                return
            self.guided_route.clear()
            self.guided_is_checkpoint = False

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
            delta = octant_delta(self.arrival_dir, best_dir)
            print(f"Stack[{len(self.dfs_stack)}] Node {node.node_id} ({node.x:.2f}, {node.y:.2f}) "
                  f"-> {DIR_NAMES[best_dir]} (delta={delta:+d})")
            self.command_turn(node, best_dir, check_obstacle=True)
            return

        # 3. `node` has zero UNTRIED branches -> Pop stack and backtrack to parent junction
        if len(self.dfs_stack) > 2:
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

        # 4. At stack base (or return edge blocked) -> Dijkstra to nearest UNTRIED node anywhere in map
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
            self.guided_is_checkpoint = False
            self.returning_to_top = False
            self.backtrack_target_id = self.junctions[first_id].links.get(first_dir, (None, None))[0]
            print(f"Frontier transfer from Node {node.node_id} -> {DIR_NAMES[first_dir]} "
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

        # 8-Octant yaw lock when tracking centered on a straight orthogonal or diagonal corridor
        if abs(err) <= 0.30 and abs(d_err) <= 0.12:
            self.straight_stable_steps += 1
            if self.straight_stable_steps >= 4:
                nearest_oct = heading_to_octant(self.heading)
                oct_err = angle_wrap(DIR_HEADING[nearest_oct] - self.heading)
                if abs(oct_err) < math.radians(18):
                    self.dir_idx = nearest_oct
                    self.heading = angle_wrap(self.heading + 0.12 * oct_err)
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
                # Blocked while backtracking -> keep stack aligned with the node we return to
                self.backtrack_target_id = top.node_id
        self.guided_route.clear()
        self.guided_is_checkpoint = False
        self.returning_to_top = True
        self.dir_idx = heading_to_octant(self.heading)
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

        if color not in self.checkpoint_records and self.dfs_stack:
            top = self.dfs_stack[-1]
            stack_copy = [
                StackFrame(f.node_id, f.x, f.y, f.return_dir, f.active_dir)
                for f in self.dfs_stack
            ]
            self.checkpoint_records[color] = (top.node_id, top.active_dir, stack_copy)
            print(f"Saved stack path to {color} (Node {top.node_id} via {DIR_NAMES[top.active_dir]}, "
                  f"depth {len(stack_copy)})")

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
            if next_color and next_color in self.checkpoint_records:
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
                if cleared_last_turn and not pad_covers_bar and (bits[0] or bits[6] or sum(bits) >= 5):
                    self.outer_votes += 1
                    if bits[0] or bits[1]:
                        self.early_left_hits += 1
                    if bits[5] or bits[6]:
                        self.early_right_hits += 1
                else:
                    self.outer_votes = 0
                    self.early_left_hits = 0
                    self.early_right_hits = 0

                if self.outer_votes >= OUTER_CONFIRM_STEPS:
                    self.outer_votes = 0
                    self.late_left_hits = 0
                    self.late_right_hits = 0
                    self.approach_start_dist = self.travelled
                    self.arrival_dir = heading_to_octant(self.heading)
                    self.dir_idx = self.arrival_dir
                    self.state = self.APPROACH
                    continue

                self.follow_line(bits)

            elif self.state == self.APPROACH:
                if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS:
                    self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f}) during approach")
                    continue

                dist_in = self.travelled - self.approach_start_dist
                if dist_in <= SENSOR_FORWARD_OFFSET:
                    if bits[0] or bits[1]:
                        self.early_left_hits += 1
                    if bits[5] or bits[6]:
                        self.early_right_hits += 1
                else:
                    if bits[0] or (bits[1] and not bits[2]):
                        self.late_left_hits += 1
                    if bits[6] or (bits[5] and not bits[4]):
                        self.late_right_hits += 1

                if dist_in >= CROSSING_CLEAR_DIST:
                    self.set_wheels(0.0, 0.0)
                    seen_straight = any(bits[2:5])
                    left_90 = self.early_left_hits >= SIDE_MIN_HITS
                    right_90 = self.early_right_hits >= SIDE_MIN_HITS
                    left_45 = (self.late_left_hits >= DIAG_MIN_HITS) or (
                        bits[0] and (not seen_straight or not bits[1])
                    )
                    right_45 = (self.late_right_hits >= DIAG_MIN_HITS) or (
                        bits[6] and (not seen_straight or not bits[5])
                    )
                    self.early_left_hits = 0
                    self.early_right_hits = 0
                    self.late_left_hits = 0
                    self.late_right_hits = 0

                    entry_dir = turn_back(self.arrival_dir)
                    avail_dirs = [entry_dir]
                    if left_90:
                        avail_dirs.append(turn_left_90(self.arrival_dir))
                    if left_45:
                        avail_dirs.append(turn_left_45(self.arrival_dir))
                    if seen_straight:
                        avail_dirs.append(self.arrival_dir)
                    if right_45:
                        avail_dirs.append(turn_right_45(self.arrival_dir))
                    if right_90:
                        avail_dirs.append(turn_right_90(self.arrival_dir))
                    avail_dirs = list(dict.fromkeys(avail_dirs))

                    outgoing = [d for d in avail_dirs if d != entry_dir]

                    # A. Returning from dead end/obstacle -> deterministically arrive back at dfs_stack[-1]
                    if self.returning_to_top and self.dfs_stack:
                        top = self.dfs_stack[-1]
                        top_node = self.junctions[top.node_id]
                        if math.hypot(self.x - top_node.x, self.y - top_node.y) <= BACKTRACK_SNAP_RADIUS or len(outgoing) >= 2:
                            self.x, self.y = top_node.x, top_node.y
                            top_node.add_dirs(avail_dirs, prevent_aliasing=True)
                            self.returning_to_top = False
                            self.step_dfs(top_node)
                            continue

                    # B. Backtracking along a known graph edge -> deterministically snap to target parent
                    if self.backtrack_target_id is not None and self.backtrack_target_id in self.junctions:
                        target_node = self.junctions[self.backtrack_target_id]
                        dist_to_target = math.hypot(self.x - target_node.x, self.y - target_node.y)
                        if dist_to_target <= BACKTRACK_SNAP_RADIUS:
                            self.x, self.y = target_node.x, target_node.y
                            target_node.add_dirs(avail_dirs, prevent_aliasing=True)
                            target_node.mark_branch(entry_dir, EXPLORED)
                            self.backtrack_target_id = None
                            self.rebuild_stack_to_node(target_node.node_id)
                            self.step_dfs(target_node)
                            continue

                    # Pure L-corner / 45°-bend (no junction split) -> turn without pushing to stack
                    if not outgoing or (len(outgoing) == 1 and outgoing[0] == self.arrival_dir):
                        self.state = self.FOLLOW
                        continue

                    if len(outgoing) == 1:
                        next_dir = outgoing[0]
                        delta = octant_delta(self.arrival_dir, next_dir)
                        self.record_turn_node(self.x, self.y, delta, self.arrival_dir, next_dir)
                        self.target_dir = next_dir
                        self.target_heading = DIR_HEADING[next_dir]
                        self.pending_node = None
                        self.pending_dir = None
                        self.state = self.TURN
                        continue

                    # C. Multi-way Junction reached during forward exploration
                    parent_frame = self.dfs_stack[-1]
                    known = self.find_loop_closure_junction(self.x, self.y, entry_dir)
                    if known is not None:
                        # Loop closure onto an already-mapped junction!
                        # Link both ends, mark EXPLORED, and immediately bounce back to dfs_stack[-1].
                        self.x, self.y = known.x, known.y
                        known.add_dirs(avail_dirs, prevent_aliasing=True)
                        self.link_corridor(parent_frame.node_id, parent_frame.active_dir, known.node_id, entry_dir)
                        print(f"Loop closure: Node {parent_frame.node_id}[{DIR_NAMES[parent_frame.active_dir]}] "
                              f"<-> Node {known.node_id}[{DIR_NAMES[entry_dir]}]; bouncing back.")
                        self.returning_to_top = True
                        self.backtrack_target_id = None
                        self.command_turn(known, entry_dir, check_obstacle=False)
                        continue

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
                    self.obstacle_hits = 0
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
                        print(f"Pre-entry obstacle ({self.front_val:.0f}) at Node {node.node_id} "
                              f"{DIR_NAMES[chosen_d]}; marking BLOCKED.")
                        self.record_failed_branch(node.node_id, chosen_d)
                        self.step_dfs(node)
                    elif any(bits[1:6]):
                        self.state = self.FOLLOW
                    elif bits[0] or bits[6]:
                        adj_dir = turn_left_45(chosen_d) if bits[0] else turn_right_45(chosen_d)
                        if node.branches.get(adj_dir) in (EXPLORED, BLOCKED):
                            print(f"Snap target {DIR_NAMES[adj_dir]} at Node {node.node_id} already "
                                  f"{node.branches[adj_dir]}; rejecting {DIR_NAMES[chosen_d]}.")
                            self.record_failed_branch(node.node_id, chosen_d)
                            self.step_dfs(node)
                        else:
                            if chosen_d in node.branches and chosen_d not in node.links:
                                del node.branches[chosen_d]
                            node.add_dirs([adj_dir])
                            node.mark_branch(adj_dir, EXPLORED)
                            if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
                                self.dfs_stack[-1].active_dir = adj_dir
                            print(f"Snap-aligned Node {node.node_id} branch {DIR_NAMES[chosen_d]} "
                                  f"-> {DIR_NAMES[adj_dir]}")
                            self.command_turn(node, adj_dir, check_obstacle=False)
                    else:
                        print(f"No line at Node {node.node_id} {DIR_NAMES[chosen_d]}; marking BLOCKED.")
                        self.record_failed_branch(node.node_id, chosen_d)
                        self.step_dfs(node)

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
                    self.obstacle_hits = 0
                    self.state = self.FOLLOW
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
        ElloDiscreteStackController(Robot()).run()
    except RuntimeError as exc:
        print(f"CONTROLLER ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())