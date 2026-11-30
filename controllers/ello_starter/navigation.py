"""Maze graph, exploration strategy, checkpoint routing, and navigation state."""

from collections import deque
from dataclasses import dataclass
import heapq
import math

from sensor_processing import has_split_clusters
from utils import (
    SENSOR_FORWARD_OFFSET,
    CROSSING_CLEAR_DIST,
    N,
    S,
    DIR_NAMES,
    DIR_HEADING,
    APPROACH_SPEED,
    TURN_TOLERANCE,
    OUTER_WINDOW_LEN,
    OUTER_MIN_VOTES,
    SIDE_MIN_HITS,
    DIAG_MIN_HITS,
    JUNCTION_COOLDOWN_DIST,
    NODE_STRICT_RADIUS,
    NODE_PORT_RADIUS,
    BACKTRACK_SNAP_RADIUS,
    MIN_SELF_LOOP_DIST,
    TURN_MATCH_RADIUS,
    ENTRY_SWEEP_ANGLE,
    OBSTACLE_PRE_ENTRY,
    OBSTACLE_MID_PATH,
    OBSTACLE_CONFIRM_STEPS,
    WEIGHT_LEFT,
    WEIGHT_RIGHT,
    WEIGHT_STRAIGHT,
    WEIGHT_SHARP,
    WEIGHT_REVERSE,
    START_RESISTANCE_MAX,
    VISITED_REGION_PENALTY,
    OUTWARD_FRONTIER_BONUS,
    RESISTANCE_RAMP_DIST,
    RESISTANCE_RAMP_TIME,
    CHECKPOINTS,
    LED_COLORS,
    PAD_CONFIRM_FRAMES,
    PAD_EXIT_FRAMES,
    START_BOX_RADIUS,
    BLINK_HALF_STEPS,
    BLINK_CYCLES,
    YELLOW_CENTER_DRIVE,
    UNTRIED,
    EXPLORED,
    BLOCKED,
    REASON_DEAD_END,
    REASON_OBSTACLE,
    clamp,
    angle_wrap,
    heading_to_octant,
    octant_delta,
    turn_left_90,
    turn_right_90,
    turn_left_45,
    turn_right_45,
    turn_back,
)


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

    def prune_aliased_siblings(self, resolved_dir):
        """Remove unlinked ±45° sibling octants that were double-sampled from the same branch."""
        for step in (-1, 1):
            adj = (resolved_dir + step) % 8
            if self.branches.get(adj) == UNTRIED and adj not in self.links:
                del self.branches[adj]

    def mark_branch(self, d, state):
        if self.branches.get(d) != BLOCKED or state == UNTRIED:
            self.branches[d] = state
        if state in (EXPLORED, BLOCKED):
            self.prune_aliased_siblings(d)

    def untried_dirs(self):
        return [d for d, st in self.branches.items() if st == UNTRIED]


@dataclass
class StackFrame:
    node_id: int
    x: float
    y: float
    return_dir: int            # Octant direction pointing BACK toward parent node on stack
    active_dir: object = None  # Optional[int]: octant currently/last taken OUT of this node



class ElloDiscreteStackController:
    FOLLOW = "FOLLOW"
    APPROACH = "APPROACH"
    TURN = "TURN"
    CHECK_ENTRY = "CHECK_ENTRY"
    ABORT_TURN = "ABORT_TURN"
    FINISH = "FINISH"
    STOPPED = "STOPPED"

    def __init__(self, hardware, sensors, odometry, drive):
        self.hardware = hardware
        self.sensors = sensors
        self.odometry = odometry
        self.drive = drive
        self.step_ms = hardware.step_ms
        self.dir_idx = N
        self.front_val = 0.0
        self.obstacle_hits = 0

        # Line following and crossing detection
        self.outer_window = deque(maxlen=OUTER_WINDOW_LEN)
        self.early_left_hits = 0
        self.early_right_hits = 0
        self.late_left_hits = 0
        self.late_right_hits = 0
        self.last_turn_dist = -10.0

        # Topological Graph, Undirected Corridor Ledger & Pruned DFS Stack
        self.junctions = {}              # node_id -> JunctionNode
        self.turns = []                  # list[TurnNode]
        self.next_node_id = 0
        self.failed_edges = {}           # (node_id, octant_dir) -> failure count
        self.block_reason = {}           # (node_id, octant_dir) -> "DEAD_END" | "OBSTACLE"
        self.corridor_traversals = {}    # frozenset({(u, du), (v, dv)}) -> symmetric count
        self.corridor_length = {}        # frozenset({(u, du), (v, dv)}) -> driven length (m)
        self.half_edge_traversals = {}   # (node_id, octant_dir) -> count before linking

        root = self.register_junction(0.0, 0.0, [N])
        root.mark_branch(N, EXPLORED)
        self.dfs_stack = [
            StackFrame(node_id=root.node_id, x=0.0, y=0.0, return_dir=S, active_dir=N)
        ]
        self.returning_to_top = False
        self.backtrack_target_id = None
        self.active_edge = (root.node_id, N)
        self.edge_start_dist = 0.0
        self.soft_retry_done = False

        # Out-of-order Checkpoint Stack Snapshots & Guided Routes
        self.checkpoint_records = {}     # color -> dict with both corridor endpoints & stack
        self.pending_checkpoint_target = None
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
        self.entry_sweep_phase = 0
        self.entry_base_heading = 0.0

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


    @property
    def x(self):
        return self.odometry.x

    @x.setter
    def x(self, value):
        self.odometry.x = value

    @property
    def y(self):
        return self.odometry.y

    @y.setter
    def y(self, value):
        self.odometry.y = value

    @property
    def heading(self):
        return self.odometry.heading

    @heading.setter
    def heading(self, value):
        self.odometry.heading = value

    @property
    def travelled(self):
        return self.odometry.travelled

    @travelled.setter
    def travelled(self, value):
        self.odometry.travelled = value


    def get_corridor_key(self, node_id, branch_dir):
        node = self.junctions.get(node_id)
        if node is not None and branch_dir in node.links:
            nbr_id, nbr_dir = node.links[branch_dir]
            return frozenset(((node_id, branch_dir), (nbr_id, nbr_dir)))
        return frozenset(((node_id, branch_dir),))


    def get_edge_traversals(self, node_id, branch_dir):
        key = self.get_corridor_key(node_id, branch_dir)
        if key in self.corridor_traversals:
            return self.corridor_traversals[key]
        return self.half_edge_traversals.get((node_id, branch_dir), 0)


    def increment_edge_traversal(self, node_id, branch_dir):
        self.half_edge_traversals[(node_id, branch_dir)] = (
            self.half_edge_traversals.get((node_id, branch_dir), 0) + 1
        )
        key = self.get_corridor_key(node_id, branch_dir)
        self.corridor_traversals[key] = self.corridor_traversals.get(key, 0) + 1


    def get_edge_length(self, node_id, branch_dir):
        key = self.get_corridor_key(node_id, branch_dir)
        if key in self.corridor_length:
            return self.corridor_length[key]
        node = self.junctions.get(node_id)
        if node is not None and branch_dir in node.links:
            nbr_id, _ = node.links[branch_dir]
            nbr = self.junctions.get(nbr_id)
            if nbr is not None:
                return max(0.20, math.hypot(node.x - nbr.x, node.y - nbr.y))
        return 0.50


    def register_junction(self, x, y, dirs):
        node = JunctionNode(self.next_node_id, x, y, dirs)
        self.junctions[self.next_node_id] = node
        self.next_node_id += 1
        return node


    def update_checkpoint_corridor_end(self, src_id, src_dir, dst_id, dst_entry_dir):
        """Attach the opposite junction endpoint to any memorized checkpoint on this corridor."""
        for rec in self.checkpoint_records.values():
            if rec["anchor_id"] == src_id and rec["branch_dir"] == src_dir:
                rec["dest_id"] = dst_id
                rec["dest_dir"] = dst_entry_dir
            elif rec["anchor_id"] == dst_id and rec["branch_dir"] == dst_entry_dir:
                rec["dest_id"] = src_id
                rec["dest_dir"] = src_dir


    def link_corridor(self, src_id, src_dir, dst_id, dst_entry_dir, measured_dist=None):
        """Link bidirectional corridor ports, merge symmetric traversal/length stats,
        and prune stale shortcut links if subdivided."""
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

        key = frozenset(((src_id, src_dir), (dst_id, dst_entry_dir)))
        combined_trav = max(
            self.corridor_traversals.get(key, 0),
            self.half_edge_traversals.get((src_id, src_dir), 0)
            + self.half_edge_traversals.get((dst_id, dst_entry_dir), 0),
            1,
        )
        self.corridor_traversals[key] = combined_trav

        euclid = max(0.20, math.hypot(src.x - dst.x, src.y - dst.y))
        if measured_dist is not None and measured_dist >= 0.15:
            prev = self.corridor_length.get(key)
            self.corridor_length[key] = min(prev, measured_dist) if prev is not None else measured_dist
        elif key not in self.corridor_length:
            self.corridor_length[key] = euclid

        self.update_checkpoint_corridor_end(src_id, src_dir, dst_id, dst_entry_dir)


    def record_failed_branch(self, node_id, branch_dir, reason=REASON_DEAD_END):
        """Record a failed/blocked branch with its cause (`DEAD_END` vs `OBSTACLE`)."""
        node = self.junctions.get(node_id)
        if node is None:
            return
        key = (node_id, branch_dir)
        self.failed_edges[key] = self.failed_edges.get(key, 0) + 1
        if self.block_reason.get(key) != REASON_DEAD_END:
            self.block_reason[key] = reason
        node.mark_branch(branch_dir, BLOCKED)

        if branch_dir in node.links:
            nbr_id, nbr_dir = node.links[branch_dir]
            nbr_key = (nbr_id, nbr_dir)
            self.failed_edges[nbr_key] = self.failed_edges.get(nbr_key, 0) + 1
            if self.block_reason.get(nbr_key) != REASON_DEAD_END:
                self.block_reason[nbr_key] = reason
            nbr = self.junctions.get(nbr_id)
            if nbr is not None:
                nbr.mark_branch(nbr_dir, BLOCKED)


    def find_loop_closure_junction(self, x, y, entry_dir, avail_dirs, strict_only=False):
        """Match an already-mapped junction using topological branch-shape compatibility,
        self-loop distance protection, and drift-tolerant radii."""
        best_strict = None
        best_strict_dist = NODE_STRICT_RADIUS
        best_port = None
        best_port_dist = NODE_PORT_RADIUS

        src_id, _ = self.active_edge
        edge_dist = self.travelled - self.edge_start_dist

        for node in self.junctions.values():
            if node.node_id == 0:
                continue
            if node.node_id == src_id and edge_dist < MIN_SELF_LOOP_DIST:
                continue

            stored = set(node.branches)
            shape_ok = all(
                d in stored
                or any((d + k) % 8 in stored for k in (-1, 1))
                or (d == entry_dir and d not in stored)
                for d in avail_dirs
            )
            if not shape_ok:
                continue

            d = math.hypot(node.x - x, node.y - y)
            if d <= best_strict_dist:
                best_strict_dist = d
                best_strict = node
            if not strict_only:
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


    def prune_exhausted_stack(self):
        """Pop stack frames that no longer have any UNTRIED exits (keeping Root 0)."""
        while len(self.dfs_stack) > 1:
            top_node = self.junctions.get(self.dfs_stack[-1].node_id)
            if top_node is not None and top_node.untried_dirs():
                break
            self.dfs_stack.pop()


    def rebuild_stack_to_node(self, target_id):
        """Reconstruct a cycle-free `dfs_stack` from Root(0) to `target_id` over graph links."""
        dist = {0: 0.0}
        parent = {0: None}  # node_id -> (prev_id, exit_dir, entry_dir)
        pq = [(0.0, 0)]

        while pq:
            cost, curr_id = heapq.heappop(pq)
            if cost > dist.get(curr_id, float("inf")):
                continue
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
                    new_stack.append(StackFrame(nid, jnode.x, jnode.y, entry_dir, None))
                self.dfs_stack = new_stack
                return

            curr = self.junctions[curr_id]
            for d, (nbr_id, nbr_entry) in curr.links.items():
                if curr.branches.get(d) == BLOCKED and curr_id != 0:
                    continue
                new_cost = cost + self.get_edge_length(curr_id, d)
                if new_cost < dist.get(nbr_id, float("inf")):
                    dist[nbr_id] = new_cost
                    parent[nbr_id] = (curr_id, d, nbr_entry)
                    heapq.heappush(pq, (new_cost, nbr_id))


    def dijkstra_route(self, start_id, target_id=None, allow_soft_blocked=False):
        """Shortest physical-distance path over mapped graph edges, strongly penalizing
        re-traversal of already-used corridors so alternate cycles are preferred."""
        dist = {start_id: 0.0}
        parent = {start_id: None}  # node_id -> (prev_id, exit_dir)
        pq = [(0.0, start_id)]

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
                if nbr_id == 0 and target_id != 0:
                    continue
                is_blocked = curr.branches.get(d) == BLOCKED
                fails = self.failed_edges.get((curr_id, d), 0)
                if is_blocked:
                    if not allow_soft_blocked or fails > 1:
                        continue

                length = self.get_edge_length(curr_id, d)
                if is_blocked:
                    edge_cost = 60.0 * length
                else:
                    traversals = self.get_edge_traversals(curr_id, d)
                    if traversals == 0:
                        edge_cost = length
                    elif traversals == 1:
                        edge_cost = 8.0 * length
                    else:
                        edge_cost = 30.0 * length * traversals

                new_cost = cost + edge_cost
                if new_cost < dist.get(nbr_id, float("inf")):
                    dist[nbr_id] = new_cost
                    parent[nbr_id] = (curr_id, d)
                    heapq.heappush(pq, (new_cost, nbr_id))
        return None


    def build_guided_route_to_checkpoint(self, color, current_node_id=None):
        """Route to whichever linked endpoint of a memorized checkpoint is physically cheapest."""
        record = self.checkpoint_records.get(color)
        if not record:
            return False

        start_id = current_node_id if current_node_id is not None else (
            self.dfs_stack[-1].node_id if self.dfs_stack else None
        )
        if start_id is None:
            return False

        candidates = []
        if record["anchor_id"] != 0:
            candidates.append((record["anchor_id"], record["branch_dir"]))
        if record.get("dest_id") is not None and record["dest_id"] != 0:
            candidates.append((record["dest_id"], record["dest_dir"]))

        best_route = None
        best_cost = float("inf")
        for end_id, spur_dir in candidates:
            if start_id == end_id:
                cand_route = [(end_id, spur_dir)] if spur_dir is not None else []
            else:
                path = self.dijkstra_route(start_id, target_id=end_id, allow_soft_blocked=True)
                if path is None:
                    continue
                cand_route = list(path)
                if spur_dir is not None:
                    cand_route.append((end_id, spur_dir))

            route_cost = sum(self.get_edge_length(nid, d) for nid, d in cand_route)
            if route_cost < best_cost:
                best_cost = route_cost
                best_route = cand_route

        if best_route is None and record["anchor_id"] != 0:
            target_stack = record["stack"]
            anchor_id = record["anchor_id"]
            branch_dir = record["branch_dir"]
            lca_idx = 0
            limit = min(len(self.dfs_stack), len(target_stack))
            while lca_idx < limit and self.dfs_stack[lca_idx].node_id == target_stack[lca_idx].node_id:
                lca_idx += 1
            lca_idx = max(1, lca_idx - 1)
            if lca_idx < len(self.dfs_stack) and lca_idx < len(target_stack):
                fallback = []
                for i in range(len(self.dfs_stack) - 1, lca_idx, -1):
                    frame = self.dfs_stack[i]
                    fallback.append((frame.node_id, frame.return_dir))
                for i in range(lca_idx, len(target_stack) - 1):
                    saved = target_stack[i]
                    if saved.active_dir is not None:
                        fallback.append((saved.node_id, saved.active_dir))
                if branch_dir is not None:
                    fallback.append((anchor_id, branch_dir))
                best_route = fallback

        self.guided_route = best_route if best_route is not None else []
        self.guided_is_checkpoint = len(self.guided_route) > 0
        if self.guided_is_checkpoint:
            hops = " -> ".join(f"N{nid}[{DIR_NAMES[d]}]" for nid, d in self.guided_route)
            print(f"Guided route to memorized {color}: {hops}")
        return self.guided_is_checkpoint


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
            if 0.35 < dist <= 4.0:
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

        prior_fails = self.failed_edges.get((node_id, cand_dir), 0)
        prior_trav = self.get_edge_traversals(node_id, cand_dir)

        return (
            base
            + outward_bonus
            - ramp * START_RESISTANCE_MAX * origin_align
            - VISITED_REGION_PENALTY * visited_align
            - 0.60 * prior_fails
            - 1.20 * prior_trav
        )


    def command_turn(self, node, next_dir, check_obstacle=False):
        self.target_dir = next_dir
        self.target_heading = DIR_HEADING[next_dir]
        self.active_edge = (node.node_id, next_dir)
        self.edge_start_dist = self.travelled
        self.increment_edge_traversal(node.node_id, next_dir)
        self.pending_node = node if check_obstacle else None
        self.pending_dir = next_dir if check_obstacle else None
        self.state = self.TURN


    def tremaux_fallback(self, node, entry_dir):
        """Re-scan corridors with lowest symmetric traversal count (< 2), avoiding `entry_dir`
        unless it is the only valid exit, so unfound checkpoints/missed forks are discovered."""
        candidates = []
        for d in node.branches:
            if node.links.get(d, (None, None))[0] == 0:
                continue
            if node.branches.get(d) == BLOCKED and self.block_reason.get((node.node_id, d)) == REASON_DEAD_END:
                continue
            marks = self.get_edge_traversals(node.node_id, d)
            if marks < 2:
                candidates.append((marks, d))
        if not candidates:
            return None

        non_entry = [(m, d) for m, d in candidates if d != entry_dir]
        pool = non_entry if non_entry else candidates
        return min(
            pool,
            key=lambda item: (
                item[0],
                -self.score_branch(node.node_id, node.x, node.y, self.arrival_dir, item[1]),
            ),
        )[1]


    def step_dfs(self, node):
        """Execute one navigation step at `node`:
        0) Route to any active memorized checkpoint.
        1) Follow active guided route (checkpoint retrieval or frontier transfer).
        2) Pick highest-scoring local UNTRIED branch on `node`.
        3) Prune stack & route via physical-length anti-retracing Dijkstra to nearest frontier.
        4) If checkpoints remain unfound, run Trémaux re-scan and single-failure retry."""
        # 0. Ensure return route to an active memorized checkpoint is built from `node`
        if self.pending_checkpoint_target is not None:
            if not self.guided_route or self.guided_route[0][0] != node.node_id:
                if not self.build_guided_route_to_checkpoint(
                    self.pending_checkpoint_target, current_node_id=node.node_id
                ):
                    self.pending_checkpoint_target = None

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

        # 3. `node` has zero UNTRIED branches -> prune stack & route via Dijkstra to nearest frontier
        self.prune_exhausted_stack()
        route = self.dijkstra_route(node.node_id, target_id=None, allow_soft_blocked=False)
        if route is None:
            route = self.dijkstra_route(node.node_id, target_id=None, allow_soft_blocked=True)
            if route:
                for nid, bdir in route:
                    if (
                        self.junctions[nid].branches.get(bdir) == BLOCKED
                        and self.failed_edges.get((nid, bdir), 0) <= 1
                    ):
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

        # 4. Never stop prematurely while checkpoints are still unfound:
        #    (a) Re-open single-failure blocked branches once in case a missed/offset corridor was blocked
        if self.target_idx < len(CHECKPOINTS) and not self.soft_retry_done:
            reopened = 0
            for jn in self.junctions.values():
                if jn.node_id == 0:
                    continue
                for d, st in list(jn.branches.items()):
                    if st == BLOCKED and self.failed_edges.get((jn.node_id, d), 0) <= 1:
                        jn.mark_branch(d, UNTRIED)
                        reopened += 1
            if reopened > 0:
                self.soft_retry_done = True
                print(f"Checkpoints incomplete ({self.target_idx}/{len(CHECKPOINTS)}); "
                      f"re-probing {reopened} single-failure branch(es).")
                self.step_dfs(node)
                return

        #    (b) Trémaux re-scan across mapped corridors (< 2 marks) to catch missed forks/pads
        if self.target_idx < len(CHECKPOINTS):
            entry_dir = turn_back(self.arrival_dir)
            tremaux_dir = self.tremaux_fallback(node, entry_dir)
            if tremaux_dir is not None:
                if self.dfs_stack and self.dfs_stack[-1].node_id == node.node_id:
                    self.dfs_stack[-1].active_dir = tremaux_dir
                self.returning_to_top = False
                self.backtrack_target_id = node.links.get(tremaux_dir, (None, None))[0]
                marks = self.get_edge_traversals(node.node_id, tremaux_dir)
                print(f"Trémaux re-scan at Node {node.node_id} -> {DIR_NAMES[tremaux_dir]} "
                      f"(pass {marks + 1}/2, seeking {CHECKPOINTS[self.target_idx]})")
                self.command_turn(node, tremaux_dir, check_obstacle=False)
                return

        print("All reachable maze branches explored: stopping.")
        self.state = self.STOPPED


    def trigger_midpath_abort(self, reason):
        self.set_wheels(0.0, 0.0)
        self.obstacle_hits = 0
        block_cat = REASON_DEAD_END if "Dead end" in reason else REASON_OBSTACLE

        src_id, out_dir = self.active_edge
        if not self.returning_to_top:
            if self.backtrack_target_id is None and out_dir is not None:
                self.record_failed_branch(src_id, out_dir, reason=block_cat)
                print(f"{reason}: marked {DIR_NAMES[out_dir]} BLOCKED ({block_cat}) at Node {src_id}")
            elif self.backtrack_target_id is not None:
                self.record_failed_branch(src_id, out_dir, reason=block_cat)
                self.backtrack_target_id = src_id

        if self.pending_checkpoint_target is None:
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


    def update_led(self):
        if self.blink_steps_left > 0:
            self.blink_timer -= 1
            if self.blink_timer <= 0:
                lit = (self.blink_steps_left % 2 == 0)
                self.hardware.set_led(LED_COLORS[self.blink_color if lit else None])
                self.blink_steps_left -= 1
                self.blink_timer = BLINK_HALF_STEPS
            return
        if self.target_idx >= len(CHECKPOINTS):
            self.hardware.set_led(LED_COLORS["YELLOW"])
            return
        self.hardware.set_led(LED_COLORS[CHECKPOINTS[self.target_idx]])


    def memorize_checkpoint(self, color, expected):
        """Record any checkpoint discovered out of order with both corridor endpoints."""
        if color in self.checkpoint_records or not self.dfs_stack:
            return
        anchor_id, branch_dir = self.active_edge
        anchor_node = self.junctions.get(anchor_id)
        dest_id, dest_dir = (
            anchor_node.links.get(branch_dir, (None, None))
            if anchor_node is not None else (None, None)
        )
        stack_copy = [
            StackFrame(f.node_id, f.x, f.y, f.return_dir, f.active_dir)
            for f in self.dfs_stack
        ]
        self.checkpoint_records[color] = {
            "anchor_id": anchor_id,
            "branch_dir": branch_dir,
            "dest_id": dest_id,
            "dest_dir": dest_dir,
            "x": self.x,
            "y": self.y,
            "stack": stack_copy,
        }
        if color != expected:
            seq_num = CHECKPOINTS.index(color) + 1
            print(f"Memorized {color} (#{seq_num}, found while seeking {expected}) "
                  f"at Node {anchor_id}[{DIR_NAMES[branch_dir]}] ({self.x:.2f}, {self.y:.2f}); "
                  f"continuing exploration.")


    def activate_next_memorized_checkpoint(self, just_confirmed):
        """Route immediately to the next required checkpoint if it was already memorized."""
        if self.target_idx >= len(CHECKPOINTS):
            return
        next_color = CHECKPOINTS[self.target_idx]
        if next_color in self.checkpoint_records:
            self.pending_checkpoint_target = next_color
            print(f"{just_confirmed} confirmed -> routing directly to memorized {next_color}!")
            self.build_guided_route_to_checkpoint(next_color, current_node_id=self.active_edge[0])


    def process_checkpoint(self, color):
        if color == "GREEN" and math.hypot(self.x, self.y) < START_BOX_RADIUS:
            return

        expected = CHECKPOINTS[self.target_idx] if self.target_idx < len(CHECKPOINTS) else None
        self.memorize_checkpoint(color, expected)

        if color == expected:
            self.target_idx += 1
            self.blink_color = color
            self.blink_steps_left = BLINK_CYCLES * 2
            self.blink_timer = 0
            if self.pending_checkpoint_target == color:
                self.pending_checkpoint_target = None
                self.guided_route.clear()
                self.guided_is_checkpoint = False
            print(f"CHECKPOINT {color} CONFIRMED ({self.target_idx}/{len(CHECKPOINTS)})")
            if color == "YELLOW":
                self.finish_target_dist = self.travelled + YELLOW_CENTER_DRIVE
                self.state = self.FINISH
                return

            self.activate_next_memorized_checkpoint(color)



    def set_wheels(self, left_v, right_v):
        self.drive.set_wheels(left_v, right_v)

    def follow_line(self, bits):
        heading, direction = self.drive.follow_line(
            bits, self.heading, self.front_val, self.handle_dead_end
        )
        if heading is not None:
            self.heading = heading
        if direction is not None:
            self.dir_idx = direction

    def park_on_yellow(self, bits):
        self.drive.park_on_yellow(bits)


    def observe_pad(self, raw_pad):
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

    def process_step(self, bits, on_pad, front_val):
        self.front_val = front_val
        if self.front_val >= OBSTACLE_MID_PATH:
            self.obstacle_hits += 1
        else:
            self.obstacle_hits = 0

        if self.target_idx >= len(CHECKPOINTS) and self.state not in (self.FINISH, self.STOPPED):
            self.set_wheels(0.0, 0.0)
            self.hardware.set_led(LED_COLORS["YELLOW"])
            self.state = self.STOPPED

        # --- State Machine ---
        if self.state == self.FOLLOW:
            if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS:
                self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f})")
                return
            cleared_last_turn = (self.travelled - self.last_turn_dist) >= JUNCTION_COOLDOWN_DIST
            pad_covers_bar = on_pad and sum(bits) >= 6
            split_fork = has_split_clusters(bits)
            outer_hit = bool(bits[0] or bits[6] or sum(bits) >= 5 or split_fork)
            if cleared_last_turn and not pad_covers_bar:
                self.outer_window.append(1 if outer_hit else 0)
                if outer_hit:
                    if bits[0] or bits[1]:
                        self.early_left_hits += 1
                    if bits[5] or bits[6]:
                        self.early_right_hits += 1
            else:
                self.outer_window.clear()
                self.early_left_hits = 0
                self.early_right_hits = 0

            if len(self.outer_window) >= OUTER_MIN_VOTES and sum(self.outer_window) >= OUTER_MIN_VOTES:
                self.outer_window.clear()
                self.late_left_hits = 0
                self.late_right_hits = 0
                self.approach_start_dist = self.travelled
                self.arrival_dir = heading_to_octant(self.heading)
                self.dir_idx = self.arrival_dir
                self.state = self.APPROACH
                return
            self.follow_line(bits)

        elif self.state == self.APPROACH:
            if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS:
                self.trigger_midpath_abort(f"Obstacle ({self.front_val:.0f}) during approach")
                return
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
                left_45 = (self.late_left_hits >= DIAG_MIN_HITS) or (
                    bits[0] and (not seen_straight or not bits[1])
                )
                right_45 = (self.late_right_hits >= DIAG_MIN_HITS) or (
                    bits[6] and (not seen_straight or not bits[5])
                )
                # Prevent a single 45° diagonal from also registering as a 90° perpendicular branch
                left_90 = (self.early_left_hits >= SIDE_MIN_HITS) and (
                    not left_45 or self.early_left_hits >= SIDE_MIN_HITS + 2
                )
                right_90 = (self.early_right_hits >= SIDE_MIN_HITS) and (
                    not right_45 or self.early_right_hits >= SIDE_MIN_HITS + 2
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
                src_id, src_dir = self.active_edge
                measured_corridor_dist = self.travelled - self.edge_start_dist

                # A. Returning from dead end/obstacle -> arrive back at anchor node
                if self.returning_to_top:
                    top_node = self.junctions.get(src_id)
                    if top_node is not None and math.hypot(self.x - top_node.x, self.y - top_node.y) <= (BACKTRACK_SNAP_RADIUS + 0.50):
                        self.x, self.y = top_node.x, top_node.y
                        top_node.add_dirs(avail_dirs, prevent_aliasing=True)
                        top_node.mark_branch(entry_dir, EXPLORED)
                        self.returning_to_top = False
                        self.rebuild_stack_to_node(top_node.node_id)
                        self.step_dfs(top_node)
                        return
                # B. Following guided route along a known graph edge -> drift-proof snap & re-anchor
                if self.backtrack_target_id is not None and self.backtrack_target_id in self.junctions:
                    target_node = self.junctions[self.backtrack_target_id]
                    expected_len = self.get_edge_length(src_id, src_dir)
                    dist_to_target = math.hypot(self.x - target_node.x, self.y - target_node.y)
                    arrived_by_radius = dist_to_target <= BACKTRACK_SNAP_RADIUS
                    arrived_by_topology = (
                        len(outgoing) >= 2
                        and measured_corridor_dist >= 0.55 * expected_len
                        and dist_to_target <= BACKTRACK_SNAP_RADIUS + 0.85
                    )
                    if arrived_by_radius or arrived_by_topology:
                        self.x, self.y = target_node.x, target_node.y
                        target_node.add_dirs(avail_dirs, prevent_aliasing=True)
                        target_node.mark_branch(entry_dir, EXPLORED)
                        self.backtrack_target_id = None
                        self.rebuild_stack_to_node(target_node.node_id)
                        self.step_dfs(target_node)
                        return
                # Guard against immediately re-triggering on the departure junction
                if measured_corridor_dist < MIN_SELF_LOOP_DIST:
                    dep_node = self.junctions.get(src_id)
                    if dep_node is not None and math.hypot(self.x - dep_node.x, self.y - dep_node.y) <= NODE_STRICT_RADIUS:
                        self.state = self.FOLLOW
                        return
                # Pure straight continuation -> keep following
                if not outgoing or (len(outgoing) == 1 and outgoing[0] == self.arrival_dir):
                    self.state = self.FOLLOW
                    return
                # Check if a 1-exit crossing actually lands on an already-mapped junction
                if len(outgoing) == 1:
                    strict_revisit = self.find_loop_closure_junction(
                        self.x, self.y, entry_dir, avail_dirs, strict_only=True
                    )
                    if strict_revisit is not None:
                        self.x, self.y = strict_revisit.x, strict_revisit.y
                        strict_revisit.add_dirs(avail_dirs, prevent_aliasing=True)
                        self.link_corridor(
                            src_id, src_dir, strict_revisit.node_id, entry_dir, measured_corridor_dist
                        )
                        self.rebuild_stack_to_node(strict_revisit.node_id)
                        self.step_dfs(strict_revisit)
                        return
                    # Pure L-corner / 45°-bend -> turn without splitting corridor
                    next_dir = outgoing[0]
                    delta = octant_delta(self.arrival_dir, next_dir)
                    self.record_turn_node(self.x, self.y, delta, self.arrival_dir, next_dir)
                    self.target_dir = next_dir
                    self.target_heading = DIR_HEADING[next_dir]
                    self.pending_node = None
                    self.pending_dir = None
                    self.state = self.TURN
                    return
                # C. Multi-way Junction reached during forward exploration
                known = self.find_loop_closure_junction(self.x, self.y, entry_dir, avail_dirs)
                if known is not None:
                    self.x, self.y = known.x, known.y
                    known.add_dirs(avail_dirs, prevent_aliasing=True)
                    self.link_corridor(src_id, src_dir, known.node_id, entry_dir, measured_corridor_dist)
                    self.rebuild_stack_to_node(known.node_id)
                    self.returning_to_top = False
                    self.backtrack_target_id = None
                    print(f"Loop closure: Node {src_id}[{DIR_NAMES[src_dir]}] "
                          f"<-> Node {known.node_id}[{DIR_NAMES[entry_dir]}]; continuing from Node {known.node_id}.")
                    self.step_dfs(known)
                    return
                # Brand-new junction -> register, link to departure node, and PUSH onto dfs_stack
                node = self.register_junction(self.x, self.y, avail_dirs)
                self.link_corridor(src_id, src_dir, node.node_id, entry_dir, measured_corridor_dist)
                self.dfs_stack.append(
                    StackFrame(node_id=node.node_id, x=node.x, y=node.y, return_dir=entry_dir, active_dir=None)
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
                self.drive.reset_line_state()
                self.sensors.reset_front_filter()
                self.obstacle_hits = 0
                if self.pending_node is not None and self.pending_dir is not None:
                    self.entry_check_frames = 3
                    self.entry_sweep_phase = 0
                    self.entry_base_heading = self.target_heading
                    self.state = self.CHECK_ENTRY
                else:
                    self.state = self.FOLLOW
            else:
                self.drive.turn(err)

        elif self.state == self.CHECK_ENTRY:
            node = self.pending_node
            chosen_d = self.pending_dir

            # Guard against sliding into an adjacent EXPLORED/BLOCKED branch at ±45°
            adjacent_used = any(
                abs(octant_delta(other_d, chosen_d)) == 1 and st in (EXPLORED, BLOCKED)
                for other_d, st in node.branches.items()
            )
            centered_line = any(bits[2:5])

            if self.front_val >= OBSTACLE_PRE_ENTRY:
                self.set_wheels(0.0, 0.0)
                self.pending_node = None
                self.pending_dir = None
                print(f"Pre-entry obstacle ({self.front_val:.0f}) at Node {node.node_id} "
                      f"{DIR_NAMES[chosen_d]}; marking BLOCKED.")
                self.record_failed_branch(node.node_id, chosen_d, reason=REASON_OBSTACLE)
                self.step_dfs(node)
            elif adjacent_used and not centered_line and self.entry_sweep_phase == 0:
                self.set_wheels(0.0, 0.0)
                self.pending_node = None
                self.pending_dir = None
                print(f"Rejected aliased branch {DIR_NAMES[chosen_d]} at Node {node.node_id} "
                      f"(adjacent to already-explored branch); marking BLOCKED.")
                self.record_failed_branch(node.node_id, chosen_d, reason=REASON_DEAD_END)
                self.step_dfs(node)
            elif any(bits[1:6]):
                self.set_wheels(0.0, 0.0)
                self.pending_node = None
                self.pending_dir = None
                self.dir_idx = chosen_d
                self.state = self.FOLLOW
            elif self.entry_sweep_phase == 0:
                self.set_wheels(0.0, 0.0)
                self.entry_check_frames -= 1
                if self.entry_check_frames <= 0:
                    if bits[0] or bits[6]:
                        adj_dir = turn_left_45(chosen_d) if bits[0] else turn_right_45(chosen_d)
                        self.pending_node = None
                        self.pending_dir = None
                        if node.branches.get(adj_dir) in (EXPLORED, BLOCKED):
                            print(f"Snap target {DIR_NAMES[adj_dir]} at Node {node.node_id} already "
                                  f"{node.branches[adj_dir]}; rejecting {DIR_NAMES[chosen_d]}.")
                            self.record_failed_branch(node.node_id, chosen_d, reason=REASON_DEAD_END)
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
                        # Micro-sweep left (+22°) then right (-22°) to catch lines offset during crossing clear
                        self.entry_sweep_phase = 1
            elif self.entry_sweep_phase == 1:
                target_sweep = angle_wrap(self.entry_base_heading + ENTRY_SWEEP_ANGLE)
                err = angle_wrap(target_sweep - self.heading)
                if abs(err) <= TURN_TOLERANCE:
                    self.entry_sweep_phase = 2
                else:
                    self.drive.search_turn(err)
            elif self.entry_sweep_phase == 2:
                target_sweep = angle_wrap(self.entry_base_heading - ENTRY_SWEEP_ANGLE)
                err = angle_wrap(target_sweep - self.heading)
                if abs(err) <= TURN_TOLERANCE:
                    self.entry_sweep_phase = 3
                else:
                    self.drive.search_turn(err)
            else:
                err = angle_wrap(self.entry_base_heading - self.heading)
                if abs(err) <= TURN_TOLERANCE:
                    self.set_wheels(0.0, 0.0)
                    self.pending_node = None
                    self.pending_dir = None
                    print(f"No line at Node {node.node_id} {DIR_NAMES[chosen_d]}; marking BLOCKED.")
                    self.record_failed_branch(node.node_id, chosen_d, reason=REASON_DEAD_END)
                    self.step_dfs(node)
                else:
                    self.drive.search_turn(err)

        elif self.state == self.ABORT_TURN:
            err = angle_wrap(self.target_heading - self.heading)
            if abs(err) <= TURN_TOLERANCE:
                self.set_wheels(0.0, 0.0)
                self.dir_idx = self.target_dir
                self.heading = self.target_heading
                self.last_turn_dist = -10.0  # Immediate junction sensing after U-turn
                self.drive.reset_line_state()
                self.sensors.reset_front_filter()
                self.obstacle_hits = 0
                self.state = self.FOLLOW
            else:
                self.drive.turn(err)

        elif self.state == self.FINISH:
            if self.obstacle_hits >= OBSTACLE_CONFIRM_STEPS or self.travelled >= self.finish_target_dist:
                self.set_wheels(0.0, 0.0)
                self.hardware.set_led(LED_COLORS["YELLOW"])
                print(f"MISSION COMPLETE at ({self.x:.2f}, {self.y:.2f}); wheels stopped.")
                self.state = self.STOPPED
            else:
                self.park_on_yellow(bits)

        else:  # STOPPED
            self.set_wheels(0.0, 0.0)

