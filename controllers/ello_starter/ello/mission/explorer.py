"""The decision engine: strict stack-anchored DFS over the junction graph.

At every junction `step_dfs` picks, in priority order:
  1. the next hop of a guided route (shortest path to a far-away frontier or a remembered pad),
  2. the best-scoring UNTRIED branch here,
  3. a Dijkstra jump to the nearest junction anywhere that still has an UNTRIED branch (uses loop edges,
     so it beats retracing the DFS tree path),
  4. a pop of the DFS stack (backtrack to the parent) if no frontier is reachable over known edges,
  5. the same Dijkstra jump retrying soft-blocked edges,
  6. nothing left -> STOPPED.

The explorer also owns the "arrival" handlers that APPROACH calls once it knows what kind of crossing it
reached (returning to the stack top, backtracking to a target, a brand-new junction, a loop closure).
"""

from collections import namedtuple

from ..config import CFG
from ..geometry import (DIR_HEADING, DIR_NAMES, N, S, cardinal_delta, dirs_label, heading_to_cardinal,
                        turn_back)
from ..mapping import routing
from ..mapping.nodes import BLOCKED, EXPLORED, UNTRIED, StackFrame
from ..mapping.scoring import score_branch
from ..states import names

PendingEntry = namedtuple("PendingEntry", "node direction")


class Explorer:
    def __init__(self, ctx):
        self.ctx = ctx
        self.dfs_stack = [StackFrame(node_id=0, x=0.0, y=0.0, return_dir=S, active_dir=N)]
        self.returning_to_top = False
        self.backtrack_target_id = None      # node we are driving to (backtrack / guided hop)
        self.guided_route = []               # list[(node_id, next_dir)]
        self.last_decision_dist = -10.0      # odometer reading when the last turn was commanded
        self.arrival_dir = N                 # cardinal direction we entered the current crossing with
        self.target_dir = N                  # cardinal direction of the turn in progress
        self.pending = None                  # PendingEntry while a chosen branch is still unverified

    @property
    def target_heading(self):
        return DIR_HEADING[self.target_dir]

    # ------------------------------------------------------------------ turning
    def command_turn(self, node, next_dir, check_obstacle=False):
        ctx = self.ctx
        self.target_dir = next_dir
        self.last_decision_dist = ctx.odo.travelled
        ctx.graph.corridor_pts = []
        ctx.graph.count_traversal(node.node_id, next_dir)
        self.pending = PendingEntry(node, next_dir) if check_obstacle else None
        ctx.fsm.go(names.TURN)

    def turn_corner(self, next_dir):
        """Plain 90 degree corner: turn without touching the stack."""
        self.target_dir = next_dir
        self.pending = None
        self.ctx.fsm.go(names.TURN)

    def _set_active(self, node_id, direction):
        if self.dfs_stack and self.dfs_stack[-1].node_id == node_id:
            self.dfs_stack[-1].active_dir = direction

    # ------------------------------------------------------------------ decision
    def step_dfs(self, node):
        if (self._follow_guided_route(node)
                or (self.ctx.checkpoints.goal is not None and self._plan_goal_route(node))
                or self._explore_here(node)
                or self._transfer_to_frontier(node, allow_soft_blocked=False)
                or self._backtrack_to_parent(node)
                or self._transfer_to_frontier(node, allow_soft_blocked=True)):
            return
        print("All reachable maze branches explored: stopping.")
        self.ctx.fsm.go(names.STOPPED)

    def _follow_guided_route(self, node):
        if not self.guided_route:
            return False
        expected_id, next_dir = self.guided_route[0]
        can_follow = node.node_id == expected_id and (
            node.branches.get(next_dir) != BLOCKED or self._is_goal_hop(node.node_id, next_dir))
        if not can_follow:
            self.guided_route.clear()
            return False
        self.guided_route.pop(0)
        self._set_active(node.node_id, next_dir)
        link = node.links.get(next_dir)
        self.backtrack_target_id = link[0] if link else None
        self.command_turn(node, next_dir, check_obstacle=False)
        return True

    def _explore_here(self, node):
        untried = node.untried_dirs()
        if not untried:
            return False
        ctx = self.ctx
        best_dir = max(untried, key=lambda d: score_branch(
            ctx.graph, node.node_id, node.x, node.y, self.arrival_dir, d, ctx.odo.travelled, ctx.elapsed_s))
        node.mark_branch(best_dir, EXPLORED)
        self._set_active(node.node_id, best_dir)
        self.returning_to_top = False
        self.backtrack_target_id = None
        delta = cardinal_delta(self.arrival_dir, best_dir)
        print(f"Stack[{len(self.dfs_stack)}] Node {node.node_id} [{dirs_label(node.branches)}] "
              f"({node.x:.2f}, {node.y:.2f}) -> {DIR_NAMES[best_dir]} (delta={delta:+d})")
        self.command_turn(node, best_dir, check_obstacle=True)
        return True

    def _backtrack_to_parent(self, node):
        if len(self.dfs_stack) <= 1:
            return False
        exhausted = self.dfs_stack.pop()
        parent = self.dfs_stack[-1]
        ret_dir = exhausted.return_dir
        if node.branches.get(ret_dir) == BLOCKED:
            return False
        self.returning_to_top = False
        self.backtrack_target_id = parent.node_id
        print(f"Popped Node {exhausted.node_id} -> backtracking {DIR_NAMES[ret_dir]} "
              f"to Parent Node {parent.node_id}")
        self.command_turn(node, ret_dir, check_obstacle=False)
        return True

    def _transfer_to_frontier(self, node, allow_soft_blocked):
        graph = self.ctx.graph
        route = routing.route_to_frontier(graph, node.node_id, allow_soft_blocked=allow_soft_blocked)
        if not route:
            return False
        if allow_soft_blocked:
            for nid, bdir in route:
                if graph.junctions[nid].branches.get(bdir) == BLOCKED:
                    graph.junctions[nid].mark_branch(bdir, UNTRIED)
        first_id, first_dir = route[0]
        self._set_active(first_id, first_dir)
        self.guided_route = route[1:]
        self.returning_to_top = False
        self.backtrack_target_id = graph.junctions[first_id].links.get(first_dir, (None, None))[0]
        print(f"Frontier transfer from Node {node.node_id} -> {DIR_NAMES[first_dir]} ({len(route)} hop(s))")
        self.command_turn(node, first_dir, check_obstacle=False)
        return True

    # ------------------------------------------------------------------ out-of-order pad routing
    def _is_goal_hop(self, node_id, d):
        """True for the final hop onto the remembered pad's edge. That edge may be flagged BLOCKED only
        because it is a dead-end spur past the pad, so it is still a valid target; `goal_max_attempts`
        bounds a genuine obstacle."""
        g = self.ctx.checkpoints.goal
        return g is not None and g.node_id == node_id and g.out_dir == d

    def _plan_goal_route(self, node):
        """Issue the first hop toward the goal pad's edge. Returns True if a turn was commanded."""
        ctx = self.ctx
        rec = ctx.checkpoints.goal
        if rec.attempts >= CFG.graph.goal_max_attempts:
            print(f"Checkpoint {rec.color} not found after {rec.attempts} tries: forgetting it.")
            ctx.checkpoints.forget(rec)
            return False
        route = None
        for soft in (False, True):
            _, route = routing.shortest_path(ctx.graph, node.node_id, rec.node_id, soft, allow_root=True)
            if route is not None:
                break
        if route is None:
            return False                              # unreachable for now: keep exploring
        steps = list(route) + [(rec.node_id, rec.out_dir)]
        first_id, first_dir = steps[0]
        if first_id != node.node_id:
            return False
        if node.branches.get(first_dir) == BLOCKED and not self._is_goal_hop(first_id, first_dir):
            return False
        rec.attempts += 1
        self.guided_route = steps[1:]
        self._set_active(node.node_id, first_dir)
        link = node.links.get(first_dir)
        self.backtrack_target_id = link[0] if link else None
        self.returning_to_top = False
        print(f"Goal route to {rec.color} from Node {node.node_id}: {len(steps)} hop(s), "
              f"try {rec.attempts}/{CFG.graph.goal_max_attempts}")
        self.command_turn(node, first_dir, check_obstacle=False)
        return True

    # ------------------------------------------------------------------ aborts & U-turns
    def begin_goal_return(self):
        """U-turn and drive back to the stack-top junction (no BLOCKED marking, unlike an abort)."""
        self._u_turn_to_top()

    def trigger_midpath_abort(self, reason):
        """Obstacle or dead end: mark the current branch BLOCKED (if exploring forward) and U-turn."""
        ctx = self.ctx
        if self.dfs_stack and not self.returning_to_top:
            top = self.dfs_stack[-1]
            if self.backtrack_target_id is None and top.active_dir is not None:
                ctx.graph.record_failed_branch(top.node_id, top.active_dir)
                print(f"{reason}: marked {DIR_NAMES[top.active_dir]} BLOCKED at Node {top.node_id}")
            elif self.backtrack_target_id is not None:
                self.backtrack_target_id = top.node_id
        self._u_turn_to_top()

    def _u_turn_to_top(self):
        ctx = self.ctx
        ctx.hw.stop()
        ctx.obstacle.reset_hits()
        self.guided_route.clear()
        ctx.graph.corridor_pts = []
        self.returning_to_top = True
        ctx.odo.dir_idx = heading_to_cardinal(ctx.odo.heading)
        self.target_dir = turn_back(ctx.odo.dir_idx)
        ctx.fsm.go(names.ABORT_TURN)

    def handle_dead_end(self):
        ctx = self.ctx
        if ctx.checkpoints.all_done or ctx.fsm.is_in(names.FINISH, names.STOPPED):
            ctx.hw.stop()
            ctx.fsm.go(names.STOPPED)
            return
        self.trigger_midpath_abort(f"Dead end at ({ctx.odo.x:.2f}, {ctx.odo.y:.2f})")

    def on_line_search_exhausted(self):
        """FOLLOW lost the line for good: resume at the stack top if we are close, else it is a dead end."""
        ctx = self.ctx
        if self.returning_to_top and self.dfs_stack:
            top_node = ctx.graph.junctions[self.dfs_stack[-1].node_id]
            ctx.hw.stop()
            if ctx.odo.distance_to(top_node.x, top_node.y) <= CFG.motion.return_snap_radius:
                ctx.follower.lost_steps = 0
                self.resume_at_top()
            else:
                ctx.follower.rewind_search()
            return
        self.handle_dead_end()

    # ------------------------------------------------------------------ arrival handlers (from APPROACH)
    def on_return_arrival(self, ex):
        """Returning from a dead end / obstacle / goal U-turn: did we get back to the stack top?"""
        if not (self.returning_to_top and self.dfs_stack):
            return False
        top_node = self.ctx.graph.junctions[self.dfs_stack[-1].node_id]
        near = self.ctx.odo.distance_to(top_node.x, top_node.y) <= CFG.graph.backtrack_snap_radius
        if not (near or ex.is_multiway):
            return False
        self.resume_at_top(ex.avail_dirs)
        return True

    def resume_at_top(self, avail_dirs=None):
        """Snap to the stack-top junction (re-deriving our arrival direction from the stack) and decide."""
        ctx = self.ctx
        top = self.dfs_stack[-1]
        top_node = ctx.graph.junctions[top.node_id]
        if top.active_dir is not None:
            true_arrival = turn_back(top.active_dir)
            if avail_dirs is not None:
                shift = (true_arrival - self.arrival_dir) % 4
                avail_dirs = list(dict.fromkeys((d + shift) % 4 for d in avail_dirs))
            self.arrival_dir = true_arrival
            ctx.odo.face(true_arrival)
        ctx.odo.place(top_node.x, top_node.y)
        if avail_dirs is not None:
            top_node.add_dirs(avail_dirs)
        self.returning_to_top = False
        self.step_dfs(top_node)

    def on_backtrack_arrival(self, ex):
        """Backtracking / following a guided hop: did we reach the node we were driving to?"""
        graph = self.ctx.graph
        if self.backtrack_target_id is None or self.backtrack_target_id not in graph.junctions:
            return False
        odo = self.ctx.odo
        target = graph.junctions[self.backtrack_target_id]
        dist = odo.distance_to(target.x, target.y)
        # Topology first: while backtracking, the first multi-way junction reached IS the target,
        # whatever odometry says. Distance is only a fallback.
        if not (dist <= CFG.graph.backtrack_snap_radius or ex.is_multiway):
            return False
        if dist > CFG.graph.backtrack_snap_radius:
            print(f"Backtrack snap to Node {target.node_id}: odometry was {dist:.2f} m off")
        odo.place(target.x, target.y)
        odo.heading = DIR_HEADING[self.arrival_dir]
        target.add_dirs(ex.avail_dirs)
        target.mark_branch(ex.entry_dir, EXPLORED)
        self.backtrack_target_id = None
        self._resync_stack_to(target.node_id)
        self.step_dfs(target)
        return True

    def on_new_multiway(self, ex):
        """A 3-/4-way junction reached while exploring forward: close a loop or register a new node."""
        ctx = self.ctx
        graph, odo = ctx.graph, ctx.odo
        parent = self.dfs_stack[-1]
        no_self_loop = (parent.node_id
                        if (odo.travelled - self.last_decision_dist) < CFG.graph.loop_min_travel else None)
        known = graph.find_loop_closure_junction(odo.x, odo.y, ex.entry_dir, exclude_id=no_self_loop)
        if known is not None:
            odo.place(known.x, known.y)
            known.add_dirs(ex.avail_dirs)
            graph.link_corridor(parent.node_id, parent.active_dir, known.node_id, ex.entry_dir)
            print(f"Loop closure: Node {parent.node_id}[{DIR_NAMES[parent.active_dir]}] "
                  f"<-> Node {known.node_id}[{DIR_NAMES[ex.entry_dir]}]; continuing from it.")
            # Don't bounce back down the corridor we just came along: we are at a known junction, so
            # re-root the stack here and let step_dfs pick the next move (untried branch here, else the
            # shortest route to the nearest frontier).
            self.returning_to_top = False
            self.backtrack_target_id = None
            odo.heading = DIR_HEADING[self.arrival_dir]
            self._resync_stack_to(known.node_id)
            self.step_dfs(known)
            return

        if self.backtrack_target_id is not None:
            print(f"WARN: new junction while backtracking to Node {self.backtrack_target_id} "
                  f"at ({odo.x:.2f}, {odo.y:.2f})")

        node = graph.register_junction(odo.x, odo.y, ex.avail_dirs)
        graph.link_corridor(parent.node_id, parent.active_dir, node.node_id, ex.entry_dir)
        self.dfs_stack.append(StackFrame(node_id=node.node_id, x=node.x, y=node.y,
                                         return_dir=ex.entry_dir, active_dir=0))
        self.step_dfs(node)

    # ------------------------------------------------------------------ stack helpers
    def _resync_stack_to(self, node_id):
        stack = self.ctx.graph.stack_to(node_id)
        if stack is not None:
            self.dfs_stack = stack

    def resync_stack(self):
        """Rebuild the stack to its current top (shortest unblocked chain), preserving `active_dir`."""
        if not self.dfs_stack:
            return
        active = self.dfs_stack[-1].active_dir
        self._resync_stack_to(self.dfs_stack[-1].node_id)
        self.dfs_stack[-1].active_dir = active      # the rebuild resets it

    def checkpoint_anchor(self):
        """(node_id, out_dir, offset) of the edge being explored, or None when travelling backward /
        along a guided route (the stack top then describes a different edge)."""
        if self.returning_to_top or self.backtrack_target_id is not None or not self.dfs_stack:
            return None
        top = self.dfs_stack[-1]
        return top.node_id, top.active_dir, max(0.0, self.ctx.odo.travelled - self.last_decision_dist)
