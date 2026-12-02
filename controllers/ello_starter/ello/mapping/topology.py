"""The topological map: junction registry, corridor links, loop closure and the failure ledger."""

import math
from collections import deque

from ..config import CFG
from ..geometry import N, S
from .nodes import BLOCKED, EXPLORED, UNTRIED, JunctionNode, StackFrame, TurnNode

ROOT_ID = 0


class TopologyGraph:
    def __init__(self):
        self.junctions = {}              # node_id -> JunctionNode
        self.turns = []                  # list[TurnNode]
        self.next_node_id = 0
        self.failed_edges = {}           # (node_id, cardinal_dir) -> failure count
        self.edge_traversals = {}        # (node_id, cardinal_dir) -> traversal count
        self.edge_paths = {}             # (node_id, dir) -> [(x, y), ...] polyline out of that node
        self.corridor_pts = []           # corner points passed since leaving the last node

        root = self.register_junction(0.0, 0.0, [N])
        root.mark_branch(N, EXPLORED)

    # --- registry ---
    def register_junction(self, x, y, dirs):
        node = JunctionNode(self.next_node_id, x, y, dirs)
        self.junctions[self.next_node_id] = node
        self.next_node_id += 1
        return node

    def record_turn_node(self, x, y, delta, from_dir, to_dir):
        for t in self.turns:
            if math.hypot(t.x - x, t.y - y) <= CFG.graph.turn_match_radius:
                return t
        tn = TurnNode(self.next_node_id, x, y, delta, from_dir, to_dir)
        self.next_node_id += 1
        self.turns.append(tn)
        return tn

    def count_traversal(self, node_id, direction):
        key = (node_id, direction)
        self.edge_traversals[key] = self.edge_traversals.get(key, 0) + 1

    # --- edges ---
    def link_corridor(self, src_id, src_dir, dst_id, dst_entry_dir):
        if src_id == dst_id:
            return
        src = self.junctions.get(src_id)
        dst = self.junctions.get(dst_id)
        if src is None or dst is None:
            return

        self._detach_stale(src, src_dir, dst_id)
        self._detach_stale(dst, dst_entry_dir, src_id)

        path = [(src.x, src.y)] + list(self.corridor_pts) + [(dst.x, dst.y)]
        self.edge_paths[(src_id, src_dir)] = path
        self.edge_paths[(dst_id, dst_entry_dir)] = path[::-1]
        self.corridor_pts = []

        src.links[src_dir] = (dst_id, dst_entry_dir)
        dst.links[dst_entry_dir] = (src_id, src_dir)
        src.mark_branch(src_dir, EXPLORED)
        dst.mark_branch(dst_entry_dir, EXPLORED)

    def _detach_stale(self, node, port, new_peer_id):
        """If `node[port]` already links elsewhere, remove the old peer's back-link too."""
        if port not in node.links:
            return
        old_id, old_port = node.links[port]
        if old_id == new_peer_id:
            return
        old_node = self.junctions.get(old_id)
        if old_node and old_node.links.get(old_port) == (node.node_id, port):
            del old_node.links[old_port]

    def edge_length(self, node_id, d, nbr, curr):
        """Travelled length of a corridor (through its corners), straight-line fallback."""
        path = self.edge_paths.get((node_id, d))
        if not path:
            return math.hypot(nbr.x - curr.x, nbr.y - curr.y)
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))

    def record_failed_branch(self, node_id, branch_dir):
        node = self.junctions.get(node_id)
        if node is None:
            return
        self._fail(node, branch_dir)
        if branch_dir in node.links:
            nbr_id, nbr_dir = node.links[branch_dir]
            nbr = self.junctions.get(nbr_id)
            self.failed_edges[(nbr_id, nbr_dir)] = self.failed_edges.get((nbr_id, nbr_dir), 0) + 1
            if nbr is not None:
                nbr.mark_branch(nbr_dir, BLOCKED)

    def _fail(self, node, branch_dir):
        key = (node.node_id, branch_dir)
        self.failed_edges[key] = self.failed_edges.get(key, 0) + 1
        node.mark_branch(branch_dir, BLOCKED)

    # --- matching ---
    def find_loop_closure_junction(self, x, y, entry_dir, exclude_id=None):
        cfg = CFG.graph
        best_strict, best_strict_dist = None, cfg.node_strict_radius
        best_port, best_port_dist = None, cfg.node_port_radius

        for node in self.junctions.values():
            if node.node_id == ROOT_ID or node.node_id == exclude_id:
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

    # --- DFS stack reconstruction ---
    def stack_to(self, target_id):
        """Shortest unblocked chain root -> target as a DFS stack, or None if unreachable."""
        queue = deque([ROOT_ID])
        parent = {ROOT_ID: None}

        while queue:
            curr_id = queue.popleft()
            if curr_id == target_id:
                return self._stack_from_parents(parent, target_id)
            curr = self.junctions[curr_id]
            for d, (nbr_id, nbr_entry) in curr.links.items():
                if curr.branches.get(d) == BLOCKED:
                    continue
                if nbr_id not in parent:
                    parent[nbr_id] = (curr_id, d, nbr_entry)
                    queue.append(nbr_id)
        return None

    def _stack_from_parents(self, parent, target_id):
        chain = []
        nid = target_id
        while parent[nid] is not None:
            prev_id, exit_dir, entry_dir = parent[nid]
            chain.append((nid, entry_dir, exit_dir))
            nid = prev_id
        chain.reverse()

        root = self.junctions[ROOT_ID]
        stack = [StackFrame(ROOT_ID, root.x, root.y, S, N)]
        for nid, entry_dir, prev_exit_dir in chain:
            stack[-1].active_dir = prev_exit_dir
            jnode = self.junctions[nid]
            stack.append(StackFrame(nid, jnode.x, jnode.y, entry_dir, 0))
        return stack
