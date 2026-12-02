"""Shortest-path routing over the topological map (one Dijkstra core, two goal definitions)."""

import heapq

from ..config import CFG
from .nodes import BLOCKED
from .topology import ROOT_ID

INF = float("inf")


def _soft_penalty(graph, node, d, allow_soft_blocked):
    """Extra cost of leaving `node` via `d`; None if the edge may not be used at all."""
    if node.branches.get(d) != BLOCKED:
        return 0.0
    if not allow_soft_blocked or graph.failed_edges.get((node.node_id, d), 0) > 1:
        return None
    return CFG.graph.soft_block_penalty


def _dijkstra(graph, start_id, is_goal, expand):
    """Generic Dijkstra. `expand(curr_id)` yields (nbr_id, exit_dir, edge_cost).
    Returns (cost, [(node_id, exit_dir), ...]) or (inf, None)."""
    dist = {start_id: 0.0}
    parent = {start_id: None}
    pq = [(0.0, start_id)]

    while pq:
        cost, curr_id = heapq.heappop(pq)
        if cost > dist.get(curr_id, INF):
            continue
        if is_goal(curr_id):
            steps = []
            nid = curr_id
            while parent[nid] is not None:
                prev_id, via_dir = parent[nid]
                steps.append((prev_id, via_dir))
                nid = prev_id
            steps.reverse()
            return cost, steps
        for nbr_id, d, edge_cost in expand(curr_id):
            new_cost = cost + edge_cost
            if new_cost < dist.get(nbr_id, INF):
                dist[nbr_id] = new_cost
                parent[nbr_id] = (curr_id, d)
                heapq.heappush(pq, (new_cost, nbr_id))
    return INF, None


def shortest_path(graph, start_id, goal_id, allow_soft_blocked=False, allow_root=False):
    """Distance-weighted route between two junctions: (cost, [(node_id, exit_dir), ...])."""
    if start_id == goal_id:
        return 0.0, []

    def expand(curr_id):
        curr = graph.junctions[curr_id]
        for d, (nbr_id, _) in curr.links.items():
            if nbr_id == ROOT_ID and not (allow_root and nbr_id == goal_id):
                continue
            penalty = _soft_penalty(graph, curr, d, allow_soft_blocked)
            if penalty is None:
                continue
            seg_len = max(CFG.graph.min_edge_length,
                          graph.edge_length(curr_id, d, graph.junctions[nbr_id], curr))
            yield nbr_id, d, seg_len + penalty

    return _dijkstra(graph, start_id, lambda nid: nid == goal_id, expand)


def route_to_frontier(graph, start_id, allow_soft_blocked=False):
    """Distance-weighted route to the nearest junction (not the root, not `start_id`) with an UNTRIED
    branch. Edges already driven repeatedly are discouraged. Returns [(node_id, exit_dir), ...] or None."""

    def expand(curr_id):
        curr = graph.junctions[curr_id]
        for d, (nbr_id, _) in curr.links.items():
            if nbr_id == ROOT_ID:
                continue
            penalty = _soft_penalty(graph, curr, d, allow_soft_blocked)
            if penalty is None:
                continue
            seg_len = max(CFG.graph.min_edge_length,
                          graph.edge_length(curr_id, d, graph.junctions[nbr_id], curr))
            traversals = graph.edge_traversals.get((curr_id, d), 0)
            yield nbr_id, d, seg_len + penalty + CFG.graph.revisit_penalty * max(0, traversals - 1)

    def is_frontier(nid):
        return nid != ROOT_ID and nid != start_id and bool(graph.junctions[nid].untried_dirs())

    _, steps = _dijkstra(graph, start_id, is_frontier, expand)
    return steps
