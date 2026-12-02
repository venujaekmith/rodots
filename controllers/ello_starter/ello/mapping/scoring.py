"""Branch preference: how attractive is leaving a junction in a given direction?

score = base turn weight
      + outward bonus                (push away from the explored-map centroid)
      - resistance * origin alignment (don't head back to the start; fades in over time/distance)
      - penalty * visited alignment   (don't point at already-mapped junctions)
      - penalty * previous failures of this exact edge
"""

import math

from ..config import CFG
from ..geometry import DIR_HEADING, cardinal_delta, clamp


def _base_weight(delta):
    s = CFG.scoring
    return {-1: s.left, 1: s.right, 0: s.straight}.get(delta, s.reverse)


def _origin_alignment(hx, hy, node_x, node_y):
    dist_origin = math.hypot(node_x, node_y)
    if dist_origin > CFG.scoring.near_origin_dist:
        to_start_x, to_start_y = -node_x / dist_origin, -node_y / dist_origin
    else:
        to_start_x, to_start_y = -1.0, 0.0
    return max(0.0, hx * to_start_x + hy * to_start_y)


def _resistance_ramp(travelled, elapsed_s):
    s = CFG.scoring
    progress = max(travelled / s.resistance_ramp_dist, elapsed_s / s.resistance_ramp_time)
    return clamp(s.resistance_floor + s.resistance_span * progress, s.resistance_floor, 1.0)


def _visited_alignment(graph, node_id, node_x, node_y, hx, hy):
    s = CFG.scoring
    best = 0.0
    for other_id, other in graph.junctions.items():
        if other_id == node_id:
            continue
        dx, dy = other.x - node_x, other.y - node_y
        dist = math.hypot(dx, dy)
        if s.visited_min_dist < dist <= s.visited_max_dist:
            align = (hx * dx + hy * dy) / dist
            if align > s.visited_min_align:
                best = max(best, align)
    return best


def _outward_bonus(graph, node_x, node_y, hx, hy):
    s = CFG.scoring
    if len(graph.junctions) < 2:
        return 0.0
    n = len(graph.junctions)
    cx = sum(j.x for j in graph.junctions.values()) / n
    cy = sum(j.y for j in graph.junctions.values()) / n
    ox, oy = node_x - cx, node_y - cy
    od = math.hypot(ox, oy)
    if od <= s.outward_min_dist:
        return 0.0
    return s.outward_frontier_bonus * max(0.0, (hx * ox + hy * oy) / od)


def score_branch(graph, node_id, node_x, node_y, arrival_dir, cand_dir, travelled, elapsed_s):
    s = CFG.scoring
    heading = DIR_HEADING[cand_dir]
    hx, hy = math.cos(heading), math.sin(heading)
    prior_fails = graph.failed_edges.get((node_id, cand_dir), 0)

    return (
        _base_weight(cardinal_delta(arrival_dir, cand_dir))
        + _outward_bonus(graph, node_x, node_y, hx, hy)
        - _resistance_ramp(travelled, elapsed_s) * s.start_resistance_max * _origin_alignment(hx, hy, node_x, node_y)
        - s.visited_region_penalty * _visited_alignment(graph, node_id, node_x, node_y, hx, hy)
        - s.failure_penalty * prior_fails
    )
