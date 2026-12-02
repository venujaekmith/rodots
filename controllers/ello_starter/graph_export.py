"""Optional maze-graph exporter for the eLLo controller (debug/visualisation only).

Duck-typed: reads attributes off the controller, never mutates it. To remove,
delete this file, the `viz/` folder, and every line in ello_starter.py tagged
`VIZ-REMOVE` (find them with: grep -n VIZ-REMOVE ello_starter.py).

Writes viz/graph.json (atomic). View with:  cd viz && python3 -m http.server 8000
"""

import json
import math
import os

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viz")
OUT_PATH = os.path.join(OUT_DIR, "graph.json")
EVERY_N_STEPS = 8        # throttle file writes
TRAIL_MIN_DIST = 0.05    # m between stored trail points
TRAIL_MAX = 4000

_trail = []
_last_sig = None


def _checkpoint_pos(c, rec):
    """World position of a remembered pad: walk its edge polyline by `offset`, else raw odometry."""
    path = getattr(c, "edge_paths", {}).get((rec.node_id, rec.out_dir))
    if path and len(path) > 1:
        rem = rec.offset
        for (ax, ay), (bx, by) in zip(path, path[1:]):
            seg = math.hypot(bx - ax, by - ay)
            if seg > 1e-9 and rem <= seg:
                t = rem / seg
                return ax + t * (bx - ax), ay + t * (by - ay)
            rem -= seg
        return path[-1]
    return rec.x, rec.y


def _snapshot(c):
    junctions, edges, seen = [], [], set()
    for n in c.junctions.values():
        junctions.append({
            "id": n.node_id, "x": n.x, "y": n.y,
            "branches": dict(n.branches),
            "links": {str(d): list(v) for d, v in n.links.items()},
        })
        for d, (nid, nd) in n.links.items():
            key = tuple(sorted(((n.node_id, d), (nid, nd))))
            if key not in seen:
                seen.add(key)
                path = getattr(c, "edge_paths", {}).get((n.node_id, d))
                edges.append({"a": n.node_id, "a_dir": d, "b": nid, "b_dir": nd,
                              "path": [[round(px, 3), round(py, 3)] for px, py in path] if path else None})
    goal = getattr(c, "goal_checkpoint", None)
    checkpoints = []
    for rec in getattr(c, "checkpoint_map", {}).values():
        px, py = _checkpoint_pos(c, rec)
        checkpoints.append({"color": rec.color, "node": rec.node_id, "dir": rec.out_dir,
                            "offset": round(rec.offset, 2), "x": px, "y": py,
                            "attempts": rec.attempts, "goal": rec is goal})
    return {
        "checkpoints": checkpoints,
        "robot": {"x": c.x, "y": c.y, "heading": c.heading, "state": c.state,
                  "steps": c.steps, "target_idx": c.target_idx},
        "junctions": junctions,
        "edges": edges,
        "turns": [{"id": t.node_id, "x": t.x, "y": t.y, "delta": t.delta} for t in c.turns],
        "stack": [f.node_id for f in c.dfs_stack],
        "guided_route": [list(r) for r in c.guided_route],
        "failed_edges": [[k[0], k[1], v] for k, v in c.failed_edges.items()],
        "trail": _trail,
    }


def update(c):
    """Call once per control step."""
    global _last_sig
    if not _trail or math.hypot(_trail[-1][0] - c.x, _trail[-1][1] - c.y) >= TRAIL_MIN_DIST:
        _trail.append([round(c.x, 3), round(c.y, 3)])
        del _trail[:-TRAIL_MAX]
    if c.steps % EVERY_N_STEPS:
        return
    try:
        os.makedirs(OUT_DIR, exist_ok=True)
        tmp = OUT_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(_snapshot(c), f)
        os.replace(tmp, OUT_PATH)
    except Exception:
        pass  # never let debug output break the controller
