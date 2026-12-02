"""Optional maze-graph exporter for the eLLo controller (debug/visualisation only).

Duck-typed: reads attributes off the controller, never mutates it. To remove,
delete this file, the `viz/` folder, and the two `graph_export` lines in ello_starter.py.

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
    return {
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
