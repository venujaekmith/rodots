"""Maze-graph exporter: writes viz/graph.json for the browser viewer (debug only).

Read-only: it inspects the controller `ctx` and never mutates it. The JSON schema is what viz/app.js reads.
View with:  cd viz && python3 -m http.server 8000
"""

import json
import math
import os

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_PATH = os.path.join(OUT_DIR, "graph.json")
EVERY_N_STEPS = 8        # throttle file writes
TRAIL_MIN_DIST = 0.05    # m between stored trail points
TRAIL_MAX = 4000


def _checkpoint_pos(edge_paths, rec):
    """World position of a remembered pad: walk its edge polyline by `offset`, else raw odometry."""
    path = edge_paths.get((rec.node_id, rec.out_dir))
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


class GraphExporter:
    def __init__(self):
        self._trail = []

    def on_step(self, ctx):
        odo = ctx.odo
        if not self._trail or math.hypot(self._trail[-1][0] - odo.x, self._trail[-1][1] - odo.y) >= TRAIL_MIN_DIST:
            self._trail.append([round(odo.x, 3), round(odo.y, 3)])
            del self._trail[:-TRAIL_MAX]
        if ctx.steps % EVERY_N_STEPS:
            return
        os.makedirs(OUT_DIR, exist_ok=True)
        tmp = OUT_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self._snapshot(ctx), f)
        os.replace(tmp, OUT_PATH)

    def _snapshot(self, ctx):
        graph, explorer, checkpoints, odo = ctx.graph, ctx.explorer, ctx.checkpoints, ctx.odo
        junctions, edges, seen = [], [], set()
        for n in graph.junctions.values():
            junctions.append({
                "id": n.node_id, "x": n.x, "y": n.y,
                "branches": dict(n.branches),
                "links": {str(d): list(v) for d, v in n.links.items()},
            })
            for d, (nid, nd) in n.links.items():
                key = tuple(sorted(((n.node_id, d), (nid, nd))))
                if key not in seen:
                    seen.add(key)
                    path = graph.edge_paths.get((n.node_id, d))
                    edges.append({"a": n.node_id, "a_dir": d, "b": nid, "b_dir": nd,
                                  "path": [[round(px, 3), round(py, 3)] for px, py in path] if path else None})
        goal = checkpoints.goal
        pads = []
        for rec in checkpoints.checkpoint_map.values():
            px, py = _checkpoint_pos(graph.edge_paths, rec)
            pads.append({"color": rec.color, "node": rec.node_id, "dir": rec.out_dir,
                         "offset": round(rec.offset, 2), "x": px, "y": py,
                         "attempts": rec.attempts, "goal": rec is goal})
        return {
            "checkpoints": pads,
            "robot": {"x": odo.x, "y": odo.y, "heading": odo.heading, "state": ctx.fsm.name,
                      "steps": ctx.steps, "target_idx": checkpoints.target_idx},
            "junctions": junctions,
            "edges": edges,
            "turns": [{"id": t.node_id, "x": t.x, "y": t.y, "delta": t.delta} for t in graph.turns],
            "stack": [f.node_id for f in explorer.dfs_stack],
            "guided_route": [list(r) for r in explorer.guided_route],
            "failed_edges": [[k[0], k[1], v] for k, v in graph.failed_edges.items()],
            "trail": self._trail,
        }
