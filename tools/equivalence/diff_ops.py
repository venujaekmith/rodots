"""Differential test: identical random graph states injected into the OLD monolith and the NEW package,
the same operation invoked on both, full resulting state compared."""
import contextlib
import io
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import paths
sys.path.insert(0, paths.CONTROLLER_DIR)
os.environ["ELLO_VIZ"] = "0"
import fake_webots
fake_webots.install()
old = paths.load_baseline()
from ello.app import ElloController
from ello.observers import ObserverHub
from ello.mapping.nodes import JunctionNode, StackFrame
from ello.mission.checkpoints import CheckpointRecord
from ello.states import names
from ello.mapping import routing, scoring
from ello.geometry import DIR_HEADING

STATES = ["FOLLOW", "APPROACH", "TURN", "CHECK_ENTRY", "ALIGN_LINE", "ABORT_TURN", "FINISH", "STOPPED"]
BR = ["UNTRIED", "EXPLORED", "BLOCKED"]


def gen_spec(rng):
    n = rng.randint(2, 8)
    nodes = {}
    for i in range(n):
        nodes[i] = {"x": round(rng.randint(-4, 6) * 0.8 + rng.choice([0, 0, 0.03]), 3),
                    "y": round(rng.randint(-3, 5) * 0.8, 3), "branches": {}, "links": {}}
    for _ in range(rng.randint(1, 2 * n)):
        a, b = rng.sample(range(n), 2)
        da, db = rng.randrange(4), rng.randrange(4)
        if da in nodes[a]["links"] or db in nodes[b]["links"]:
            continue
        nodes[a]["links"][da] = (b, db)
        nodes[b]["links"][db] = (a, da)
    for nd in nodes.values():
        for d in set(nd["links"]) | {rng.randrange(4) for _ in range(rng.randint(0, 3))}:
            nd["branches"][d] = rng.choices(BR, weights=[35, 40, 25])[0]
    paths = {}
    for i, nd in nodes.items():
        for d, (j, dj) in nd["links"].items():
            if rng.random() < 0.6 and (i, d) not in paths:
                mid = [(round(rng.random() * 2, 3), round(rng.random() * 2, 3)) for _ in range(rng.randint(0, 2))]
                p = [(nd["x"], nd["y"])] + mid + [(nodes[j]["x"], nodes[j]["y"])]
                paths[(i, d)] = p
                paths[(j, dj)] = p[::-1]
    failed = {(i, d): rng.randint(0, 3) for i, nd in nodes.items() for d in nd["links"] if rng.random() < 0.4}
    trav = {(i, d): rng.randint(0, 4) for i, nd in nodes.items() for d in nd["links"] if rng.random() < 0.5}
    stack = [(rng.randrange(n), rng.randrange(4), rng.randrange(4)) for _ in range(rng.randint(1, 4))]
    spec = {
        "nodes": nodes, "paths": paths, "failed": failed, "trav": trav, "stack": stack,
        "guided": [(rng.randrange(n), rng.randrange(4)) for _ in range(rng.choice([0, 0, 1, 2, 3]))],
        "returning": rng.random() < 0.25,
        "bt": rng.choice([None, None, rng.randrange(n)]),
        "arrival": rng.randrange(4),
        "travelled": rng.random() * 15, "steps": rng.randint(0, 5000),
        "target_idx": rng.choice([0, 0, 1, 1, 2, 3, 4]),
        "pos": (round(rng.random() * 4 - 1, 3), round(rng.random() * 4 - 1, 3)),
        "heading": rng.choice(DIR_HEADING) + rng.choice([0, 0.2, -0.3]),
        "dir_idx": rng.randrange(4), "last_decision": rng.random() * 10 - 1,
        "state": rng.choice(STATES),
        "goal": None, "cmap": {},
    }
    colors = ["GREEN", "RED", "BLUE", "YELLOW"]
    for c in rng.sample(colors, rng.randint(0, 3)):
        spec["cmap"][c] = (c, rng.randrange(n), rng.randrange(4), round(rng.random() * 2, 3),
                           round(rng.random(), 3), round(rng.random(), 3), rng.randint(0, 4))
    if spec["cmap"] and rng.random() < 0.6:
        spec["goal"] = rng.choice(list(spec["cmap"]))
    spec["op"] = rng.choice(["step_dfs", "step_dfs", "step_dfs", "midpath", "dead_end", "checkpoint",
                             "goal_return", "frontier_arrivals"])
    spec["op_node"] = rng.randrange(n)
    spec["op_color"] = rng.choice(colors)
    return spec


def make_old(spec):
    o = old.ElloCardinalStackController(fake_webots.FakeRobot(0))
    o.junctions = {}
    for i, nd in spec["nodes"].items():
        jn = old.JunctionNode(i, nd["x"], nd["y"], [])
        jn.branches = dict(nd["branches"]); jn.links = dict(nd["links"])
        o.junctions[i] = jn
    o.next_node_id = len(spec["nodes"])
    o.edge_paths = {k: list(v) for k, v in spec["paths"].items()}
    o.failed_edges = dict(spec["failed"]); o.edge_traversals = dict(spec["trav"])
    o.dfs_stack = [old.StackFrame(i, spec["nodes"][i]["x"], spec["nodes"][i]["y"], r, a) for i, r, a in spec["stack"]]
    o.guided_route = list(spec["guided"]); o.returning_to_top = spec["returning"]
    o.backtrack_target_id = spec["bt"]; o.arrival_dir = spec["arrival"]
    o.travelled = spec["travelled"]; o.steps = spec["steps"]; o.target_idx = spec["target_idx"]
    o.x, o.y = spec["pos"]; o.heading = spec["heading"]; o.dir_idx = spec["dir_idx"]
    o.last_decision_dist = spec["last_decision"]; o.state = spec["state"]
    for c, t in spec["cmap"].items():
        o.checkpoint_map[c] = old.CheckpointRecord(*t)
    o.goal_checkpoint = o.checkpoint_map.get(spec["goal"]) if spec["goal"] else None
    return o


def make_new(spec):
    ctrl = ElloController(fake_webots.FakeRobot(0), observers=ObserverHub())
    ctx = ctrl.ctx
    g = ctx.graph
    g.junctions = {}
    for i, nd in spec["nodes"].items():
        jn = JunctionNode(i, nd["x"], nd["y"], [])
        jn.branches = dict(nd["branches"]); jn.links = dict(nd["links"])
        g.junctions[i] = jn
    g.next_node_id = len(spec["nodes"])
    g.edge_paths = {k: list(v) for k, v in spec["paths"].items()}
    g.failed_edges = dict(spec["failed"]); g.edge_traversals = dict(spec["trav"])
    e = ctx.explorer
    e.dfs_stack = [StackFrame(i, spec["nodes"][i]["x"], spec["nodes"][i]["y"], r, a) for i, r, a in spec["stack"]]
    e.guided_route = list(spec["guided"]); e.returning_to_top = spec["returning"]
    e.backtrack_target_id = spec["bt"]; e.arrival_dir = spec["arrival"]
    ctx.odo.travelled = spec["travelled"]; ctx.steps = spec["steps"]; ctx.checkpoints.target_idx = spec["target_idx"]
    ctx.odo.x, ctx.odo.y = spec["pos"]; ctx.odo.heading = spec["heading"]; ctx.odo.dir_idx = spec["dir_idx"]
    e.last_decision_dist = spec["last_decision"]; ctx.fsm.go(spec["state"])
    for c, t in spec["cmap"].items():
        ctx.checkpoints.checkpoint_map[c] = CheckpointRecord(*t)
    ctx.checkpoints.goal = ctx.checkpoints.checkpoint_map.get(spec["goal"]) if spec["goal"] else None
    return ctx


def snap_old(o):
    rec = lambda r: (r.color, r.node_id, r.out_dir, r.offset, r.attempts)
    return {
        "state": o.state, "target_dir": o.target_dir,
        "pending": (o.pending_node.node_id, o.pending_dir) if o.pending_node is not None else None,
        "guided": list(o.guided_route), "bt": o.backtrack_target_id, "ret": o.returning_to_top,
        "stack": [(f.node_id, f.return_dir, f.active_dir) for f in o.dfs_stack],
        "nodes": {i: (j.x, j.y, dict(j.branches), dict(j.links)) for i, j in o.junctions.items()},
        "failed": dict(o.failed_edges), "trav": dict(o.edge_traversals),
        "goal": rec(o.goal_checkpoint) if o.goal_checkpoint else None,
        "cmap": {c: rec(r) for c, r in o.checkpoint_map.items()}, "tidx": o.target_idx,
        "dir_idx": o.dir_idx, "heading": o.heading, "pos": (o.x, o.y), "corr": list(o.corridor_pts),
        "arrival": o.arrival_dir, "lastdec": o.last_decision_dist, "finish": o.finish_target_dist,
    }


def snap_new(ctx):
    e, g, c = ctx.explorer, ctx.graph, ctx.checkpoints
    rec = lambda r: (r.color, r.node_id, r.out_dir, r.offset, r.attempts)
    return {
        "state": ctx.fsm.name, "target_dir": e.target_dir,
        "pending": (e.pending.node.node_id, e.pending.direction) if e.pending is not None else None,
        "guided": list(e.guided_route), "bt": e.backtrack_target_id, "ret": e.returning_to_top,
        "stack": [(f.node_id, f.return_dir, f.active_dir) for f in e.dfs_stack],
        "nodes": {i: (j.x, j.y, dict(j.branches), dict(j.links)) for i, j in g.junctions.items()},
        "failed": dict(g.failed_edges), "trav": dict(g.edge_traversals),
        "goal": rec(c.goal) if c.goal else None,
        "cmap": {k: rec(r) for k, r in c.checkpoint_map.items()}, "tidx": c.target_idx,
        "dir_idx": ctx.odo.dir_idx, "heading": ctx.odo.heading, "pos": (ctx.odo.x, ctx.odo.y),
        "corr": list(g.corridor_pts), "arrival": e.arrival_dir, "lastdec": e.last_decision_dist,
        "finish": c.finish_target_dist,
    }


def run_op(spec, impl, obj):
    op, nid = spec["op"], spec["op_node"]
    old_mode = impl == "old"
    if op == "step_dfs":
        (obj.step_dfs if old_mode else obj.explorer.step_dfs)(
            (obj.junctions if old_mode else obj.graph.junctions)[nid])
    elif op == "midpath":
        (obj.trigger_midpath_abort if old_mode else obj.explorer.trigger_midpath_abort)("R")
    elif op == "dead_end":
        (obj.handle_dead_end if old_mode else obj.explorer.handle_dead_end)()
    elif op == "checkpoint":
        (obj.process_checkpoint if old_mode else obj.checkpoints.process)(spec["op_color"])
    elif op == "goal_return":
        (obj.begin_goal_return if old_mode else obj.explorer.begin_goal_return)()
    elif op == "frontier_arrivals":
        pass


def graph_queries(spec, o, ctx, rng):
    """Pure graph queries: routing, scoring, loop-closure, stack rebuild."""
    out = []
    ids = list(spec["nodes"])
    g = ctx.graph
    for _ in range(6):
        a, b = rng.choice(ids), rng.choice(ids)
        soft, root = rng.random() < 0.5, rng.random() < 0.5
        ro = o.dijkstra_shortest_path(a, b, soft, root)
        rn = routing.shortest_path(g, a, b, soft, root)
        out.append(("sp", a, b, soft, root, ro[1] == rn[1], abs(ro[0] - rn[0]) < 1e-9 or ro[0] == rn[0]))
        fo = o.dijkstra_route(a, None, soft)
        fn = routing.route_to_frontier(g, a, soft)
        out.append(("fr", a, soft, fo == fn))
        x, y, d = rng.random() * 5 - 1, rng.random() * 5 - 1, rng.randrange(4)
        ex = rng.choice([None, a])
        lo = o.find_loop_closure_junction(x, y, d, ex)
        ln = g.find_loop_closure_junction(x, y, d, ex)
        out.append(("lc", (lo.node_id if lo else None) == (ln.node_id if ln else None)))
        cand = rng.randrange(4)
        arr = rng.randrange(4)
        n = o.junctions[a]
        so = o.score_branch(a, n.x, n.y, arr, cand)
        sn = scoring.score_branch(g, a, n.x, n.y, arr, cand, o.travelled, (o.steps * o.step_ms) / 1000.0)
        out.append(("sc", so == sn or abs(so - sn) < 1e-12))
        # stack rebuild
        saved = list(o.dfs_stack)
        o.rebuild_stack_to_node(b)
        built = [(f.node_id, f.x, f.y, f.return_dir, f.active_dir) for f in o.dfs_stack]
        o.dfs_stack = saved
        stk = g.stack_to(b)
        if stk is None:
            out.append(("st", built == [(f.node_id, f.x, f.y, f.return_dir, f.active_dir) for f in saved]))
        else:
            out.append(("st", built == [(f.node_id, f.x, f.y, f.return_dir, f.active_dir) for f in stk]))
    return out


def main(seeds):
    bad = 0
    opcount = {}
    for seed in range(seeds):
        rng = random.Random(seed)
        spec = gen_spec(rng)
        o = make_old(spec)
        ctx = make_new(spec)
        # pure queries first (on pristine state)
        q = graph_queries(spec, o, ctx, random.Random(seed + 7))
        if not all(x[-1] for x in q):
            bad += 1
            print(f"seed {seed}: graph query mismatch: {[x for x in q if not x[-1]][:3]}")
            continue
        bo, bn = io.StringIO(), io.StringIO()
        err = [None, None]
        for k, (impl, obj, buf) in enumerate((("old", o, bo), ("new", ctx, bn))):
            with contextlib.redirect_stdout(buf):
                try:
                    run_op(spec, impl, obj)
                except Exception as exc:  # noqa
                    err[k] = repr(exc)
        so, sn = snap_old(o), snap_new(ctx)
        so["out"], sn["out"] = bo.getvalue(), bn.getvalue()
        opcount[spec["op"]] = opcount.get(spec["op"], 0) + 1
        if err[0] != err[1] or so != sn:
            bad += 1
            print(f"seed {seed} op={spec['op']}: MISMATCH err={err}")
            for k in so:
                if so[k] != sn[k]:
                    print(f"   {k}:\n      old={so[k]}\n      new={sn[k]}")
    print(f"ops exercised: {opcount}")
    print(f"mismatches: {bad} / {seeds}")


if __name__ == "__main__":
    main(int(sys.argv[1]))
