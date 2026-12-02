"""Closed-loop kinematic maze simulator behind the fake Webots API (spec numbers from ROBOT_SPEC.md)."""
import math
import random

from fake_webots import FakeRobot

SPACING = 0.8
LINE_HALF = 0.02          # 0.04 m wide line
IR_PITCH = 0.025
SENSOR_X = 0.13
AXLE = 0.34
R = 0.10


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def build_world(seed, cols=4, rows=4):
    rng = random.Random(1000 + seed)
    nodes = [(i, j) for i in range(cols) for j in range(-1, rows - 1)]
    nodeset = set(nodes)

    def nbrs(n):
        i, j = n
        return [m for m in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)) if m in nodeset]

    start = (0, 0)
    # spanning tree (random DFS), start only connects east to (1, 0)
    edges = {frozenset(((0, 0), (1, 0)))}
    seen = {(0, 0), (1, 0)}
    stack = [(1, 0)]
    while stack:
        cur = stack[-1]
        opts = [m for m in nbrs(cur) if m not in seen]
        if not opts:
            stack.pop()
            continue
        nxt = rng.choice(opts)
        seen.add(nxt)
        edges.add(frozenset((cur, nxt)))
        stack.append(nxt)
    tree = set(edges)
    # extra edges => loops
    extras = [frozenset((a, b)) for a in nodes for b in nbrs(a)
              if a != start and b != start and frozenset((a, b)) not in edges]
    rng.shuffle(extras)
    for e in extras[: rng.randint(1, 4)]:
        edges.add(e)
    loops = [e for e in edges if e not in tree]

    deg = {n: sum(1 for e in edges if n in e) for n in nodes}
    leaves = [n for n in nodes if deg[n] == 1 and n != start]
    cand = leaves[:] + [n for n in nodes if deg[n] >= 2 and n != start]
    rng.shuffle(cand)
    pad_nodes = {}
    pool = leaves[:]
    rng.shuffle(pool)
    for color in ("RED", "BLUE", "YELLOW"):
        pick = pool.pop() if pool else cand.pop()
        pad_nodes[color] = pick

    def xy(n):
        return n[0] * SPACING, n[1] * SPACING

    segs = []
    for e in edges:
        a, b = tuple(e)
        segs.append((*xy(a), *xy(b)))
    pads = [("GREEN", 0.0, 0.0)] + [(c, *xy(n)) for c, n in pad_nodes.items()]
    obstacles = []
    for e in loops:
        if rng.random() < 0.5:
            a, b = tuple(e)
            (ax, ay), (bx, by) = xy(a), xy(b)
            obstacles.append(((ax + bx) / 2, (ay + by) / 2))
    # one obstacle on a dead-end spur without a pad
    for n in leaves:
        if n not in pad_nodes.values() and rng.random() < 0.5:
            for e in edges:
                if n in e:
                    a, b = tuple(e)
                    (ax, ay), (bx, by) = xy(a), xy(b)
                    obstacles.append((ax * 0.4 + bx * 0.6, ay * 0.4 + by * 0.6))
            break
    return {"segs": segs, "pads": pads, "obstacles": obstacles}


class SimRobot(FakeRobot):
    def __init__(self, seed):
        super().__init__(seed)
        self.world = build_world(seed)
        self.px, self.py, self.th = 0.0, 0.0, 0.0
        self.cam_colors = {}
        self.colors[None] = (60, 60, 60)
        self._sense()

    def getDevice(self, name):
        d = super().getDevice(name)
        if name.endswith("motor") and not hasattr(d, "_fixed"):
            d._fixed = True
            d.getMaxVelocity = lambda: 8.0
        if name.startswith("checkpoint_color"):
            d.getImage = lambda n=name: self.cam_colors.get(n)
        return d

    def step(self, ms):
        dt = ms / 1000.0
        lm, rm = self.getDevice("left_wheel_motor"), self.getDevice("right_wheel_motor")
        dl, dr = lm.vel * dt * R, rm.vel * dt * R
        self.getDevice("left_wheel_encoder").pos += lm.vel * dt
        self.getDevice("right_wheel_encoder").pos += rm.vel * dt
        ds, dth = 0.5 * (dl + dr), (dr - dl) / AXLE
        mid = self.th + 0.5 * dth
        self.px += ds * math.cos(mid)
        self.py += ds * math.sin(mid)
        self.th += dth
        self.t += 1
        self._sense()
        return -1 if self.t > self.max_steps else 0

    def _to_world(self, fx, fy):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.px + fx * c - fy * s, self.py + fx * s + fy * c

    def _sense(self):
        w = self.world
        near = [s for s in w["segs"]
                if min(s[0], s[2]) - 0.5 <= self.px <= max(s[0], s[2]) + 0.5
                and min(s[1], s[3]) - 0.5 <= self.py <= max(s[1], s[3]) + 0.5]
        ir = []
        for i in range(7):
            sx, sy = self._to_world(SENSOR_X, (3 - i) * IR_PITCH)
            on = any(seg_dist(sx, sy, *s) <= LINE_HALF for s in near)
            ir.append(100.0 + self.rng.random() * 3 if on else 200.0 + self.rng.random() * 3)
        self.ir = ir
        # front rock sensor: obstacle ahead within ~0.5 m
        self.front = 0.0
        for ox, oy in w["obstacles"]:
            dx, dy = ox - self.px, oy - self.py
            fwd = dx * math.cos(self.th) + dy * math.sin(self.th)
            lat = -dx * math.sin(self.th) + dy * math.cos(self.th)
            if 0.1 < fwd < 0.5 and abs(lat) < 0.2:
                self.front = max(self.front, 700.0 - 400.0 * (fwd - 0.1))
        # floor cameras
        for name, ly in (("checkpoint_color_left", 0.12), ("checkpoint_color_right", -0.12)):
            cx, cy = self._to_world(SENSOR_X, ly)
            color = None
            for c, x, y in w["pads"]:
                if abs(cx - x) <= 0.36 and abs(cy - y) <= 0.36:
                    color = c
            self.cam_colors[name] = self.colors[color]
