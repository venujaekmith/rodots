"""DEBUG ONLY: Supervisor that logs eLLo's ground-truth pose (controller frame) to viz/truth.json.

Controller frame = start pose is (0, 0) heading 0, +x forward, +y left (same as ello_starter odometry).
"""
import json
import math
import os

from controller import Supervisor

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ello_starter", "viz", "truth.json")
EVERY = 8
TRAIL_MIN = 0.05


def find_robot(sup):
    ch = sup.getRoot().getField("children")
    for i in range(ch.getCount()):
        n = ch.getMFNode(i)
        f = n.getField("name")
        if f is not None and f.getSFString() == "eLLo":
            return n
    return None


def main():
    sup = Supervisor()
    dt = int(sup.getBasicTimeStep())
    robot = find_robot(sup)
    if robot is None:
        print("ello_truth: eLLo not found")
        return
    os.makedirs(os.path.dirname(os.path.abspath(OUT)), exist_ok=True)
    origin, trail, step = None, [], 0
    while sup.step(dt) != -1:
        step += 1
        px, py, _ = robot.getPosition()
        R = robot.getOrientation()
        yaw = math.atan2(R[3], R[0])
        if origin is None:
            origin = (px, py, yaw)
        dx, dy = px - origin[0], py - origin[1]
        c, s = math.cos(origin[2]), math.sin(origin[2])
        x, y = c * dx + s * dy, -s * dx + c * dy
        h = math.atan2(math.sin(yaw - origin[2]), math.cos(yaw - origin[2]))
        if not trail or math.hypot(trail[-1][0] - x, trail[-1][1] - y) >= TRAIL_MIN:
            trail.append([round(x, 3), round(y, 3)])
            del trail[:-4000]
        if step % EVERY == 0:
            try:
                tmp = OUT + ".tmp"
                with open(tmp, "w") as f:
                    json.dump({"x": x, "y": y, "heading": h, "steps": step, "trail": trail}, f)
                os.replace(tmp, OUT)
            except Exception:
                pass


main()
