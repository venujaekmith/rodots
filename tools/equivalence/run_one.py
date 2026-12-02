"""Run ONE controller implementation on a seeded fake robot; dump trace + stdout as JSON.
usage: run_one.py old|new SEED STEPS OUT.json"""
import contextlib
import io
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fake_webots  # noqa: E402

which, seed, steps, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
fake_webots.install()
fake_webots.FakeRobot.max_steps = steps

import paths  # noqa: E402
if which == "old":
    impl = paths.load_baseline()
    make = lambda r: impl.ElloCardinalStackController(r)
else:
    sys.path.insert(0, paths.CONTROLLER_DIR)
    os.environ["ELLO_VIZ"] = "0"
    from ello.app import ElloController
    make = lambda r: ElloController(r)

if os.environ.get("WORLD") == "sim":
    import sim_world
    sim_world.SimRobot.max_steps = steps
    robot = sim_world.SimRobot(seed)
else:
    robot = fake_webots.FakeRobot(seed)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    ctrl = make(robot)
    ctrl.run()
json.dump({"cmds": robot.trace_cmds, "stdout": buf.getvalue()}, open(out, "w"))
