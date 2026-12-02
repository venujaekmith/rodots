"""Make worlds/dev_<name>.wbt = <name>.wbt + a Supervisor 'truth_logger' robot (debug only).

The logger writes ground-truth pose to controllers/ello_starter/viz/truth.json so the viewer can
overlay it on the controller's graph. Never use these dev worlds for evaluation.
Usage: python3 tools/make_dev_world.py worlds/reidbots_round02_medium.wbt
"""
import os, sys

src = sys.argv[1]
dst = os.path.join(os.path.dirname(src), "dev_" + os.path.basename(src))
with open(src) as f:
    text = f.read().rstrip("\n")
text += '\n\nRobot {\n  name "truth_logger"\n  supervisor TRUE\n  controller "ello_truth"\n}\n'
with open(dst, "w") as f:
    f.write(text)
print("wrote", dst)
