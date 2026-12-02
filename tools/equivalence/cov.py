"""Line coverage of the new package under the fake-robot scenarios (stdlib only)."""
import contextlib, io, os, sys, threading
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fake_webots
fake_webots.install()
import paths
ROOT = paths.CONTROLLER_DIR
sys.path.insert(0, ROOT)
os.environ["ELLO_VIZ"] = "0"
hit = {}
def tracer(frame, event, arg):
    fn = frame.f_code.co_filename
    if not fn.startswith(ROOT + "/ello/"):
        return None
    def local(frame, event, arg):
        if event == "line":
            hit.setdefault(fn, set()).add(frame.f_lineno)
        return local
    hit.setdefault(fn, set()).add(frame.f_lineno)
    return local
from ello.app import ElloController
import ast
sys.settrace(tracer)
seeds = range(int(sys.argv[1]), int(sys.argv[2])); steps = int(sys.argv[3])
for seed in seeds:
    fake_webots.FakeRobot.max_steps = steps
    with contextlib.redirect_stdout(io.StringIO()):
        if os.environ.get("WORLD") == "sim":
            import sim_world
            sim_world.SimRobot.max_steps = steps
            ElloController(sim_world.SimRobot(seed)).run()
        else:
            ElloController(fake_webots.FakeRobot(seed)).run()
sys.settrace(None)
tot = cov = 0
for root, _, files in sorted(os.walk(ROOT + "/ello")):
    for f in sorted(files):
        if not f.endswith(".py"): continue
        p = os.path.join(root, f)
        src = open(p).read()
        lines = set()
        for node in ast.walk(ast.parse(src)):
            if isinstance(node, ast.stmt) and not (isinstance(node, ast.Expr) and isinstance(getattr(node,'value',None), ast.Constant)):
                lines.add(node.lineno)
        missed = sorted(lines - hit.get(p, set()))
        tot += len(lines); cov += len(lines) - len(missed)
        if missed: print(f"{os.path.relpath(p, ROOT):38s} {len(lines)-len(missed):4d}/{len(lines):4d}  missed: {missed}")
print(f"TOTAL {cov}/{tot} = {100*cov/tot:.1f}%")
