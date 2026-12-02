import collections
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
seeds = range(int(sys.argv[1]), int(sys.argv[2]))
steps = int(sys.argv[3])
kinds = collections.Counter()
bad = 0
for seed in seeds:
    res = {}
    for which in ("old", "new"):
        out = os.path.join(HERE, f"{which}_{seed}.json")
        p = subprocess.run([sys.executable, os.path.join(HERE, "run_one.py"), which, str(seed), str(steps), out],
                           capture_output=True, text=True)
        if p.returncode:
            print(f"seed {seed} {which} CRASHED:\n{p.stderr[-1500:]}")
            res[which] = None
            continue
        res[which] = json.load(open(out))
        os.remove(out)
    if res["old"] is None or res["new"] is None:
        bad += 1
        continue
    o, n = res["old"], res["new"]
    for line in o["stdout"].splitlines():
        kinds[line.split(" ")[0] + " " + (line.split(" ")[1] if " " in line else "")] += 1
    same_cmds = o["cmds"] == n["cmds"]
    same_out = o["stdout"] == n["stdout"]
    if not (same_cmds and same_out):
        bad += 1
        # first divergence
        for i, (a, b) in enumerate(zip(o["cmds"], n["cmds"])):
            if a != b:
                print(f"seed {seed}: cmd divergence at #{i}: old={a} new={b} (of {len(o['cmds'])}/{len(n['cmds'])})")
                break
        else:
            print(f"seed {seed}: cmd lengths differ {len(o['cmds'])} vs {len(n['cmds'])}")
        ol, nl = o["stdout"].splitlines(), n["stdout"].splitlines()
        for i, (a, b) in enumerate(zip(ol, nl)):
            if a != b:
                print(f"  stdout diverges at line {i}:\n    old: {a}\n    new: {b}")
                break
    else:
        print(f"seed {seed}: IDENTICAL ({len(o['cmds'])} cmds, {len(o['stdout'].splitlines())} log lines)")
print("\nlog-line kinds seen in baseline:")
for k, v in kinds.most_common():
    print(f"  {v:6d}  {k}")
print(f"\nmismatching/crashed seeds: {bad}")
