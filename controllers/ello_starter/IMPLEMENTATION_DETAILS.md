# eLLo controller: implementation details

How the controller is built, where each responsibility lives, and how to change it safely.
`ello_starter.py` is only the Webots entry point; everything else is in the `ello/` package.

---

## 1. What the robot does

A line-following maze solver that must visit **GREEN → RED → BLUE → YELLOW** in order.

1. Follows the black line with a PID on the 7-sensor IR array.
2. Detects crossings from the IR crossbar pattern and classifies the exits (left / straight / right).
3. Builds a **topological map** (junctions + corridors) in a 4-way **cardinal frame** and explores it with a
   **stack-anchored DFS**, falling back to Dijkstra to jump to far-away unexplored branches.
4. Detects blocked branches with the front sensor, marks them `BLOCKED`, and backtracks.
5. Reads checkpoint colours with the floor cameras. A pad seen **out of order** is remembered on the map edge it
   sits on, and the robot routes back to it when it becomes the next required colour.

---

## 2. Layout

```
controllers/ello_starter/
├── ello_starter.py            Webots entry point: builds the controller and runs it
├── IMPLEMENTATION_DETAILS.md  this file
├── ello/
│   ├── config.py              every tunable number (CFG.<group>.<name>) + LED colours
│   ├── geometry.py            N/E/S/W frame, angle & cardinal maths (pure)
│   ├── hardware.py            Webots devices: motors, encoders, IR, front sensor, cameras, LED
│   ├── odometry.py            dead reckoning, discrete heading (dir_idx), axis anchoring
│   ├── context.py             builds all components once; the single object passed around
│   ├── app.py                 the per-step control loop
│   ├── observers.py           optional-plugin loader (how viz is attached)
│   ├── perception/
│   │   ├── ir_line.py         IR calibration, line bits, weighted line error
│   │   ├── crossing.py        crossbar detection + exit classification
│   │   ├── obstacle.py        front sensor median filter + 3 thresholds
│   │   └── pad_color.py       RGB classification + multi-frame confirmation
│   ├── control/
│   │   ├── line_follower.py   PID, yaw lock, line-loss recovery, YELLOW creep
│   │   └── rotation.py        the one rotate-in-place / sweep implementation
│   ├── mapping/
│   │   ├── nodes.py           JunctionNode, TurnNode, StackFrame, branch states
│   │   ├── topology.py        the graph: register, link, failures, loop closure, stack rebuild
│   │   ├── routing.py         Dijkstra core + shortest_path / route_to_frontier
│   │   └── scoring.py         branch preference score
│   ├── mission/
│   │   ├── explorer.py        the decision engine (DFS, guided routes, aborts, arrivals)
│   │   ├── checkpoints.py     mission progress + out-of-order pad memory
│   │   └── led.py             status LED + confirmation blink
│   └── states/
│       ├── base.py            State, StateMachine, Frame
│       ├── names.py           state name constants
│       ├── registry.py        the ONE list of states
│       ├── follow.py  approach.py  turn.py  check_entry.py  align_line.py  finish.py
└── viz/                       OPTIONAL debug visualiser (see section 8)
    ├── __init__.py            create_observer()
    ├── exporter.py            writes graph.json
    └── index.html app.js style.css   browser viewer
```

---

## 3. Architecture

### Layers and dependency rules

```
 app.py ──► context.py (builds every component) , observers.py ··(optional)·· viz/

 states/*   ── via ctx only ──►  mission/*, control/*, perception/*, mapping/*
 mission/*  ──► mapping/*, and states/names.py (string constants only)
 control/*  ──► perception/ir_line (line_error)
 mapping/*, perception/*  ──► (leaf layers: no upward imports)
 everything ──► geometry.py, config.py ;  hardware.py ◄── odometry.py
```

* `geometry.py` and `config.py` import nothing from the package. Everything may import them.
* `perception/`, `control/`, `mapping/` never import `states/` or `mission/`.
* `states/` never imports `mission/` (they talk through `ctx.explorer`, `ctx.checkpoints`); `mission/` imports
  only the name constants from `states/names.py`. Checked with grep when this was written.
* Components **do not import each other at runtime**. They reach collaborators through the `Context`
  (`ctx.odo`, `ctx.graph`, `ctx.explorer`, ...). The only mutual references are `Explorer ↔ CheckpointManager`,
  which is intentional: the explorer needs the goal pad, the checkpoint manager needs to trigger routing.
* Only `hardware.py` and `perception/pad_color.py` touch the Webots API, so everything else runs against a fake
  robot (this is how the equivalence tests work).

### The Context

`Context(robot)` creates every component once:

| attribute | class | role |
|---|---|---|
| `hw` | `Hardware` | actuators & raw sensors |
| `odo` | `Odometry` | pose `x, y, heading`, `dir_idx`, `travelled` |
| `ir` | `IRLine` | threshold calibration, line bits |
| `pads` | `PadDetector` | confirmed pad colour, `on_pad` |
| `obstacle` | `ObstacleDetector` | filtered front value, hit counter |
| `crossing` | `CrossingDetector` | crossbar counters, post-turn cooldown |
| `follower` | `LineFollower` | PID + line-loss recovery |
| `rotator` | `Rotator` | spin / sweep toward a heading |
| `graph` | `TopologyGraph` | junctions, links, failures, edge paths |
| `led` | `StatusLed` | status colour & blink |
| `checkpoints` | `CheckpointManager` | `target_idx`, pad memory, goal pad |
| `explorer` | `Explorer` | DFS stack, guided route, arrivals, aborts |
| `fsm` | `StateMachine` | the active behaviour |
| `steps`, `elapsed_s` | | step counter / seconds |

---

## 4. The control loop (`app.py`)

Every simulation step, in this exact order:

1. `odo.update()`, then hold the cross-axis coordinate if the state wants it (`snaps_axis`) and the line is not lost.
2. `observers.notify(ctx)`: optional plugins, read-only.
3. Read IR. During the first `calibration_steps` steps the robot stands still and calibrates the threshold.
4. Pad detection; a *newly confirmed* colour goes to `checkpoints.process()`.
5. LED update, line bits, ground-threshold refinement (off the start box), obstacle filter.
6. If all four checkpoints are done, force `STOPPED`.
7. `fsm.step(Frame(bits, on_pad))`: the active state acts.

---

## 5. State machine

Each state is one class (`states/*.py`) with `enter(ctx)` and `step(ctx, frame)`. Transitions go through
`ctx.fsm.go(names.X)`.

| State | Does | Leaves to |
|---|---|---|
| `FOLLOW` | PID line tracking; watches for obstacle and crossbar | `APPROACH` (crossbar), `ABORT_TURN` (obstacle / dead end), or a decision made by the explorer (`TURN`, `STOPPED`) |
| `APPROACH` | rolls the axle onto the crossing centre, resolves the exits, then acts on them | `FOLLOW` (straight pass-through), `TURN` (corner / new junction / loop closure / backtrack), `ABORT_TURN` (obstacle) |
| `TURN` | rotates to `explorer.target_dir` (line capture allowed unless a branch is pending verification) | `CHECK_ENTRY` (pending), `FOLLOW`, `ALIGN_LINE` |
| `CHECK_ENTRY` | stand still, check front sensor and line on the new branch, sweep ±22° | `FOLLOW`; or marks the branch `BLOCKED` / prunes it and asks the explorer for another |
| `ALIGN_LINE` | after a turn that ended off the line: sweep +, −, centre | `FOLLOW` |
| `ABORT_TURN` | U-turn after an obstacle / dead end / goal return | `FOLLOW`, `ALIGN_LINE` |
| `FINISH` | creep onto the YELLOW pad centre | `STOPPED` |
| `STOPPED` | wheels off | terminal |

Global transitions: confirming YELLOW → `FINISH`; all checkpoints complete → `STOPPED`.

---

## 6. Key concepts

### Cardinal frame
`N, E, S, W = 0..3`; the start direction is `N` (world yaw 0). `DIR_HEADING[d]` is the yaw of each. Turn deltas:
Left = −1, Straight = 0, Right = +1, U-turn = +2 (`cardinal_delta`). `Odometry.dir_idx` is the discrete corridor
direction; `heading` is the continuous yaw, softly pulled toward the corridor direction while a line is tracked.

### Axis anchoring
In an axis-aligned corridor the cross-axis coordinate is constant, so `Odometry.apply_axis_snap()` pins it to the
anchor captured at the last turn. This removes lateral odometry drift between junctions.

### Junction detection
`CrossingDetector.watch()` needs `outer_confirm_steps` consecutive crossbar frames (left bar, right bar or ≥5
sensors, suppressed on a coloured pad and for `cooldown_dist` after a turn). `accumulate()` then counts perpendicular
hits in the crossbar window and straight hits past it until the axle reaches the centre; `resolve()` returns a
`CrossingScan`, and `.exits(arrival_dir)` converts it to absolute `Exits` (`avail_dirs`, `outgoing`, and the
`is_pass_through / is_corner / is_multiway` classification).

### Exploration (`Explorer.step_dfs`)
Priority at every junction:
1. next hop of a **guided route** (Dijkstra path to a far frontier or a remembered pad);
2. **goal route** if a remembered out-of-order pad is now due;
3. best-scoring **UNTRIED** branch here (`mapping/scoring.py`);
4. **frontier transfer**: Dijkstra (corridor length in metres, not hops) to the nearest junction anywhere with an
   UNTRIED branch. This uses loop edges, so an exhausted node takes the shortest way out instead of retracing the DFS tree;
5. **pop** the stack and drive back to the parent (only if no frontier is reachable over known edges);
6. frontier transfer again, retrying soft-blocked edges;
7. nothing left → `STOPPED`.

`APPROACH` hands arrivals to the explorer: `on_return_arrival` (back at the stack top), `on_backtrack_arrival`
(reached the node we were driving to; topology wins over odometry), `on_new_multiway` (loop closure or register + push).
On a **loop closure** the robot does not bounce back down the corridor it just drove: it re-roots the stack at the
known junction (`_resync_stack_to`) and calls `step_dfs` there.

### Failure ledger
`TopologyGraph.record_failed_branch` marks the edge `BLOCKED` at both ends and counts failures; routing skips
blocked edges unless soft-blocked search is allowed (penalty, and only if failed ≤ 1). The branch score subtracts
`failure_penalty` per prior failure.

### Out-of-order checkpoints
A pad of the wrong colour is stored as `CheckpointRecord(node_id, out_dir, offset)`: anchored to the **graph edge**
being explored, not to raw odometry, so it survives drift. When it becomes the next target, `Explorer._plan_goal_route`
routes to that edge; after `goal_max_attempts` failures the record is forgotten.

---

## 7. Configuration (`ello/config.py`)

All constants are frozen dataclasses grouped under `CFG`:

`robot` · `motion` · `pid` · `ir` · `crossing` · `graph` · `obstacle` · `scoring` · `mission` · `plugins`

Use `from .config import CFG` and `CFG.motion.cruise_speed`. There are no magic numbers elsewhere; the former
literals (`0.45` creep factor, `1.8` sweep speed, `0.50` failure penalty, `0.55` return radius, ...) now have names.
`pad_color.classify_rgb` keeps its colour-ratio thresholds inline because they are one self-contained classifier.

---

## 8. Debug visualiser (plug-in, removable)

**Contract.** An observer is any object with `on_step(ctx)` (read-only). `ello/observers.py` looks for each module
in `CFG.plugins.optional_modules` (default `("viz",)`), imports it and calls its `create_observer()`.
Nothing in `ello/` imports `viz`.

| Want | Do |
|---|---|
| Remove viz completely | **delete the `viz/` folder.** No code edits. |
| Keep it on disk but off | set environment variable `ELLO_VIZ=0` |
| Ship a submission without it | omit `viz/` |
| Add your own tool | add a package exposing `create_observer()`, append its name to `CFG.plugins.optional_modules` |

Safety guarantees (all tested): a missing module is skipped silently; a `viz/` folder with only web assets and no
`__init__.py` is ignored; an observer that raises is disabled after one stderr message and the robot keeps running.

`viz/exporter.py` writes `viz/graph.json` every 8 steps (atomic replace). View with
`cd viz && python3 -m http.server 8000`. The JSON schema is unchanged, so `app.js` needs no edits:
`checkpoints, robot, junctions, edges, turns, stack, guided_route, failed_edges, trail`.

---

## 9. Common changes

| Task | Where |
|---|---|
| Tune speed, PID, thresholds, weights | `config.py` only |
| Change how crossings are recognised | `perception/crossing.py` |
| Change which branch is preferred | `mapping/scoring.py` |
| Change routing cost | `mapping/routing.py` (`_soft_penalty`, `expand` functions) |
| Change what happens on arrival at a node | `mission/explorer.py` (`on_*_arrival`, `on_new_multiway`) |
| Change turning behaviour | `control/rotation.py` (all turns and sweeps use it) |
| Add a new behaviour/state | new file in `states/`, add the name in `names.py`, add the class to `registry.ALL_STATES` |
| Add a new sensor | `hardware.py` read method + a `perception/` class + attribute on `Context` |

---

## 10. Duplication removed from the single-file version

| Before | Now |
|---|---|
| rotate-to-heading written 4× (TURN, ABORT_TURN, ALIGN_LINE, CHECK_ENTRY) | `Rotator.spin / sweep_toward` |
| TURN and ABORT_TURN completion logic | one `_RotateState` base; subclasses add only their bookkeeping |
| weighted line error in `follow_line` and `park_on_yellow` | `line_error()` |
| two Dijkstras sharing path reconstruction and blocked-edge rules | one `_dijkstra` core + `_soft_penalty` |
| mirrored stale-link cleanup in `link_corridor` | `_detach_stale()` |
| "snap back to the stack top" in `follow_line` and APPROACH case A | `Explorer.resume_at_top()` |
| PID/lost-line resets in 4 places | `LineFollower.reset()` |
| front-buffer + hit-counter resets | `ObstacleDetector.reset() / reset_hits()` |
| abort / goal-return U-turn setup | `Explorer._u_turn_to_top()` |
| `pending_node` / `pending_dir` pair cleared in ~7 places | single `explorer.pending` (`None` or `PendingEntry`) |
| `if dfs_stack and dfs_stack[-1].node_id == ...: active_dir = ...` ×4 | `Explorer._set_active()` |
| 60+ attributes on one class, ~300-line `if/elif` in `run()` | components + one class per state |

---

## 11. Verification

This refactor is **behaviour-preserving**. The original monolith is frozen at
`versions/ello_monolith_pre_modular.py`; `tools/equivalence/` compares it with the package.

```bash
cd tools/equivalence
export PYTHONDONTWRITEBYTECODE=1                 # see note below
python3 diff_ops.py 4000                         # same random graph state into old & new, same operation, diff all state
WORLD=sim python3 compare.py 0 40 9000           # 40 simulated mazes, closed loop, every wheel command + log line compared
python3 compare.py 0 30 12000                    # seeded random sensor streams (finish / align / line-loss paths)
python3 cov.py 0 60 9000                         # which lines of the new package the scenarios execute
```

Results when the refactor was made: **0 mismatches** in all three (4000 states; 40 mazes ≈ 27 000 wheel commands
each; 30 random streams). The tools were validated by planting bugs in the new code (an inverted backtrack
condition, a changed soft-block cost, a removed turn guard); each was caught.

* `fake_webots.py` fakes the Webots `controller` module; `sim_world.py` is a small kinematic maze simulator using the
  numbers in `docs/ROBOT_SPEC.md` (IR pitch 0.025 m, line 0.04 m, cameras at +0.13/±0.12 m, 8 rad/s motors).
* **Intentional divergence:** the frontier-first ordering, distance-weighted `route_to_frontier` and the loop-closure
  continue (section 6) postdate the frozen baseline, so `compare.py` / `diff_ops.py` will now report differences in
  those paths by design. Re-freeze the baseline (below) once you are happy with the behaviour.
* It is **not** a Webots replacement: it checks that old and new behave identically, not that either is optimal.
* After an *intentional* behaviour change these tools will report differences by design. Re-freeze a new baseline
  by copying the current controller to `versions/` and updating `BASELINE` in `tools/equivalence/paths.py`.
* macOS system Python caches bytecode under `~/Library/Caches/com.apple.python/`, not in `__pycache__`; with
  edit-and-rerun loops inside the same second this can serve stale code. Use `PYTHONDONTWRITEBYTECODE=1`.

### Known, accepted differences
* `routing.shortest_path` adds `seg_len + penalty` before adding to the running cost (the monolith added them
  one at a time); this can differ in the last floating-point bit only for soft-blocked edges. Not observed in testing.
* Webots itself was not available while refactoring; run the standard practice world once and confirm the log
  matches your expectations before relying on it for submission.

---

## 12. Submission note

`docs/SUBMISSION.md` allows extra files with relative paths. Ship `ello_starter.py` and the whole `ello/` package
together (keep the folder structure). `viz/` and `tools/` are not needed at run time.
