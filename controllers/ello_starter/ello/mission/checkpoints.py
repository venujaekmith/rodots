"""Mission progress: GREEN -> RED -> BLUE -> YELLOW, plus memory of pads seen out of order."""

from dataclasses import dataclass

from ..config import CFG
from ..geometry import DIR_NAMES
from ..states import names


@dataclass
class CheckpointRecord:
    """A pad seen out of order, anchored to the graph edge it sits on (odometry-drift safe)."""
    color: str
    node_id: int        # junction the pad's edge leaves from (dfs_stack[-1] at sighting)
    out_dir: int        # cardinal exit dir of that edge
    offset: float       # path length travelled from that node to the pad
    x: float            # raw odometry position (display / sanity only)
    y: float
    attempts: int = 0   # route plans issued toward this pad


class CheckpointManager:
    def __init__(self, ctx):
        self.ctx = ctx
        self.target_idx = 0
        self.checkpoint_map = {}         # color -> CheckpointRecord (pads seen before they were due)
        self.goal = None                 # CheckpointRecord we are currently routing back to
        self.finish_target_dist = 0.0    # odometer reading at which to stop after YELLOW

    @property
    def all_done(self):
        return self.target_idx >= len(CFG.mission.checkpoints)

    @property
    def expected(self):
        return None if self.all_done else CFG.mission.checkpoints[self.target_idx]

    def process(self, color):
        """A pad colour was confirmed under the robot."""
        ctx = self.ctx
        if color == "GREEN" and ctx.odo.distance_from_start() < CFG.mission.start_box_radius:
            return                                   # the launch pad

        if color != self.expected:
            self._remember(color)                    # wrong order: remember where it is, keep exploring
            return

        self.target_idx += 1
        self.checkpoint_map.pop(color, None)
        ctx.led.start_blink(color)
        print(f"CHECKPOINT {color} CONFIRMED ({self.target_idx}/{len(CFG.mission.checkpoints)})")

        # Synchronise the DFS stack to the current anchor so later DFS or routing starts clean.
        ctx.explorer.resync_stack()

        if color == "YELLOW":
            self.goal = None
            self.finish_target_dist = ctx.odo.travelled + CFG.mission.yellow_center_drive
            ctx.fsm.go(names.FINISH)
            return
        self._plan_next()

    def _remember(self, color):
        """Anchor a not-yet-due pad to the edge being explored."""
        if color not in CFG.mission.checkpoints or color in self.checkpoint_map:
            return
        if CFG.mission.checkpoints.index(color) < self.target_idx:
            return                                   # already completed
        anchor = self.ctx.explorer.checkpoint_anchor()
        if anchor is None:
            return
        node_id, out_dir, offset = anchor
        rec = CheckpointRecord(color, node_id, out_dir, offset, self.ctx.odo.x, self.ctx.odo.y)
        self.checkpoint_map[color] = rec
        print(f"CHECKPOINT {color} SEEN OUT OF ORDER: stored at Node {rec.node_id} "
              f"{DIR_NAMES[rec.out_dir]} +{rec.offset:.2f} m")

    def _plan_next(self):
        """After a confirmation: if the next required colour is already known, head back for it."""
        self.goal = None
        if self.all_done:
            return
        rec = self.checkpoint_map.get(self.expected)
        if rec is None:
            return
        rec.attempts = 0
        self.goal = rec
        self.ctx.explorer.guided_route.clear()
        print(f"Next checkpoint {rec.color} already known: routing to Node {rec.node_id} "
              f"{DIR_NAMES[rec.out_dir]}")
        explorer = self.ctx.explorer
        if self.ctx.fsm.is_in(names.FOLLOW) and not explorer.returning_to_top and explorer.backtrack_target_id is None:
            explorer.begin_goal_return()
        # else: the robot is already heading to a node; the explorer picks up the goal there

    def forget(self, rec):
        self.checkpoint_map.pop(rec.color, None)
        self.goal = None
