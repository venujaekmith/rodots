"""APPROACH: roll the axle onto the crossing centre, classify its exits, then act on them."""

from ..config import CFG
from ..geometry import cardinal_delta
from . import names
from .base import State


class ApproachState(State):
    name = names.APPROACH
    snaps_axis = True

    def step(self, ctx, frame):
        if ctx.obstacle.confirmed:
            ctx.explorer.trigger_midpath_abort(f"Obstacle ({ctx.obstacle.value:.0f}) during approach")
            return

        if not ctx.crossing.accumulate(frame.bits, ctx.odo.travelled):
            ctx.hw.set_wheels(CFG.motion.approach_speed, CFG.motion.approach_speed)
            return

        ctx.hw.stop()
        explorer = ctx.explorer
        ex = ctx.crossing.resolve().exits(explorer.arrival_dir)

        # Arrival at a known place always wins over interpreting the crossing as new terrain.
        if explorer.on_return_arrival(ex) or explorer.on_backtrack_arrival(ex):
            return

        if ex.is_pass_through:
            ctx.fsm.go(names.FOLLOW)
        elif ex.is_corner:
            self._take_corner(ctx, ex)
        else:
            explorer.on_new_multiway(ex)

    @staticmethod
    def _take_corner(ctx, ex):
        """Pure 90 degree L-corner (no junction split): turn without pushing to the stack."""
        next_dir = ex.outgoing[0]
        delta = cardinal_delta(ex.arrival_dir, next_dir)
        ctx.graph.record_turn_node(ctx.odo.x, ctx.odo.y, delta, ex.arrival_dir, next_dir)
        ctx.graph.corridor_pts.append((ctx.odo.x, ctx.odo.y))
        ctx.explorer.turn_corner(next_dir)
