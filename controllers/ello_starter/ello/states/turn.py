"""TURN and ABORT_TURN: rotate in place to `explorer.target_dir`.

Both share the rotate / capture / settle logic and differ only in the bookkeeping on completion.
"""

from ..config import CFG
from . import names
from .base import State


class _RotateState(State):
    def _capture_allowed(self, ctx):
        return True

    def step(self, ctx, frame):
        explorer, rotator = ctx.explorer, ctx.rotator
        err = rotator.error_to(explorer.target_heading)
        line_captured = (
            self._capture_allowed(ctx)
            and abs(err) <= CFG.motion.turn_capture_window
            and 1 <= sum(frame.bits[2:5]) <= 3
        )
        if rotator.within_tolerance(err) or line_captured:
            self._complete(ctx, err)
            self._next(ctx, frame)
        else:
            rotator.spin(err)

    @staticmethod
    def _complete(ctx, err):
        explorer, odo = ctx.explorer, ctx.odo
        ctx.hw.stop()
        odo.update_axis_anchor(explorer.target_dir)
        odo.dir_idx = explorer.target_dir
        if ctx.rotator.within_tolerance(err):
            odo.heading = explorer.target_heading   # else keep measured yaw (line capture is coarse)
        ctx.follower.reset()
        ctx.obstacle.reset()

    @staticmethod
    def _follow_or_align(ctx, frame):
        if any(frame.bits[1:6]):
            ctx.fsm.go(names.FOLLOW)
        else:
            ctx.fsm.go(names.ALIGN_LINE)

    def _next(self, ctx, frame):
        raise NotImplementedError


class TurnState(_RotateState):
    name = names.TURN

    def _capture_allowed(self, ctx):
        # With an unverified branch pending, only an exact heading counts (CHECK_ENTRY will verify).
        return ctx.explorer.pending is None

    def _next(self, ctx, frame):
        ctx.crossing.mark_turn(ctx.odo.travelled)
        if ctx.explorer.pending is not None:
            ctx.fsm.go(names.CHECK_ENTRY)
        else:
            self._follow_or_align(ctx, frame)


class AbortTurnState(_RotateState):
    name = names.ABORT_TURN

    def _next(self, ctx, frame):
        ctx.crossing.clear_cooldown()
        self._follow_or_align(ctx, frame)
