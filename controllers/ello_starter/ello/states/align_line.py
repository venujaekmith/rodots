"""ALIGN_LINE: after a turn that ended off the line, sweep +offset, -offset, then back to centre."""

from ..config import CFG
from . import names
from .base import State


class AlignLineState(State):
    name = names.ALIGN_LINE

    def enter(self, ctx):
        self.phase = 0      # index into the sweep offsets

    def step(self, ctx, frame):
        if any(frame.bits[1:6]):
            ctx.hw.stop()
            ctx.odo.dir_idx = ctx.explorer.target_dir   # keep measured yaw; the sweep offset is real
            ctx.follower.reset()
            ctx.fsm.go(names.FOLLOW)
            return

        sweep = CFG.motion.entry_sweep_offset
        offsets = (sweep, -sweep, 0.0)
        if not ctx.rotator.sweep_toward(ctx.explorer.target_heading, offsets[self.phase]):
            return
        if self.phase < len(offsets) - 1:
            self.phase += 1
        else:
            ctx.hw.stop()
            ctx.odo.heading = ctx.explorer.target_heading
            ctx.fsm.go(names.FOLLOW)
