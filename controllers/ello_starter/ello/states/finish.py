"""FINISH (creep to the centre of the YELLOW pad) and STOPPED (terminal)."""

from . import names
from .base import State


class FinishState(State):
    name = names.FINISH

    def step(self, ctx, frame):
        reached = ctx.odo.travelled >= ctx.checkpoints.finish_target_dist
        if ctx.obstacle.confirmed or reached:
            ctx.hw.stop()
            ctx.led.show("YELLOW")
            print(f"MISSION COMPLETE at ({ctx.odo.x:.2f}, {ctx.odo.y:.2f}); wheels stopped.")
            ctx.fsm.go(names.STOPPED)
        else:
            ctx.follower.park(frame.bits)


class StoppedState(State):
    name = names.STOPPED

    def step(self, ctx, frame):
        ctx.hw.stop()
