"""The control loop: sense -> update shared estimates -> let the active state act."""

from .context import Context
from .observers import load_observers
from .states import names
from .states.base import Frame


class ElloController:
    def __init__(self, robot, observers=None):
        self.ctx = Context(robot)
        self.observers = observers if observers is not None else load_observers()

    def run(self):
        ctx = self.ctx
        ctx.led.update(ctx.checkpoints.target_idx)

        while ctx.hw.step() != -1:
            ctx.steps += 1
            self._track_pose(ctx)
            self.observers.notify(ctx)

            vals = ctx.ir.read()
            if ctx.ir.collect_calibration(vals):        # standing still while the IR threshold settles
                ctx.hw.stop()
                continue

            frame = self._sense(ctx, vals)
            self._stop_if_mission_complete(ctx)
            ctx.fsm.step(frame)

    @staticmethod
    def _track_pose(ctx):
        ctx.odo.update()
        if ctx.fsm.current.snaps_axis and ctx.follower.lost_steps == 0:
            ctx.odo.apply_axis_snap()

    @staticmethod
    def _sense(ctx, vals):
        confirmed_pad = ctx.pads.update()
        if confirmed_pad is not None:
            ctx.checkpoints.process(confirmed_pad)

        ctx.led.update(ctx.checkpoints.target_idx)
        bits = ctx.ir.bits(vals)
        ctx.ir.refine_ground(vals, bits, ctx.pads.on_pad, ctx.odo.distance_from_start())
        ctx.obstacle.update()
        return Frame(bits=bits, on_pad=ctx.pads.on_pad)

    @staticmethod
    def _stop_if_mission_complete(ctx):
        if ctx.checkpoints.all_done and not ctx.fsm.is_in(names.FINISH, names.STOPPED):
            ctx.hw.stop()
            ctx.led.show("YELLOW")
            ctx.fsm.go(names.STOPPED)
