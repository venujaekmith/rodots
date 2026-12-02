"""FOLLOW: track the line; watch for obstacles and crossbars."""

from . import names
from .base import State


class FollowState(State):
    name = names.FOLLOW
    snaps_axis = True

    def step(self, ctx, frame):
        if ctx.obstacle.confirmed:
            ctx.explorer.trigger_midpath_abort(f"Obstacle ({ctx.obstacle.value:.0f})")
            return

        if ctx.crossing.watch(frame.bits, ctx.odo.travelled, frame.on_pad):
            arrival = ctx.odo.corridor_dir()
            ctx.explorer.arrival_dir = arrival
            ctx.odo.dir_idx = arrival
            ctx.fsm.go(names.APPROACH)
            return

        if ctx.follower.follow(frame.bits):
            ctx.explorer.on_line_search_exhausted()
