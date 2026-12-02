"""State-machine plumbing."""

from dataclasses import dataclass
from typing import List


@dataclass
class Frame:
    """Per-step sensor snapshot handed to the active state."""
    bits: List[bool]        # IR sensors currently over the line
    on_pad: bool            # a checkpoint pad is under the robot


class State:
    name = ""
    snaps_axis = False      # True: odometry holds the cross-axis coordinate while in this state

    def enter(self, ctx):
        """Called on every transition into this state."""

    def step(self, ctx, frame):
        raise NotImplementedError


class StateMachine:
    def __init__(self, ctx, states):
        self.ctx = ctx
        self._states = {s.name: s for s in states}
        self.current = None

    @property
    def name(self):
        return self.current.name if self.current else None

    def is_in(self, *names):
        return self.name in names

    def go(self, name):
        self.current = self._states[name]
        self.current.enter(self.ctx)

    def step(self, frame):
        self.current.step(self.ctx, frame)
