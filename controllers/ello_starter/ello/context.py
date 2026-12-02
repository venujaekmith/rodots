"""Context: builds every component once and is the single object handed to states and plugins.

Components never import each other; they reach their collaborators through `ctx.<component>`.
"""

from .control.line_follower import LineFollower
from .control.rotation import Rotator
from .hardware import Hardware
from .mapping.topology import TopologyGraph
from .mission.checkpoints import CheckpointManager
from .mission.explorer import Explorer
from .mission.led import StatusLed
from .odometry import Odometry
from .perception.crossing import CrossingDetector
from .perception.ir_line import IRLine
from .perception.obstacle import ObstacleDetector
from .perception.pad_color import PadDetector
from .states.registry import build_state_machine


class Context:
    def __init__(self, robot):
        self.steps = 0

        # sensing & actuation
        self.hw = Hardware(robot)
        self.odo = Odometry(self.hw)
        self.ir = IRLine(self.hw)
        self.pads = PadDetector(self.hw)
        self.obstacle = ObstacleDetector(self.hw)
        self.crossing = CrossingDetector()

        # control
        self.follower = LineFollower(self.hw, self.odo, self.obstacle)
        self.rotator = Rotator(self.hw, self.odo)

        # map & mission
        self.graph = TopologyGraph()
        self.led = StatusLed(self.hw)
        self.checkpoints = CheckpointManager(self)
        self.explorer = Explorer(self)

        # behaviour
        self.fsm = build_state_machine(self)

    @property
    def elapsed_s(self):
        return (self.steps * self.hw.step_ms) / 1000.0
