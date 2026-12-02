"""Fake Webots `controller` module + deterministic sensor scenario generator."""
import math
import random
import sys
import types

STEP_MS = 16
WHEEL_R = 0.10


class FakeDevice:
    def __init__(self, robot, name):
        self.robot, self.name = robot, name
        self.vel = 0.0
        self.pos = 0.0

    # motors
    def setPosition(self, p): pass
    def setVelocity(self, v):
        self.vel = v
        self.robot.trace_cmds.append((self.name, round(v, 9)))
    def getMaxVelocity(self): return 12.0
    # sensors
    def enable(self, ms): pass
    def getValue(self):
        r = self.robot
        n = self.name
        if n.endswith("_encoder"):
            return self.pos
        if n.startswith("ir_line_"):
            return r.ir[int(n.split("_")[-1])]
        if n == "front_obstacle_sensor":
            return r.front
        return 0.0
    # camera
    def getImage(self): return self.robot.cam_color
    def getWidth(self): return 8
    def getHeight(self): return 8
    # led
    def set(self, rgb): self.robot.trace_cmds.append(("led", rgb))


class FakeRobot:
    def __init__(self, seed, mode="mixed"):
        self.rng = random.Random(seed)
        self.devs = {}
        self.trace_cmds = []
        self.ir = [200.0] * 7
        self.front = 0.0
        self.cam_color = (60, 60, 60)
        self.t = 0
        self.mode = mode
        prof = seed % 5
        # (mode weights, pad probability, obstacle probability, lost-duration max)
        self.mode_weights = [
            [40, 8, 8, 7, 7, 6, 5, 4, 7, 3],
            [30, 5, 5, 12, 12, 10, 8, 6, 6, 2],
            [55, 6, 6, 4, 4, 3, 2, 1, 10, 1],
            [35, 8, 8, 8, 8, 8, 6, 4, 12, 3],
            [45, 4, 4, 9, 9, 5, 3, 2, 4, 1],
        ][prof]
        self.pad_p = [0.012, 0.0, 0.004, 0.02, 0.008][prof]
        self.obs_p = [0.006, 0.004, 0.002, 0.012, 0.0][prof]
        self.lost_max = [90, 40, 120, 90, 20][prof]
        self.pad_pool = (["GREEN", "RED", "BLUE", "YELLOW", "RED", "BLUE"] if prof != 3
                         else ["BLUE", "YELLOW", "RED", "GREEN", "YELLOW", "BLUE", "RED"])
        # scenario state
        self.ir_mode, self.ir_left = "center", 0
        self.cam_left, self.cam_seq = 0, None
        self.front_left = 0
        self.colors = {"GREEN": (40, 220, 40), "RED": (230, 40, 40), "BLUE": (40, 40, 230),
                       "YELLOW": (230, 230, 40), None: (60, 60, 60)}

    def getBasicTimeStep(self): return float(STEP_MS)

    def getDevice(self, name):
        if name not in self.devs:
            self.devs[name] = FakeDevice(self, name)
        return self.devs[name]

    def _scenario(self):
        rng = self.rng
        if self.t < 16:                       # calibration window: still on floor with a dark mark
            self.ir = [100.0 if i == 3 else 200.0 for i in range(7)]
            self.front, self.cam_color = 0.0, self.colors[None]
            return
        if self.ir_left <= 0:
            self.ir_mode = rng.choices(
                ["center", "left_of", "right_of", "bar_l", "bar_r", "bar_both", "bar_t", "full", "lost", "wide"],
                weights=self.mode_weights)[0]
            self.ir_left = rng.randint(2, 14) if self.ir_mode != "lost" else rng.randint(3, self.lost_max)
        self.ir_left -= 1
        m = self.ir_mode
        on = set()
        if m == "center": on = {3} | ({2} if rng.random() < .3 else set()) | ({4} if rng.random() < .3 else set())
        elif m == "left_of": on = {1, 2}
        elif m == "right_of": on = {4, 5}
        elif m == "bar_l": on = {0, 1, 2, 3}
        elif m == "bar_r": on = {3, 4, 5, 6}
        elif m == "bar_both": on = {0, 1, 2, 3, 4, 5, 6} if rng.random() < .6 else {0, 1, 3, 5, 6}
        elif m == "bar_t": on = {0, 1, 5, 6}
        elif m == "full": on = set(range(7))
        elif m == "wide": on = {1, 2, 3, 4, 5}
        self.ir = [(100.0 + rng.random() * 8) if i in on else (200.0 + rng.random() * 10) for i in range(7)]

        # front sensor
        if self.front_left > 0:
            self.front_left -= 1
            self.front = 520.0 + rng.random() * 40
        elif rng.random() < self.obs_p:
            self.front_left = rng.randint(1, 5)
            self.front = 520.0
        elif rng.random() < 0.01:
            self.front = rng.choice([310.0, 430.0, 490.0])
        else:
            self.front = rng.random() * 20

        # camera pads
        if self.cam_left > 0:
            self.cam_left -= 1
            self.cam_color = self.colors[self.cam_seq]
        elif rng.random() < self.pad_p:
            self.cam_seq = rng.choice(self.pad_pool)
            self.cam_left = rng.randint(2, 12)
            self.cam_color = self.colors[self.cam_seq]
        else:
            self.cam_color = self.colors[None]

    def step(self, ms):
        # integrate wheels from the velocities commanded during the previous step
        dt = ms / 1000.0
        for n in ("left_wheel_encoder", "right_wheel_encoder"):
            motor = self.getDevice(n.replace("encoder", "motor"))
            self.getDevice(n).pos += motor.vel * dt
        self.t += 1
        self._scenario()
        return -1 if self.t > self.max_steps else 0

    max_steps = 20000


class FakeCamera:
    @staticmethod
    def imageGetRed(img, w, x, y): return img[0]
    @staticmethod
    def imageGetGreen(img, w, x, y): return img[1]
    @staticmethod
    def imageGetBlue(img, w, x, y): return img[2]


def install():
    mod = types.ModuleType("controller")
    mod.Robot = FakeRobot
    mod.Camera = FakeCamera
    sys.modules["controller"] = mod
    ge = types.ModuleType("graph_export")
    ge.update = lambda c: None
    sys.modules["graph_export"] = ge
