"""Thin wrapper over the Webots devices. The only module (with pad_color) that touches the API."""

import math

from .config import CFG
from .geometry import clamp


class Hardware:
    def __init__(self, robot):
        self.robot = robot
        self.step_ms = int(robot.getBasicTimeStep())

        self.left_motor = robot.getDevice("left_wheel_motor")
        self.right_motor = robot.getDevice("right_wheel_motor")
        self.left_enc = robot.getDevice("left_wheel_encoder")
        self.right_enc = robot.getDevice("right_wheel_encoder")
        self.front_sensor = robot.getDevice("front_obstacle_sensor")
        self.cam_left = robot.getDevice("checkpoint_color_left")
        self.cam_right = robot.getDevice("checkpoint_color_right")
        self.led = robot.getDevice("rgb_status_led")
        self.ir = [robot.getDevice(name) for name in CFG.robot.ir_names]

        required = (self.left_motor, self.right_motor, self.left_enc, self.right_enc,
                    self.front_sensor, self.cam_left, self.cam_right, self.led, *self.ir)
        if any(d is None for d in required):
            raise RuntimeError("Missing required eLLo device(s).")

        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.stop()
        limits = [m for m in (self.left_motor.getMaxVelocity(), self.right_motor.getMaxVelocity()) if m > 0]
        self.max_vel = min(limits) if limits else 8.0

        for dev in (self.left_enc, self.right_enc, self.front_sensor, self.cam_left, self.cam_right, *self.ir):
            dev.enable(self.step_ms)

    # --- actuation ---
    def step(self):
        return self.robot.step(self.step_ms)

    def set_wheels(self, left_v, right_v):
        self.left_motor.setVelocity(clamp(left_v, -self.max_vel, self.max_vel))
        self.right_motor.setVelocity(clamp(right_v, -self.max_vel, self.max_vel))

    def stop(self):
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

    def set_led(self, rgb):
        self.led.set(rgb)

    # --- sensing ---
    def read_encoders(self):
        return float(self.left_enc.getValue()), float(self.right_enc.getValue())

    def read_ir(self):
        """Raw IR values; invalid readings (non-finite or <= 1) become NaN."""
        vals = []
        for s in self.ir:
            v = float(s.getValue())
            vals.append(v if (math.isfinite(v) and v > 1.0) else float("nan"))
        return vals

    def read_front(self):
        return float(self.front_sensor.getValue())

    @property
    def cameras(self):
        return (self.cam_left, self.cam_right)
