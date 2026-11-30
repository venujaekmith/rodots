import importlib
import sys
import types
import unittest
from unittest.mock import patch


class FakeDevice:
    def __init__(self, is_motor=False, is_camera=False):
        self.is_motor = is_motor
        self.is_camera = is_camera
        self.enabled_with = None
        self.velocities = []

    def setPosition(self, value):
        self.position = value

    def setVelocity(self, value):
        self.velocities.append(value)

    def getMaxVelocity(self):
        return 8.0

    def enable(self, step_ms):
        self.enabled_with = step_ms

    def getValue(self):
        return 0.0

    def getImage(self):
        return b"image" if self.is_camera else None

    def getWidth(self):
        return 32

    def getHeight(self):
        return 32

    def set(self, value):
        self.led_value = value


class FakeCamera:
    @staticmethod
    def imageGetRed(image, width, x, y):
        return 200

    @staticmethod
    def imageGetGreen(image, width, x, y):
        return 30

    @staticmethod
    def imageGetBlue(image, width, x, y):
        return 20


class FakeRobot:
    def __init__(self, device_names):
        self.devices = {
            name: FakeDevice(
                is_motor=name.endswith("_motor"),
                is_camera=name.startswith("checkpoint_color_"),
            )
            for name in device_names
        }
        self.requested_devices = []
        self.step_calls = 0

    def getBasicTimeStep(self):
        return 32

    def step(self, step_ms):
        self.step_calls += 1
        return 0 if self.step_calls <= 21 else -1

    def getDevice(self, name):
        self.requested_devices.append(name)
        return self.devices.get(name)


class HardwareIOTests(unittest.TestCase):
    def test_initializes_webots_devices_and_samples_both_cameras(self):
        from utils import IR_NAMES

        fake_controller = types.ModuleType("controller")
        fake_controller.Camera = FakeCamera
        device_names = [
            "left_wheel_motor",
            "right_wheel_motor",
            "left_wheel_encoder",
            "right_wheel_encoder",
            "front_obstacle_sensor",
            "checkpoint_color_left",
            "checkpoint_color_right",
            "rgb_status_led",
            *IR_NAMES,
        ]
        robot = FakeRobot(device_names)

        with patch.dict(sys.modules, {"controller": fake_controller}):
            hardware_module = importlib.import_module("hardware_io")
        hardware = hardware_module.WebotsHardware(robot)

        self.assertEqual(robot.requested_devices, device_names)
        enabled_names = [
            "left_wheel_encoder",
            "right_wheel_encoder",
            "front_obstacle_sensor",
            "checkpoint_color_left",
            "checkpoint_color_right",
            *IR_NAMES,
        ]
        self.assertTrue(all(robot.devices[name].enabled_with == 32 for name in enabled_names))
        self.assertEqual(robot.devices["left_wheel_motor"].position, float("inf"))
        self.assertEqual(robot.devices["right_wheel_motor"].position, float("inf"))
        self.assertEqual(hardware.read_encoders(), (0.0, 0.0))
        self.assertEqual(list(hardware.camera_rgb_samples()), [(200.0, 30.0, 20.0)] * 2)

    def test_webots_entrypoint_runs_calibration_and_navigation_cycles(self):
        from utils import IR_NAMES

        fake_controller = types.ModuleType("controller")
        fake_controller.Camera = FakeCamera
        fake_controller.Robot = lambda: FakeRobot([
            "left_wheel_motor",
            "right_wheel_motor",
            "left_wheel_encoder",
            "right_wheel_encoder",
            "front_obstacle_sensor",
            "checkpoint_color_left",
            "checkpoint_color_right",
            "rgb_status_led",
            *IR_NAMES,
        ])

        with patch.dict(sys.modules, {"controller": fake_controller}):
            entrypoint = importlib.import_module("ello_starter")
            self.assertEqual(entrypoint.main(), 0)
