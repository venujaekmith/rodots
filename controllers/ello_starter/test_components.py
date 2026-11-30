import math
import unittest

from drive import Drive
from navigation import ElloDiscreteStackController, StackFrame, TurnNode
from odometry import Odometry
from sensor_processing import SensorProcessor, classify_rgb


class FakeHardware:
    max_velocity = 3.0
    step_ms = 32

    def __init__(self):
        self.wheel_commands = []

    def set_wheels(self, left_velocity, right_velocity):
        self.wheel_commands.append((left_velocity, right_velocity))

    def set_led(self, color):
        self.led_color = color


class SensorProcessingTests(unittest.TestCase):
    def test_ir_calibration_ignores_invalid_values_and_sets_line_threshold(self):
        sensors = SensorProcessor()
        values = sensors.read_ir_valid(
            [100.0, 120.0, 140.0, 200.0, 250.0, 280.0, 300.0, 0.0, float("nan")]
        )

        sensors.calibrate_initial([values])

        self.assertAlmostEqual(sensors.black_ref, 100.0)
        self.assertAlmostEqual(sensors.ground_ref, 200.0)
        self.assertAlmostEqual(sensors.ir_threshold, 136.0)
        self.assertEqual(
            sensors.get_line_bits(values),
            [True, True, False, False, False, False, False, False, False],
        )

    def test_checkpoint_color_classifier_keeps_existing_colors_and_dark_rejection(self):
        self.assertEqual(classify_rgb(220, 30, 20), "RED")
        self.assertEqual(classify_rgb(30, 210, 25), "GREEN")
        self.assertEqual(classify_rgb(30, 40, 210), "BLUE")
        self.assertEqual(classify_rgb(220, 190, 20), "YELLOW")
        self.assertIsNone(classify_rgb(10, 10, 10))

    def test_front_sensor_uses_three_sample_median(self):
        sensors = SensorProcessor()
        self.assertEqual(sensors.read_front_median(500.0), 500.0)
        self.assertEqual(sensors.read_front_median(100.0), 500.0)
        self.assertEqual(sensors.read_front_median(300.0), 300.0)
        self.assertEqual(sensors.read_front_median(float("nan")), 100.0)


class DriveAndOdometryTests(unittest.TestCase):
    def test_drive_limits_wheels_and_slows_for_obstacle_warning(self):
        hardware = FakeHardware()
        drive = Drive(hardware)
        drive.set_wheels(5.0, -5.0)
        self.assertEqual(hardware.wheel_commands[-1], (3.0, -3.0))

        drive.turn(0.5)
        self.assertEqual(hardware.wheel_commands[-1], (-1.45, 1.45))

        centered_line = [False, False, False, True, False, False, False]
        drive.follow_line(centered_line, 0.0, 380.0, lambda: self.fail("unexpected dead end"))
        self.assertEqual(hardware.wheel_commands[-1], (2.8, 2.8))

    def test_odometry_uses_encoder_delta_and_tracks_absolute_travel(self):
        odometry = Odometry()
        odometry.update((0.0, 0.0))
        odometry.update((1.0, 1.0))

        self.assertAlmostEqual(odometry.x, 0.1)
        self.assertAlmostEqual(odometry.y, 0.0)
        self.assertAlmostEqual(odometry.travelled, 0.1)
        self.assertTrue(math.isclose(odometry.heading, 0.0, abs_tol=1e-12))

    def test_navigation_uses_injected_components_and_keeps_navigation_records(self):
        hardware = FakeHardware()
        odometry = Odometry()
        sensors = SensorProcessor()
        drive = Drive(hardware)
        navigation = ElloDiscreteStackController(hardware, sensors, odometry, drive)

        navigation.x = 1.25
        self.assertEqual(odometry.x, 1.25)
        self.assertEqual(navigation.junctions[0].untried_dirs(), [])
        self.assertEqual(StackFrame(1, 0.0, 0.0, 4).return_dir, 4)
        self.assertEqual(TurnNode(2, 0.0, 0.0, 1, 0, 1).delta, 1)

    def test_line_loss_transitions_to_return_turn_and_resets_drive_state(self):
        hardware = FakeHardware()
        sensors = SensorProcessor()
        drive = Drive(hardware)
        navigation = ElloDiscreteStackController(
            hardware, sensors, Odometry(), drive
        )

        for _ in range(96):
            navigation.follow_line([False] * 7)
        self.assertEqual(navigation.state, navigation.ABORT_TURN)

        navigation.heading = navigation.target_heading
        navigation.process_step([False] * 7, False, 0.0)

        self.assertEqual(navigation.state, navigation.FOLLOW)
        self.assertEqual(drive.lost_steps, 0)
        self.assertEqual(list(sensors.front_buf), [])


if __name__ == "__main__":
    unittest.main()
