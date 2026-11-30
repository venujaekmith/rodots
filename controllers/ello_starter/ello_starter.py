"""Webots entry point and application loop for the eLLo maze controller."""

import sys

from controller import Robot

from drive import Drive
from hardware_io import WebotsHardware
from navigation import ElloDiscreteStackController
from odometry import Odometry
from sensor_processing import SensorProcessor
from utils import CALIBRATION_STEPS


def main():
    try:
        hardware = WebotsHardware(Robot())
        sensors = SensorProcessor()
        odometry = Odometry()
        drive = Drive(hardware)
        navigation = ElloDiscreteStackController(hardware, sensors, odometry, drive)

        calibration_samples = []
        navigation.update_led()
        while hardware.step() != -1:
            navigation.steps += 1
            odometry.update(hardware.read_encoders())
            values = sensors.read_ir_valid(hardware.read_ir_values())

            if len(calibration_samples) < CALIBRATION_STEPS:
                calibration_samples.append(values)
                drive.set_wheels(0.0, 0.0)
                if len(calibration_samples) == CALIBRATION_STEPS:
                    sensors.calibrate_initial(calibration_samples)
                continue

            raw_pad = sensors.detect_pad_color(hardware.camera_rgb_samples())
            navigation.observe_pad(raw_pad)
            navigation.update_led()
            on_pad = (raw_pad is not None) or (navigation.active_pad is not None)
            bits = sensors.get_line_bits(values)
            sensors.refine_ground_calibration(
                values, bits, on_pad, odometry.x, odometry.y
            )
            front_value = sensors.read_front_median(hardware.read_front_value())
            navigation.process_step(bits, on_pad, front_value)
    except RuntimeError as exc:
        print(f"CONTROLLER ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
