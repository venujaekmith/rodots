from controller import Camera

from utils import IR_NAMES


class WebotsHardware:
    def __init__(self, robot):
        self.robot = robot
        self.step_ms = int(robot.getBasicTimeStep())

        self.left_motor = robot.getDevice("left_wheel_motor")
        self.right_motor = robot.getDevice("right_wheel_motor")
        self.left_encoder = robot.getDevice("left_wheel_encoder")
        self.right_encoder = robot.getDevice("right_wheel_encoder")
        self.front_sensor = robot.getDevice("front_obstacle_sensor")
        self.left_camera = robot.getDevice("checkpoint_color_left")
        self.right_camera = robot.getDevice("checkpoint_color_right")
        self.led = robot.getDevice("rgb_status_led")
        self.ir_sensors = [robot.getDevice(name) for name in IR_NAMES]

        if any(device is None for device in (
            self.left_motor, self.right_motor, self.left_encoder, self.right_encoder,
            self.front_sensor, self.left_camera, self.right_camera, self.led, *self.ir_sensors
        )):
            raise RuntimeError("Missing required eLLo device(s).")

        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)
        limits = [
            max_velocity
            for max_velocity in (self.left_motor.getMaxVelocity(), self.right_motor.getMaxVelocity())
            if max_velocity > 0
        ]
        self.max_velocity = min(limits) if limits else 8.0

        self.left_encoder.enable(self.step_ms)
        self.right_encoder.enable(self.step_ms)
        self.front_sensor.enable(self.step_ms)
        self.left_camera.enable(self.step_ms)
        self.right_camera.enable(self.step_ms)
        for sensor in self.ir_sensors:
            sensor.enable(self.step_ms)

    def step(self):
        return self.robot.step(self.step_ms)

    def read_encoders(self):
        return float(self.left_encoder.getValue()), float(self.right_encoder.getValue())

    def read_ir_values(self):
        return [float(sensor.getValue()) for sensor in self.ir_sensors]

    def read_front_value(self):
        return float(self.front_sensor.getValue())

    def camera_rgb_samples(self):
        for camera in (self.left_camera, self.right_camera):
            image = camera.getImage()
            if image is None:
                yield None
                continue

            width, height = camera.getWidth(), camera.getHeight()
            red = green = blue = 0.0
            count = 0
            for y in range(height // 2 - height // 8, height // 2 + height // 8):
                for x in range(width // 2 - width // 8, width // 2 + width // 8):
                    red += Camera.imageGetRed(image, width, x, y)
                    green += Camera.imageGetGreen(image, width, x, y)
                    blue += Camera.imageGetBlue(image, width, x, y)
                    count += 1
            yield (red / count, green / count, blue / count) if count > 0 else None

    def set_wheels(self, left_velocity, right_velocity):
        self.left_motor.setVelocity(left_velocity)
        self.right_motor.setVelocity(right_velocity)

    def set_led(self, color):
        self.led.set(color)
