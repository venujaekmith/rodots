import math

from utils import AXLE_LENGTH, DIR_HEADING, N, WHEEL_RADIUS, angle_wrap


class Odometry:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.heading = DIR_HEADING[N]
        self.travelled = 0.0
        self.last_encoders = None

    def update(self, encoder_values):
        left_encoder, right_encoder = encoder_values
        if self.last_encoders is None:
            self.last_encoders = (left_encoder, right_encoder)
            return

        left_distance = (left_encoder - self.last_encoders[0]) * WHEEL_RADIUS
        right_distance = (right_encoder - self.last_encoders[1]) * WHEEL_RADIUS
        self.last_encoders = (left_encoder, right_encoder)

        distance = 0.5 * (left_distance + right_distance)
        heading_delta = (right_distance - left_distance) / AXLE_LENGTH
        midpoint_heading = self.heading + 0.5 * heading_delta
        self.x += distance * math.cos(midpoint_heading)
        self.y += distance * math.sin(midpoint_heading)
        self.heading = angle_wrap(self.heading + heading_delta)
        self.travelled += abs(distance)
