import math

from utils import (
    APPROACH_SPEED,
    CRUISE_SPEED,
    CURVE_MIN_SPEED,
    DIR_HEADING,
    IR_WEIGHTS,
    KI,
    KD,
    KP,
    LOST_GRACE_STEPS,
    MAX_LINE_SENSORS,
    OBSTACLE_SLOWDOWN,
    SEARCH_SPEED,
    SEARCH_SWEEP_STEPS,
    TURN_GAIN,
    TURN_MAX_SPEED,
    TURN_MIN_SPEED,
    clamp,
    heading_to_octant,
    angle_wrap,
)


class Drive:
    def __init__(self, hardware):
        self.hardware = hardware
        self.integral = 0.0
        self.prev_err = 0.0
        self.last_side = 1.0
        self.lost_steps = 0
        self.straight_stable_steps = 0

    def set_wheels(self, left_velocity, right_velocity):
        max_velocity = self.hardware.max_velocity
        self.hardware.set_wheels(
            clamp(left_velocity, -max_velocity, max_velocity),
            clamp(right_velocity, -max_velocity, max_velocity),
        )

    def reset_line_state(self):
        self.prev_err = 0.0
        self.integral = 0.0
        self.lost_steps = 0
        self.straight_stable_steps = 0

    def turn(self, error):
        speed = clamp(TURN_GAIN * abs(error), TURN_MIN_SPEED, TURN_MAX_SPEED)
        speed = speed if error > 0 else -speed
        self.set_wheels(-speed, speed)

    def search_turn(self, error):
        speed = SEARCH_SPEED if error > 0 else -SEARCH_SPEED
        self.set_wheels(-speed, speed)

    def follow_line(self, bits, heading, front_value, on_dead_end):
        count = sum(bits)
        if count == 0 or count > MAX_LINE_SENSORS:
            self.straight_stable_steps = 0
            self.lost_steps += 1
            if self.lost_steps <= LOST_GRACE_STEPS:
                self.set_wheels(CRUISE_SPEED * 0.45, CRUISE_SPEED * 0.45)
            elif self.lost_steps <= LOST_GRACE_STEPS + SEARCH_SWEEP_STEPS:
                self.set_wheels(SEARCH_SPEED * self.last_side, -SEARCH_SPEED * self.last_side)
            else:
                on_dead_end()
            return None, None

        self.lost_steps = 0
        error = sum(weight for weight, bit in zip(IR_WEIGHTS, bits) if bit) / count
        if error != 0.0:
            self.last_side = -1.0 if error < 0 else 1.0

        derivative = error - self.prev_err
        self.prev_err = error
        self.integral = clamp(self.integral + error, -15.0, 15.0)
        turn = KP * error + KI * self.integral + KD * derivative

        updated_heading = None
        updated_direction = None
        if abs(error) <= 0.30 and abs(derivative) <= 0.12:
            self.straight_stable_steps += 1
            if self.straight_stable_steps >= 4:
                nearest_octant = heading_to_octant(heading)
                octant_error = angle_wrap(DIR_HEADING[nearest_octant] - heading)
                if abs(octant_error) < math.radians(18):
                    updated_direction = nearest_octant
                    updated_heading = angle_wrap(heading + 0.12 * octant_error)
        else:
            self.straight_stable_steps = 0

        curve = min(1.0, abs(error) / 1.5 + 0.35 * abs(derivative))
        speed = CRUISE_SPEED - (CRUISE_SPEED - CURVE_MIN_SPEED) * curve
        if front_value >= OBSTACLE_SLOWDOWN:
            speed = min(speed, APPROACH_SPEED)
        self.set_wheels(speed + turn, speed - turn)
        return updated_heading, updated_direction

    def park_on_yellow(self, bits):
        count = sum(bits)
        if 1 <= count <= MAX_LINE_SENSORS:
            error = sum(weight for weight, bit in zip(IR_WEIGHTS, bits) if bit) / count
            self.set_wheels(APPROACH_SPEED + 0.8 * error, APPROACH_SPEED - 0.8 * error)
        else:
            self.set_wheels(APPROACH_SPEED, APPROACH_SPEED)
