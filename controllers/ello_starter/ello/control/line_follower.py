"""PID line following with bounded line-loss recovery, plus the YELLOW-pad creep."""

from ..config import CFG
from ..geometry import DIR_HEADING, angle_wrap, clamp
from ..perception.ir_line import line_error


class LineFollower:
    def __init__(self, hw, odo, obstacle):
        self.hw = hw
        self.odo = odo
        self.obstacle = obstacle
        self.last_side = 1.0
        self.reset()

    def reset(self):
        """Forget PID history and any line-loss search (call whenever the robot re-acquires a line)."""
        self.integral = 0.0
        self.prev_err = 0.0
        self.lost_steps = 0
        self.straight_stable_steps = 0

    def rewind_search(self):
        """Restart the sweep from the beginning without dropping the 'lost' status."""
        self.lost_steps = CFG.motion.lost_grace_steps + 1

    def follow(self, bits):
        """Drive one step. Returns True when the line has been lost for longer than the whole
        recovery budget (creep + sweep): the caller must decide what a lost line means."""
        err = line_error(bits)
        if err is None:
            return self._recover()

        self.lost_steps = 0
        if err != 0.0:
            self.last_side = -1.0 if err < 0 else 1.0

        pid = CFG.pid
        d_err = err - self.prev_err
        self.prev_err = err
        self.integral = clamp(self.integral + err, -pid.integral_limit, pid.integral_limit)
        turn = pid.kp * err + pid.ki * self.integral + pid.kd * d_err

        self._yaw_lock(err, d_err)

        motion = CFG.motion
        curve = min(1.0, abs(err) / pid.curve_err_scale + pid.curve_d_err_weight * abs(d_err))
        speed = motion.cruise_speed - (motion.cruise_speed - motion.curve_min_speed) * curve
        if self.obstacle.slowing:
            speed = min(speed, motion.approach_speed)

        self.hw.set_wheels(speed + turn, speed - turn)
        return False

    def park(self, bits):
        """Creep forward, gently steering toward the line (used to centre on the YELLOW pad)."""
        err = line_error(bits)
        speed = CFG.motion.approach_speed
        if err is None:
            self.hw.set_wheels(speed, speed)
        else:
            gain = CFG.pid.park_gain
            self.hw.set_wheels(speed + gain * err, speed - gain * err)

    # --- internals ---
    def _yaw_lock(self, err, d_err):
        """Cardinal yaw lock: tracking a centred line means heading == corridor direction."""
        pid = CFG.pid
        if abs(err) <= pid.stable_err and abs(d_err) <= pid.stable_d_err:
            self.straight_stable_steps += 1
            if self.straight_stable_steps >= pid.stable_steps:
                card_err = angle_wrap(DIR_HEADING[self.odo.dir_idx] - self.odo.heading)
                if abs(card_err) < CFG.motion.cardinal_lock_max:
                    self.odo.heading = angle_wrap(self.odo.heading + pid.yaw_lock_gain * card_err)
        else:
            self.straight_stable_steps = 0

    def _recover(self):
        motion = CFG.motion
        self.straight_stable_steps = 0
        self.lost_steps += 1
        if self.lost_steps <= motion.lost_grace_steps:
            creep = motion.cruise_speed * motion.lost_grace_speed_factor
            self.hw.set_wheels(creep, creep)
            return False
        if self.lost_steps <= motion.lost_grace_steps + motion.search_sweep_steps:
            sweep_step = self.lost_steps - motion.lost_grace_steps
            quarter = motion.search_sweep_steps // 4
            if sweep_step <= quarter:
                sweep_dir = self.last_side
            elif sweep_step <= 3 * quarter:
                sweep_dir = -self.last_side
            else:
                sweep_dir = self.last_side
            self.hw.set_wheels(motion.search_speed * sweep_dir, -motion.search_speed * sweep_dir)
            return False
        return True
