"""RGB status LED: steady colour of the next required checkpoint, with a confirmation blink."""

from ..config import CFG, LED_COLORS


class StatusLed:
    def __init__(self, hw):
        self.hw = hw
        self._blink_steps_left = 0
        self._blink_timer = 0
        self._blink_color = None

    def show(self, color_name):
        self.hw.set_led(LED_COLORS[color_name])

    def start_blink(self, color_name):
        self._blink_color = color_name
        self._blink_steps_left = CFG.mission.blink_cycles * 2
        self._blink_timer = 0

    def update(self, target_idx):
        """Call every step. `target_idx` selects the steady colour (past the last = YELLOW)."""
        if self._blink_steps_left > 0:
            self._blink_timer -= 1
            if self._blink_timer <= 0:
                lit = (self._blink_steps_left % 2 == 0)
                self.show(self._blink_color if lit else None)
                self._blink_steps_left -= 1
                self._blink_timer = CFG.mission.blink_half_steps
            return
        checkpoints = CFG.mission.checkpoints
        self.show("YELLOW" if target_idx >= len(checkpoints) else checkpoints[target_idx])
