"""Checkpoint pad colour classification with multi-frame confirmation."""

from collections import deque

from controller import Camera

from ..config import CFG


def classify_rgb(r, g, b):
    top = max(r, g, b)
    low = min(r, g, b)
    if top < 45.0 or (top - low) / top <= 0.20:
        return None
    rn, gn, bn = r / top, g / top, b / top
    if rn > 0.78 and gn > 0.55 and bn < 0.48 and top >= 125.0 and abs(rn - gn) < 0.42:
        return "YELLOW"
    if rn > 0.72 and top >= 150.0 and rn > gn * 1.18 and rn > bn * 1.25:
        return "RED"
    if gn > 0.68 and top >= 125.0 and gn > rn * 1.12 and gn > bn * 1.12:
        return "GREEN"
    if bn > 0.62 and top >= 125.0 and bn > rn * 1.08 and bn > gn * 1.08:
        return "BLUE"
    return None


class PadDetector:
    def __init__(self, hw):
        self.hw = hw
        self._votes = deque(maxlen=CFG.mission.pad_confirm_frames)
        self._clear_count = 0
        self.raw = None             # colour seen this frame (unconfirmed)
        self.active = None          # confirmed colour we are currently standing on

    @property
    def on_pad(self):
        return self.raw is not None or self.active is not None

    def update(self):
        """Process one frame. Returns a colour the first time it is confirmed, otherwise None."""
        self.raw = self._detect()
        self._votes.append(self.raw)
        votes = self._votes
        newly_confirmed = None
        if len(votes) == votes.maxlen and votes[0] is not None and all(v == votes[0] for v in votes):
            self._clear_count = 0
            if votes[0] != self.active:
                self.active = votes[0]
                newly_confirmed = votes[0]
        elif self.raw is None:
            self._clear_count += 1
            if self._clear_count >= CFG.mission.pad_exit_frames:
                self.active = None
        return newly_confirmed

    def _detect(self):
        for cam in self.hw.cameras:
            img = cam.getImage()
            if img is None:
                continue
            w, h = cam.getWidth(), cam.getHeight()
            r = g = b = 0.0
            cnt = 0
            for y in range(h // 2 - h // 8, h // 2 + h // 8):
                for x in range(w // 2 - w // 8, w // 2 + w // 8):
                    r += Camera.imageGetRed(img, w, x, y)
                    g += Camera.imageGetGreen(img, w, x, y)
                    b += Camera.imageGetBlue(img, w, x, y)
                    cnt += 1
            if cnt > 0:
                color = classify_rgb(r / cnt, g / cnt, b / cnt)
                if color is not None:
                    return color
        return None
