"""Traffic light state from a camera image.

A lit lamp shows up as a small, very bright, very saturated blob of red, amber
or green, sitting inside a dark lamp housing. That last part is what tells a
lamp apart from red stripes on a building, a red-and-white road sign or a
yellow road marking. We only look at the upper part of the image (lamps hang
above the road), and the controller only asks when the map says an
intersection with lights is coming up.
"""

import cv2
import numpy as np

UPPER_PART = 0.56          # only look above the horizon: lamps hang higher than the camera,
                           # road markings and cones are below it
LEFT_SKIP = 0.20           # ignore the left 20 %: with right-hand traffic our lights
                           # hang over the road or stand on the right
MIN_AREA, MAX_AREA = 2, 90  # lamp size in pixels (640x400 camera, 80 deg wide, ~5-35 m away)
MAX_ASPECT = 2.6           # lamps are round-ish, not long stripes
RING = 3                   # pixels around the blob that must be dark housing
MAX_RING_BRIGHTNESS = 120  # mean V (0-255) of that ring

COLOURS = {
    # name: list of (H low, H high), S min, V min   (OpenCV H is 0-179)
    "red": ([(0, 10), (165, 179)], 110, 160),
    "amber": ([(11, 32)], 110, 170),
    "green": ([(40, 95)], 80, 140),
}


def detect(bgr, turn="straight"):
    """Return (state, lamps). state is 'red', 'amber', 'green' or None.

    lamps is a list of (colour, x, y, area) for drawing/debugging.

    A big crossroads has several light heads on one arm: one for traffic going
    straight or turning right, and a left-turn arrow further out over the left
    lanes. Each head has exactly one lamp lit, and the arrow is red whenever
    straight-on traffic has green. So we read only the head that is for us:
    the rightmost lit lamp when going straight or right, the leftmost one when
    turning left.
    """
    h_img = bgr.shape[0]
    top = bgr[: int(UPPER_PART * h_img)]
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    lamps = []
    for colour, (hue_ranges, s_min, v_min) in COLOURS.items():
        mask = np.zeros(H.shape, bool)
        for lo, hi in hue_ranges:
            mask |= (H >= lo) & (H <= hi)
        mask &= (S >= s_min) & (V >= v_min)
        n, _, stats, centroids = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if not (MIN_AREA <= area <= MAX_AREA):
                continue
            if centroids[i][0] < LEFT_SKIP * top.shape[1]:
                continue
            if max(w, h) / max(1, min(w, h)) > MAX_ASPECT:
                continue
            x0, y0 = max(0, x - RING), max(0, y - RING)
            x1, y1 = min(top.shape[1], x + w + RING), min(top.shape[0], y + h + RING)
            ring = V[y0:y1, x0:x1].astype(float)
            inside = mask[y0:y1, x0:x1]
            if ring[~inside].size == 0 or ring[~inside].mean() > MAX_RING_BRIGHTNESS:
                continue  # not surrounded by a dark housing -> sign, building, sky...
            lamps.append((colour, float(centroids[i][0]), float(centroids[i][1]), int(area)))

    if not lamps:
        return None, lamps
    ours = min(lamps, key=lambda l: l[1]) if turn == "left" else max(lamps, key=lambda l: l[1])
    return ours[0], lamps


class LightFilter:
    """Debounce: a state must be seen in `need` of the last `window` frames."""

    def __init__(self, window=6, need=3):
        self.window, self.need = window, need
        self.history = []

    def update(self, state):
        self.history = (self.history + [state])[-self.window:]
        for s in ("red", "amber", "green"):
            if self.history.count(s) >= self.need:
                return s
        return None

    def reset(self):
        self.history = []
