#!/usr/bin/env python3
"""Offline check of the chapter 23 rotated search (no simulation, no weights): when the full image
shows no person, Yolo.detect searches a rotated window around the last seen one, returns the box in
the coordinates of the full image, and gives up after MEMORY misses."""
import sys

import numpy as np

from xtdrone_py.yolo import Yolo


class Fake(Yolo):
    """Finds the red square as a "person" in the passes listed in `hits` (counted per detect call)."""

    def __init__(self):
        self.last, self.misses = None, 0
        self.hits, self.passes = (1,), []

    def detect_upright(self, bgr, near=False):
        self.passes.append(near)
        ys, xs = np.nonzero(bgr[:, :, 2] > 128)
        if len(self.passes) not in self.hits or not len(xs):
            return []
        cx, cy = round(xs.mean()), round(ys.mean())
        return [("person", 0.8, cx - 10, cy - 20, cx + 10, cy + 20)]

    def look(self, center, hits):
        """One frame with the person at `center`: (boxes, passes made)."""
        image = np.zeros((360, 640, 3), np.uint8)
        image[center[1] - 4:center[1] + 5, center[0] - 4:center[0] + 5, 2] = 255
        self.hits, self.passes = hits, []
        return self.detect(image), self.passes


def at(box, center):
    _, _, x0, y0, x1, y1 = box
    return abs((x0 + x1) / 2 - center[0]) <= 2 and abs((y0 + y1) / 2 - center[1]) <= 2 and (x1 - x0, y1 - y0) == (20, 40)


y = Fake()
out, passes = y.look((500, 230), hits=())  # nobody seen yet: no search
assert out == [] and passes == [False], passes

out, passes = y.look((500, 230), hits=(1,))  # found in the full image: no search
assert passes == [False] and at(out[0], (500, 230)), (out, passes)

for hit, center in ((2, (540, 250)), (3, (580, 270))):  # found by the first or the second rotation
    out, passes = y.look(center, hits=(hit,))
    assert passes == [False] + [True] * (hit - 1) and at(out[0], center), (out, passes)

out, passes = y.look((60, 60), hits=(2, 3))  # far from the last position: outside the window
assert out == [], out

y = Fake()
y.look((630, 350), hits=(1,))
out, _ = y.look((630, 350), hits=(2,))  # window clipped at the image corner
assert at(out[0], (630, 350)), out

for _ in range(Yolo.MEMORY):
    _, passes = y.look((630, 350), hits=())
    assert passes == [False, True, True], passes
_, passes = y.look((630, 350), hits=())  # forgotten: no more extra passes
assert passes == [False], passes

print("PASS yolo_rotate")
sys.exit(0)
