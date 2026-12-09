"""A 2D room: rectangular walls plus circular and box obstacles."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class World:
    width: float = 10.0
    height: float = 8.0
    # (cx, cy, radius)
    circles: list = field(default_factory=lambda: [(4.5, 1.3, 0.45), (8.4, 4.2, 0.5), (3.0, 4.0, 0.6),
                                                  (1.3, 3.6, 0.35)])
    # (xmin, ymin, xmax, ymax)
    boxes: list = field(default_factory=lambda: [(5.0, 6.4, 5.8, 7.2), (5.6, 3.2, 6.4, 4.8)])

    def segments(self) -> np.ndarray:
        """All straight edges (walls and box sides) as an (M, 4) array of x1, y1, x2, y2."""
        w, h = self.width, self.height
        segs = [(0, 0, w, 0), (w, 0, w, h), (w, h, 0, h), (0, h, 0, 0)]
        for x0, y0, x1, y1 in self.boxes:
            segs += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
        return np.array(segs, dtype=float)

    def collides(self, x: float, y: float, radius: float) -> bool:
        if x < radius or y < radius or x > self.width - radius or y > self.height - radius:
            return True
        for cx, cy, r in self.circles:
            if np.hypot(x - cx, y - cy) < r + radius:
                return True
        for x0, y0, x1, y1 in self.boxes:
            # distance from point to the box
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            if np.hypot(dx, dy) < radius:
                return True
        return False
