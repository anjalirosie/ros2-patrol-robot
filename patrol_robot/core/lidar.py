"""Simulated 2D lidar: cast rays from the robot and return the distance to the
first thing each ray hits. Mirrors the fields of sensor_msgs/LaserScan."""
from __future__ import annotations

import numpy as np

from .world import World


class Lidar:
    def __init__(self, world: World, n_beams: int = 180, fov: float = 2 * np.pi,
                 range_max: float = 6.0, noise_std: float = 0.01, seed: int = 0):
        self.world = world
        self.angle_min = -fov / 2
        self.angle_increment = fov / n_beams
        self.angles = self.angle_min + self.angle_increment * np.arange(n_beams)
        self.range_max = range_max
        self.noise_std = noise_std
        self.rng = np.random.default_rng(seed)
        self._segs = world.segments()

    def scan(self, x: float, y: float, theta: float) -> np.ndarray:
        dirs = np.column_stack([np.cos(self.angles + theta), np.sin(self.angles + theta)])  # (B, 2)
        ranges = np.full(len(dirs), self.range_max)

        # Ray vs line segment: solve  p + t*d = a + s*(b - a)  for t >= 0, 0 <= s <= 1.
        a = self._segs[:, :2]
        e = self._segs[:, 2:] - a                                     # (M, 2)
        denom = dirs[:, None, 0] * e[None, :, 1] - dirs[:, None, 1] * e[None, :, 0]  # (B, M)
        ap = a[None, :, :] - np.array([x, y])                         # (1, M, 2)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (ap[..., 0] * e[None, :, 1] - ap[..., 1] * e[None, :, 0]) / denom
            s = (ap[..., 0] * dirs[:, None, 1] - ap[..., 1] * dirs[:, None, 0]) / denom
        hit = (np.abs(denom) > 1e-12) & (t >= 0) & (s >= 0) & (s <= 1)
        t = np.where(hit, t, np.inf)
        ranges = np.minimum(ranges, t.min(axis=1))

        # Ray vs circle: |p + t*d - c|^2 = r^2, a quadratic in t.
        for cx, cy, r in self.world.circles:
            oc = np.array([x - cx, y - cy])
            b = dirs @ oc
            c = oc @ oc - r * r
            disc = b * b - c
            t_hit = -b - np.sqrt(np.maximum(disc, 0))
            valid = (disc >= 0) & (t_hit >= 0)
            ranges = np.where(valid, np.minimum(ranges, t_hit), ranges)

        ranges = ranges + self.rng.normal(0, self.noise_std, len(ranges))
        return np.clip(ranges, 0.0, self.range_max)
