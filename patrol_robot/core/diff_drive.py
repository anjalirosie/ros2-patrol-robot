"""Differential-drive robot (like a TurtleBot): two wheels, commanded with
linear velocity v and angular velocity w, exactly what geometry_msgs/Twist carries."""
from __future__ import annotations

import numpy as np

from .world import World


class DiffDrive:
    def __init__(self, world: World, x=1.0, y=1.0, theta=0.0, radius=0.2,
                 max_v=0.6, max_w=2.0):
        self.world = world
        self.x, self.y, self.theta = x, y, theta
        self.radius, self.max_v, self.max_w = radius, max_v, max_w
        self.v = self.w = 0.0
        self.bumped = False

    def step(self, v_cmd: float, w_cmd: float, dt: float):
        self.v = float(np.clip(v_cmd, -self.max_v, self.max_v))
        self.w = float(np.clip(w_cmd, -self.max_w, self.max_w))
        nx = self.x + self.v * np.cos(self.theta) * dt
        ny = self.y + self.v * np.sin(self.theta) * dt
        self.theta = float((self.theta + self.w * dt + np.pi) % (2 * np.pi) - np.pi)
        if self.world.collides(nx, ny, self.radius):
            self.bumped = True       # a real bumper would trigger; we just refuse to move
            self.v = 0.0
        else:
            self.x, self.y = nx, ny

    @property
    def pose(self):
        return self.x, self.y, self.theta
