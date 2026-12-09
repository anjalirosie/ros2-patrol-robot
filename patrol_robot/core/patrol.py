"""Patrol controller: visit waypoints in a loop while avoiding obstacles seen by the lidar.

Each update it picks a heading to drive toward:
  1. Mark every lidar beam as blocked if something is closer than `look_ahead`
     (or closer than the goal, whichever is nearer).
  2. "Inflate" each blocked beam by the robot's angular width at that distance, so
     we never pick a gap the robot can't fit through.
  3. Among the free directions, choose the one closest to the goal direction.
  4. Steer toward it with a proportional controller; slow down when turning sharply
     or when something is close in front.

This is a simplified Vector Field Histogram (VFH): purely reactive, no map needed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class PatrolParams:
    waypoints: list = field(default_factory=lambda: [(8.5, 1.2), (8.5, 6.8), (1.2, 6.8), (1.2, 1.2)])
    goal_tolerance: float = 0.25
    max_v: float = 0.5
    k_heading: float = 2.0
    look_ahead: float = 1.0       # only obstacles closer than this affect steering
    robot_radius: float = 0.2
    safety_margin: float = 0.15
    stop_distance: float = 0.3    # emergency stop if anything is this close in front


class PatrolController:
    IDLE, DRIVING, AVOIDING, PAUSED = "IDLE", "DRIVING", "AVOIDING", "PAUSED"

    def __init__(self, params: PatrolParams | None = None):
        self.p = params or PatrolParams()
        self.index = 0
        self.laps = 0
        self.paused = False
        self.state = self.IDLE

    @property
    def goal(self):
        return self.p.waypoints[self.index]

    def set_paused(self, paused: bool):
        self.paused = paused

    def choose_heading(self, goal_angle, ranges, angles, goal_dist):
        """Return the free beam angle (robot frame) closest to goal_angle, or None."""
        horizon = min(self.p.look_ahead, goal_dist)
        blocked = np.zeros(len(angles), dtype=bool)
        width = self.p.robot_radius + self.p.safety_margin
        for r, a in zip(ranges, angles):
            if r < horizon:
                half = math.asin(min(1.0, width / max(r, 1e-3)))   # angular half-width to inflate
                blocked |= np.abs(wrap(angles - a)) <= half
        free = np.flatnonzero(~blocked)
        if len(free) == 0:
            return None
        return float(angles[free[np.argmin(np.abs(wrap(angles[free] - goal_angle)))]])

    def update(self, pose, ranges, angles):
        """Returns (v, w). Call at a fixed rate with the latest pose and scan."""
        if self.paused:
            self.state = self.PAUSED
            return 0.0, 0.0
        x, y, theta = pose
        gx, gy = self.goal
        dist = math.hypot(gx - x, gy - y)
        if dist < self.p.goal_tolerance:
            self.index = (self.index + 1) % len(self.p.waypoints)
            if self.index == 0:
                self.laps += 1
            gx, gy = self.goal
            dist = math.hypot(gx - x, gy - y)

        ranges, angles = np.asarray(ranges), np.asarray(angles)
        goal_angle = wrap(math.atan2(gy - y, gx - x) - theta)        # in robot frame
        heading = self.choose_heading(goal_angle, ranges, angles, dist)
        if heading is None:                                           # boxed in: rotate in place
            self.state = self.AVOIDING
            return 0.0, 1.0
        # If the best free direction is (within one beam) the goal direction, the way is clear.
        beam = abs(angles[1] - angles[0]) if len(angles) > 1 else 0.0
        self.state = self.DRIVING if abs(wrap(heading - goal_angle)) <= beam else self.AVOIDING

        front = np.abs(angles) < math.radians(25)
        min_front = float(ranges[front].min()) if front.any() else np.inf
        w = self.p.k_heading * heading
        # Drive slower when turning (cos term) and when obstacles are near in front.
        v = self.p.max_v * max(0.0, math.cos(heading)) * min(1.0, dist / 0.5)
        v *= float(np.clip((min_front - self.p.stop_distance) / 0.5, 0.0, 1.0))
        return v, w
