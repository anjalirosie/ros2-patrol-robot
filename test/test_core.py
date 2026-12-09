"""Unit tests for the ROS-independent core. Run with plain `pytest` (no ROS needed)
or with `colcon test` inside a ROS 2 workspace."""
import math

import numpy as np
import pytest

from patrol_robot.core import DiffDrive, Lidar, PatrolController, PatrolParams, World


def test_lidar_measures_distance_to_wall():
    world = World(circles=[], boxes=[])
    lidar = Lidar(world, n_beams=4, noise_std=0.0, range_max=20.0)       # beams at -180, -90, 0, 90 degrees
    ranges = lidar.scan(2.0, 3.0, 0.0)
    assert ranges[2] == pytest.approx(world.width - 2.0)  # straight ahead (+x)
    assert ranges[3] == pytest.approx(world.height - 3.0) # left (+y)
    assert ranges[1] == pytest.approx(3.0)                # right (-y)


def test_lidar_sees_circle():
    world = World(circles=[(5.0, 3.0, 0.5)], boxes=[])
    lidar = Lidar(world, n_beams=4, noise_std=0.0, range_max=20.0)
    assert lidar.scan(2.0, 3.0, 0.0)[2] == pytest.approx(2.5)


def test_lidar_respects_robot_heading():
    world = World(circles=[], boxes=[])
    lidar = Lidar(world, n_beams=4, noise_std=0.0, range_max=20.0)
    # Facing +y, the "straight ahead" beam should hit the top wall.
    assert lidar.scan(2.0, 3.0, math.pi / 2)[2] == pytest.approx(world.height - 3.0)


def test_robot_does_not_move_into_obstacles():
    world = World(circles=[(2.0, 1.0, 0.5)], boxes=[])
    robot = DiffDrive(world, x=1.0, y=1.0, theta=0.0)
    for _ in range(50):
        robot.step(0.5, 0.0, 0.1)
    assert robot.bumped
    assert robot.x < 2.0 - 0.5 - robot.radius + 1e-9


def test_controller_drives_toward_goal_when_clear():
    ctrl = PatrolController(PatrolParams(waypoints=[(5.0, 0.0)]))
    angles = np.linspace(-np.pi, np.pi, 180, endpoint=False)
    v, w = ctrl.update((0.0, 0.0, 0.0), np.full(180, 6.0), angles)
    assert v > 0.4 and abs(w) < 0.1
    assert ctrl.state == "DRIVING"


def test_controller_steers_around_obstacle_ahead():
    ctrl = PatrolController(PatrolParams(waypoints=[(5.0, 0.0)]))
    angles = np.linspace(-np.pi, np.pi, 180, endpoint=False)
    ranges = np.full(180, 6.0)
    ranges[np.abs(angles) < 0.2] = 0.8                  # something 0.8 m straight ahead
    v, w = ctrl.update((0.0, 0.0, 0.0), ranges, angles)
    assert ctrl.state == "AVOIDING" and abs(w) > 0.3


def test_pause_stops_robot():
    ctrl = PatrolController()
    ctrl.set_paused(True)
    angles = np.linspace(-np.pi, np.pi, 180, endpoint=False)
    assert ctrl.update((1.0, 1.0, 0.0), np.full(180, 6.0), angles) == (0.0, 0.0)
    assert ctrl.state == "PAUSED"


def test_full_patrol_two_laps_without_collision():
    world = World()
    robot = DiffDrive(world, 1.2, 1.2, 0.0)
    lidar = Lidar(world)
    ctrl = PatrolController()
    for _ in range(3000):                                 # 300 s budget at 10 Hz
        v, w = ctrl.update(robot.pose, lidar.scan(*robot.pose), lidar.angles)
        robot.step(v, w, 0.1)
        if ctrl.laps >= 2:
            break
    assert ctrl.laps >= 2
    assert not robot.bumped
