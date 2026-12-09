"""Integration test: run sim_node and patrol_node together in one process and check
that the robot actually moves, status is published, and the pause service works.
Skipped automatically when ROS 2 (rclpy) isn't installed."""
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402

from patrol_robot.patrol_node import PatrolNode  # noqa: E402
from patrol_robot.sim_node import SimNode  # noqa: E402


def spin_for(executor, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)


@pytest.fixture
def system():
    rclpy.init()
    sim, patrol = SimNode(), PatrolNode()
    probe = rclpy.create_node("test_probe")
    ex = SingleThreadedExecutor()
    for n in (sim, patrol, probe):
        ex.add_node(n)
    yield ex, sim, patrol, probe
    for n in (sim, patrol, probe):
        ex.remove_node(n)
        n.destroy_node()
    rclpy.shutdown()


def test_robot_patrols_and_can_be_paused(system):
    ex, sim, patrol, probe = system
    odoms, statuses = [], []
    probe.create_subscription(Odometry, "odom", odoms.append, 10)
    probe.create_subscription(String, "patrol/status", lambda m: statuses.append(m.data), 10)

    spin_for(ex, 3.0)
    assert len(odoms) > 20, "simulator should publish odometry at ~20 Hz"
    start = odoms[0].pose.pose.position
    end = odoms[-1].pose.pose.position
    assert abs(end.x - start.x) + abs(end.y - start.y) > 0.3, "robot should be moving"
    assert any("DRIVING" in s or "AVOIDING" in s for s in statuses)

    client = probe.create_client(SetBool, "patrol/pause")
    assert client.wait_for_service(timeout_sec=2.0)
    future = client.call_async(SetBool.Request(data=True))
    end_t = time.monotonic() + 2.0
    while not future.done() and time.monotonic() < end_t:
        ex.spin_once(timeout_sec=0.05)
    assert future.result().success

    spin_for(ex, 1.0)                     # let the robot come to a stop
    x_paused = sim.robot.x, sim.robot.y
    spin_for(ex, 1.0)
    assert sim.robot.x == pytest.approx(x_paused[0], abs=1e-3)
    assert sim.robot.y == pytest.approx(x_paused[1], abs=1e-3)
    assert any("PAUSED" in s for s in statuses)
