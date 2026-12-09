"""patrol_node: drives the robot around a list of waypoints, avoiding obstacles.

Subscribes:  /odom   nav_msgs/Odometry      where am I?
             /scan   sensor_msgs/LaserScan  what's around me?
Publishes:   /cmd_vel        geometry_msgs/Twist   velocity command
             /patrol/status  std_msgs/String       e.g. "DRIVING to waypoint 2 (lap 1)"
Services:    /patrol/pause   std_srvs/SetBool      data=true pauses, false resumes
Parameters:  waypoints (flat list [x1, y1, x2, y2, ...]), max_v, look_ahead, rate_hz, ...
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

from patrol_robot.core import PatrolController, PatrolParams


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PatrolNode(Node):
    def __init__(self):
        super().__init__("patrol_node")
        defaults = PatrolParams()
        # ROS 2 parameters can't be nested lists, so waypoints are a flat list.
        self.declare_parameter("waypoints", [c for wp in defaults.waypoints for c in wp])
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("max_v", defaults.max_v)
        self.declare_parameter("look_ahead", defaults.look_ahead)
        self.declare_parameter("goal_tolerance", defaults.goal_tolerance)

        flat = list(self.get_parameter("waypoints").value)
        if len(flat) < 2 or len(flat) % 2:
            raise ValueError("waypoints must be a flat list [x1, y1, x2, y2, ...]")
        params = PatrolParams(
            waypoints=[(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)],
            max_v=self.get_parameter("max_v").value,
            look_ahead=self.get_parameter("look_ahead").value,
            goal_tolerance=self.get_parameter("goal_tolerance").value)
        self.controller = PatrolController(params)
        self.pose = None
        self.scan = None
        self.last_status = ""

        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, 10)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "patrol/status", 10)
        self.create_service(SetBool, "patrol/pause", self.on_pause)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick)
        self.get_logger().info(f"Patrolling {len(params.waypoints)} waypoints")

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, quaternion_to_yaw(p.orientation))

    def on_scan(self, msg: LaserScan):
        ranges = [r if math.isfinite(r) else msg.range_max for r in msg.ranges]
        angles = [msg.angle_min + i * msg.angle_increment for i in range(len(ranges))]
        self.scan = (ranges, angles)

    def on_pause(self, request: SetBool.Request, response: SetBool.Response):
        self.controller.set_paused(request.data)
        response.success = True
        response.message = "paused" if request.data else "resumed"
        self.get_logger().info(response.message)
        return response

    def tick(self):
        if self.pose is None or self.scan is None:
            return  # wait until we've heard from the robot
        v, w = self.controller.update(self.pose, *self.scan)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)

        c = self.controller
        status = f"{c.state} to waypoint {c.index} (lap {c.laps})"
        if status != self.last_status:
            self.status_pub.publish(String(data=status))
            self.get_logger().info(status)
            self.last_status = status


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())  # stop the robot on exit
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
