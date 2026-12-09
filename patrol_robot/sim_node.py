"""sim_node: a tiny 2D simulator that stands in for a real robot (or Gazebo).

Subscribes:  /cmd_vel   geometry_msgs/Twist     velocity commands
Publishes:   /odom      nav_msgs/Odometry       robot pose and velocity
             /scan      sensor_msgs/LaserScan   simulated 360° lidar
             /world_markers visualization_msgs/MarkerArray  obstacles, for RViz
             TF         odom -> base_link
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from patrol_robot.core import DiffDrive, Lidar, World


def yaw_to_quaternion(yaw):
    """Rotation about z by `yaw` as a quaternion (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SimNode(Node):
    def __init__(self):
        super().__init__("sim_node")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("start_x", 1.2)
        self.declare_parameter("start_y", 1.2)
        self.declare_parameter("start_theta", 0.0)
        self.declare_parameter("cmd_timeout", 0.5)

        self.world = World()
        self.robot = DiffDrive(self.world,
                               self.get_parameter("start_x").value,
                               self.get_parameter("start_y").value,
                               self.get_parameter("start_theta").value)
        self.lidar = Lidar(self.world)
        self.cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.cmd_timeout = self.get_parameter("cmd_timeout").value
        self.dt = 1.0 / self.get_parameter("rate_hz").value

        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 10)
        # "Transient local" = latched: late subscribers (like RViz) still get the markers.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "world_markers", latched)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.publish_world_markers()
        self.create_timer(self.dt, self.step)
        self.get_logger().info("Simulator running")

    def on_cmd(self, msg: Twist):
        self.cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        # Safety watchdog: if the controller stops talking, stop the robot.
        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            v, w = 0.0, 0.0
        else:
            v, w = self.cmd.linear.x, self.cmd.angular.z
        self.robot.step(v, w, self.dt)
        x, y, theta = self.robot.pose
        stamp = now.to_msg()
        q = yaw_to_quaternion(theta)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = self.robot.v
        odom.twist.twist.angular.z = self.robot.w
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y = x, y
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = q
        self.tf_broadcaster.sendTransform(tf)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "base_link"
        scan.angle_min = float(self.lidar.angle_min)
        scan.angle_increment = float(self.lidar.angle_increment)
        scan.angle_max = float(self.lidar.angles[-1])
        scan.range_min = 0.05
        scan.range_max = float(self.lidar.range_max)
        scan.scan_time = self.dt
        scan.ranges = [float(r) for r in self.lidar.scan(x, y, theta)]
        self.scan_pub.publish(scan)

    def publish_world_markers(self):
        arr = MarkerArray()
        for i, (cx, cy, r) in enumerate(self.world.circles):
            m = self._marker(i, Marker.CYLINDER)
            m.pose.position.x, m.pose.position.y = cx, cy
            m.scale.x = m.scale.y = 2 * r
            arr.markers.append(m)
        for j, (x0, y0, x1, y1) in enumerate(self.world.boxes):
            m = self._marker(100 + j, Marker.CUBE)
            m.pose.position.x, m.pose.position.y = (x0 + x1) / 2, (y0 + y1) / 2
            m.scale.x, m.scale.y = x1 - x0, y1 - y0
            arr.markers.append(m)
        self.marker_pub.publish(arr)

    def _marker(self, mid, mtype):
        m = Marker()
        m.header.frame_id = "odom"
        m.ns, m.id, m.type, m.action = "obstacles", mid, mtype, Marker.ADD
        m.pose.position.z = 0.25
        m.pose.orientation.w = 1.0
        m.scale.z = 0.5
        m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.6, 0.6, 1.0
        return m


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
