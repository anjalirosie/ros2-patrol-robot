# ROS 2 Patrol Robot: Lidar Simulation and Reactive Obstacle Avoidance

A ROS 2 (Jazzy) package with two nodes. A lightweight 2D simulator publishes odometry, TF
and a 360° lidar scan. A patrol controller drives a differential-drive robot around a loop
of waypoints and steers around obstacles using only the lidar. It doesn't need a map,
Gazebo or a GPU, and it runs anywhere ROS 2 runs (or in Docker).

![Patrol demo](media/patrol.gif)

*Blue: driving straight at the goal. Orange: the controller found the direct way blocked
and chose the nearest free direction. Red dots are the lidar returns.*

## Architecture

```mermaid
flowchart LR
    S[sim_node<br/>2D world + diff-drive + lidar]
    P[patrol_node<br/>waypoints + obstacle avoidance]
    S -- "/odom (nav_msgs/Odometry)" --> P
    S -- "/scan (sensor_msgs/LaserScan)" --> P
    P -- "/cmd_vel (geometry_msgs/Twist)" --> S
    P -- "/patrol/status (std_msgs/String)" --> U((you / RViz))
    U -- "/patrol/pause (std_srvs/SetBool)" --> P
    S -- "TF odom→base_link, /world_markers" --> U
```

The interfaces are the **standard ROS ones**, so `sim_node` could be swapped for a real
TurtleBot or a Gazebo simulation without changing `patrol_node`.

## What's inside

| Path | What it does |
|---|---|
| `patrol_robot/sim_node.py` | ROS 2 node: integrates `/cmd_vel`, publishes `/odom`, `/scan`, TF and obstacle markers. Has a command-timeout safety stop. |
| `patrol_robot/patrol_node.py` | ROS 2 node: patrol state machine, `/patrol/pause` service, parameters for waypoints and speeds |
| `patrol_robot/core/` | **ROS-free** logic: world geometry, vectorised lidar ray casting, diff-drive model, the avoidance algorithm |
| `launch/patrol.launch.py` | Starts both nodes with `config/patrol.yaml` |
| `test/test_core.py` | 8 unit tests that need no ROS: ray casting, collisions, avoidance, a 2-lap patrol with no collisions |
| `test/test_ros_integration.py` | Spins both real nodes, checks the robot moves, status is published, and the pause service stops it |
| `.github/workflows/ci.yml` | CI: core tests with plain pytest, plus a full `colcon build` and `colcon test` in a `ros:jazzy` container |
| `scripts/render_demo.py` | Renders the GIF from the same core classes the nodes use |

## Run it

**With ROS 2 Jazzy installed (Ubuntu 24.04):**
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/anjalirosie/ros2-patrol-robot.git patrol_robot
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash

ros2 launch patrol_robot patrol.launch.py

# In another terminal:
ros2 topic echo /patrol/status
ros2 service call /patrol/pause std_srvs/srv/SetBool "{data: true}"    # pause
ros2 service call /patrol/pause std_srvs/srv/SetBool "{data: false}"   # resume
rviz2   # Fixed Frame: odom. Add LaserScan (/scan), MarkerArray (/world_markers), Odometry (/odom)

colcon test && colcon test-result --verbose
```

**With Docker (any OS):**
```bash
docker build -t patrol_robot .
docker run --rm -it patrol_robot
```

**Without ROS (core tests and GIF only):**
```bash
pip install numpy pytest matplotlib imageio
python -m pytest test          # the ROS integration test is skipped automatically
python scripts/render_demo.py
```

I verified it on ROS 2 Jazzy: `colcon build` succeeds, all 9 tests pass, and
`ros2 launch` brings up both nodes with the robot patrolling.

## Design choices

- **Core logic separated from ROS.** The nodes only convert messages to plain Python
  values and back. The algorithms live in `core/` and are unit-tested without ROS, which
  makes them fast to test, easy to reuse, and the GIF is guaranteed to show the same
  behaviour as the nodes. It's the same pattern as a ROS "driver plus library" split.
- **Standard message types**, not custom ones, so the package works with existing tools
  (RViz, `ros2 topic`, Nav2-style robots).
- **Reactive avoidance (a simplified Vector Field Histogram).** Beams closer than a
  look-ahead distance are blocked and widened by the robot's angular size at that
  range. The controller then steers toward the free direction closest to the goal. It
  needs no map and costs O(beams²) per tick (180 beams, under 1 ms).
- **Speed scaling.** `v = v_max · cos(heading error) · (distance to front obstacle factor)`.
  The robot slows for sharp turns and stops if something is within 30 cm ahead.
- **Safety watchdog in the simulator.** If `/cmd_vel` stops arriving for 0.5 s, the robot
  stops. Real robot drivers do this so a crashed controller can't leave the robot driving.
- **Latched markers.** `/world_markers` uses `TRANSIENT_LOCAL` durability, so RViz gets the
  obstacles even if it starts after the simulator.
- **Flat waypoint parameter.** ROS 2 parameters can't be lists of lists, so waypoints are
  `[x1, y1, x2, y2, ...]` and validated at start-up.

## Limitations and next steps

- Odometry is perfect (it's the simulator's ground truth). Next step: add noise and fuse it
  with the lidar using the particle filter from my
  [localization project](https://github.com/anjalirosie/robot-localization).
- Purely reactive avoidance can get stuck in U-shaped traps. A global planner (my
  [A\* project](https://github.com/anjalirosie/path-planning)) plus this local controller is the classic fix, and it's
  exactly how Nav2 is structured.
- Port `patrol_node` to C++ (`rclcpp`) and add a URDF so the robot shows up in RViz.
- Try it on Gazebo with a TurtleBot 4 model.

## License

MIT
