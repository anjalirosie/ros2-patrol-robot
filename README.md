# ros2-patrol-robot

Imagine a security robot doing laps around a building. It has a list of spots to visit, and if something's in the way it goes around it instead of crashing. That's what this is, in a simple simulated room.

**Technical side:** A ROS 2 (Jazzy) package with two nodes:

- `sim_node`: a small 2D simulator. It takes `/cmd_vel` and publishes `/odom`, TF (`odom -> base_link`), a 360° `/scan` from a simulated lidar, and obstacle markers for RViz.
- `patrol_node`: drives through a loop of waypoints and steers around obstacles using the lidar. It publishes `/patrol/status` and has a `/patrol/pause` service (`std_srvs/SetBool`).

![patrol](media/patrol.gif)

Blue means it's heading straight for the goal. Orange means the direct way was blocked so it picked the closest free direction.

```
sim_node --/odom, /scan--> patrol_node
sim_node <--/cmd_vel------ patrol_node
```

## How the obstacle avoidance works

Every lidar beam closer than 1 m counts as blocked, and I widen each blocked beam by how much angle the robot's body would take up at that distance. Then I pick the free direction closest to the goal and steer toward it. The robot slows down when turning or when something is close in front. It's basically a simplified VFH (vector field histogram).

## Running it

With ROS 2 Jazzy:
```
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/anjalirosie/ros2-patrol-robot.git patrol_robot
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch patrol_robot patrol.launch.py

# in another terminal
ros2 topic echo /patrol/status
ros2 service call /patrol/pause std_srvs/srv/SetBool "{data: true}"
```

With Docker: `docker build -t patrol_robot . && docker run --rm -it patrol_robot`

Without ROS (only the core tests and the GIF): `pip install numpy pytest matplotlib imageio`, then `python -m pytest test` and `python scripts/render_demo.py`.

## Structure

I kept the actual logic (`patrol_robot/core/`) separate from ROS, so it can be tested with plain pytest. The nodes just convert messages. `test/test_ros_integration.py` starts both real nodes and checks that the robot moves and that pause works. CI runs everything in a `ros:jazzy` container.

## Limitations / next steps

- Odometry is perfect right now (it's the simulator's ground truth). I'd like to add noise and use my [particle filter](https://github.com/anjalirosie/robot-localization).
- Purely reactive avoidance can get stuck in U-shaped dead ends. Adding a global planner (like my [A*](https://github.com/anjalirosie/path-planning)) would fix that.
- Rewrite `patrol_node` in C++ and add a URDF.
