# Running sru_nav with Odin and Unitree Go2/Go2W

[简体中文](README_zh.md)

This guide covers starting the Odin ROS Driver, `sru_nav`, and `unitree_control` in the `/home/unitree/sru_ws` workspace, sending navigation goals, and checking velocity commands.

## 1. ROS topic flow

```text
Odin ROS Driver
  ├── /odin1/odometry_highfreq       nav_msgs/msg/Odometry
  └── /odin1/depth_img_competetion   sensor_msgs/msg/Image
                  ↓
            sru_nav_node
                  ↑
  /goal_pose                         geometry_msgs/msg/PoseStamped
                  ↓
  /cmd_vel                           geometry_msgs/msg/Twist
                  ↓
       unitree_cmd_vel_controller
                  ↓
              Unitree Go2/Go2W
```

`sru_nav` publishes velocity commands on `/cmd_vel`. The topic name `/vel_cmd` is incorrect for this setup.

## 2. Set up four terminals

The terminal numbers identify each process. Follow the [startup sequence](#5-recommended-startup-sequence) to launch them in order.

### Terminal 1 — Start the Odin ROS Driver

```bash
source /opt/ros/humble/setup.bash
source /home/unitree/sru_ws/install/setup.bash

ros2 launch odin_ros_driver odin1_ros2.launch.py
```

This launches the following processes.

- `host_sdk_sample`
- `pcd2depth_ros2_node`
- `cloud_reprojection_ros2_node`
- `image_overlay_node`
- `rviz2`

In a headless SSH session, `rviz2` may report an error if no X11 display is available. The Odin driver, odometry, and depth image nodes usually continue to work.

List the Odin topics.

```bash
ros2 topic list | grep odin1
```

Check their message types.

```bash
ros2 topic type /odin1/odometry_highfreq
ros2 topic type /odin1/depth_img_competetion
```

Expected output

```text
nav_msgs/msg/Odometry
sensor_msgs/msg/Image
```

### Terminal 2 — Start sru_nav

Load ROS, the workspace, and the Conda environment.

```bash
source /opt/ros/humble/setup.bash
source /home/unitree/sru_ws/install/setup.bash
source /home/unitree/miniconda3/etc/profile.d/conda.sh

conda activate sru_nav_ros2
export PYTHONNOUSERSITE=1
```

#### Joystick required (recommended)

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:=true \
  require_joystick:=true
```

Until you enable motion with the joystick, `sru_nav` outputs zero velocity even after it receives a goal.

#### Test mode without a joystick

> **Warning** — This mode allows nonzero velocity commands without joystick input. Use it only when the area around the robot is clear and you have taken precautions against unintended motion.

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:=false \
  require_joystick:=false
```

You can also run the navigation node directly in test mode.

```bash
ros2 run sru_nav_go2 sru_nav_node \
  --ros-args -p require_joystick:=false
```

### Terminal 3 — Start unitree_control

> **Warning** — The controller calls `StandUp()` and `BalanceStand()` on startup. Before launching it, clear people and obstacles from the area and give the robot enough room to move.

Load ROS and the workspace, then set the library path for the Unitree SDK.

```bash
cd /home/unitree/sru_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

unset RMW_IMPLEMENTATION
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH
```

Identify the network interface connected to the robot.

```bash
ip -br addr
```

On the reference host, the interface is `enP8p1s0`. Replace it with the interface shown by `ip -br addr` on your host if it differs.

```bash
ros2 launch unitree_control unitree_control.launch.xml \
  network_interface:=enP8p1s0
```

Once the robot is standing and the controller is still running, run these checks in another terminal.

```bash
ros2 node list
ros2 topic info /cmd_vel -v
ros2 service list | grep classic_walk_mode
```

The node list should include the following entry.

```text
/unitree_cmd_vel_controller
```

These errors affect optional features and may appear even when the controller starts successfully.

```text
Failed to switch to AI Walk mode: 3203
Failed to disable obstacle avoidance: 3203
```

If the node stays running and the robot behaves normally, continue checking the navigation system. **Do not manually publish nonzero velocity commands to `/cmd_vel` to test the controller.**

#### Controller shutdown

When you press `Ctrl+C`, the controller performs the following steps.

1. Call `StopMove()` to stop motion.
2. Call `StandDown()` up to three times to lower the robot normally.
3. If the Go2W high-level motion service keeps rejecting `StandDown()`, call `Damp()` to enter damping mode.
4. Wait three seconds for the robot to settle before exiting.

Tests on the reference Go2W and SDK setup produced these results.

- `StopMove()` returned `0` and stopped the robot.
- `StandDown()` returned `-1` on all three attempts. The robot remained standing.
- `Damp()` returned `0`. The robot lowered quickly, without a smooth descent.

Example shutdown log

```text
[unitree_control] StopMove result: 0
[unitree_control] StandDown attempt 1/3 result: -1
[unitree_control] StandDown attempt 2/3 result: -1
[unitree_control] StandDown attempt 3/3 result: -1
[unitree_control] StandDown failed after 3 attempts; falling back to damping mode.
[unitree_control] Damp fallback result: 0
[unitree_control] Waiting for the robot to settle in damping mode...
[unitree_control] Safe shutdown completed using damping fallback.
```

> **Warning** — The `Damp()` fallback releases torque and can cause the body to drop quickly after you press `Ctrl+C`. It does not provide a controlled descent. Before testing, place the robot on level ground away from steps and slopes, clear the area, keep people away, and remove fragile equipment from the robot.

### Terminal 4 — Send a navigation goal

Publish a goal on this topic.

```text
/goal_pose
```

Use the following message type.

```text
geometry_msgs/msg/PoseStamped
```

Specify the goal in the `odom` frame used by Odin odometry.

To send the goal `(2.0, 0.0, 0.0)`, run the following commands.

```bash
source /opt/ros/humble/setup.bash

ros2 topic pub --once /goal_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

To send the goal `(1.0, -0.5, 0.0)`, use this example.

```bash
ros2 topic pub --once /goal_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 1.0, y: -0.5, z: 0.0}, orientation: {w: 1.0}}}"
```

- Set `frame_id` to `odom`.
- For the identity quaternion, set `orientation.w` to `1.0` and leave the other components at zero.
- Positions are absolute coordinates in Odin’s odometry frame.

## 3. Check velocity commands

Stream velocity commands.

```bash
ros2 topic echo /cmd_vel
```

Read a single command.

```bash
ros2 topic echo /cmd_vel --once
```

Check the message type.

```bash
ros2 topic type /cmd_vel
```

Expected output

```text
geometry_msgs/msg/Twist
```

List publishers and subscribers.

```bash
ros2 topic info /cmd_vel -v
```

## 4. Check sensor data

Measure the odometry publishing rate.

```bash
ros2 topic hz /odin1/odometry_highfreq
```

Measure the depth image publishing rate.

```bash
ros2 topic hz /odin1/depth_img_competetion
```

List running nodes.

```bash
ros2 node list
```

## 5. Recommended startup sequence

1. Start the Odin ROS Driver in Terminal 1.
2. Wait for `Device ready and streams activated`.
3. Start `unitree_control` in Terminal 3. Confirm that the robot stands up and the node stays running.
4. Start `sru_nav` in Terminal 2.
5. Wait for `Navigation policy ready`.
6. Publish a goal on `/goal_pose` in Terminal 4.
7. Monitor `/cmd_vel` in Terminal 4 or another terminal.

## 6. Shutdown sequence

Stop the velocity publisher first, then the robot controller, and finally the sensor driver.

```text
Terminal 2: Ctrl+C    # Stop sru_nav so it stops generating velocity commands
Terminal 3: Ctrl+C    # Stop motion and lower the robot (Damp fallback possible)
Terminal 1: Ctrl+C    # Stop the Odin ROS Driver
```

When using `require_joystick=false`, stop `sru_nav` and verify that velocity commands have stopped before shutting down `unitree_control`.
