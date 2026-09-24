# sru_nav_go2

ROS 2 Humble deployment of the SRU navigation policy for Unitree Go2 + Odin1. It keeps the local Go2 policy, scale, joystick safety behavior and topic contract while using the upstream ROS 2 controller as the API baseline.

## Supported platform

- Ubuntu 22.04, ROS 2 Humble, Python 3.10
- Jetson Orin NX or x86_64
- CPU ONNX Runtime
- Conda environment `sru_nav_ros2` with Python 3.10; ROS remains installed system-wide

The Go2 `/cmd_vel` control bridge is intentionally outside this package. Start it separately.

## Interfaces

| Topic | Type | Direction | QoS |
| --- | --- | --- | --- |
| `/odin1/depth_img_competetion` | `sensor_msgs/msg/Image` | input | Reliable, Volatile, depth 2 |
| `/odin1/odometry_highfreq` | `nav_msgs/msg/Odometry` | input | Reliable, Volatile, depth 50 |
| `/joy` | `sensor_msgs/msg/Joy` | input | Sensor Data QoS |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | input/output | Reliable, Volatile |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | output | Reliable, Volatile |

Private debug topics are `~/base_vel` and `~/vis/*`.

## Install and build

Install ROS dependencies with `rosdep`, then create and build through the isolated Conda environment:

```bash
cd <workspace>
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
cd src/sru_nav_go2
COLCON_WS=<workspace> bash scripts/setup_conda_env.sh --build
```

The script creates `sru_nav_ros2` with Python 3.10, installs the pinned runtime dependencies and Conda's colcon, validates ROS imports and both ONNX files, then builds with the Conda interpreter. `setup_runtime.sh` remains available as a non-Conda fallback. Never use `sudo pip`.

## Run

Start the Odin1 ROS 2 driver separately, then:

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py
```

The launch starts `joy_node`, publishes the static transform `base_link -> odin1_base_link`, and starts `sru_nav_node`. Default transform: xyz `[0.25, 0.0, 0.18]`, rpy `[0.0, 0.349, 0.0]`.

For a headless test only:

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:=false require_joystick:=false
```

`require_joystick:=true` is the safe default. With it enabled, policy motion starts only after Joy input and is stopped after 15 seconds without a Joy message.

Send a goal:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

Run waypoints without blocking ROS callbacks:

```bash
ros2 run sru_nav_go2 waypoint_runner --file \
  "$(ros2 pkg prefix --share sru_nav_go2)/config/waypoints_example.yaml"
```

The runner preserves YAML/CLI input, settle time, per-goal timeout, stuck detection, periodic republish, and optional return-home behavior.

## Important parameters

Edit `config/sru_nav.yaml`:

- `policy_scale: [0.6, 0.3, 0.6]`: local Go2 conservative scale.
- `control_frequency: 5.0`: training-aligned inference rate.
- `odom_twist_frame: world|body`: rotate world-frame twist into the robot frame, or pass body-frame twist through.
- `require_joystick: true`: hardware default; disable only for controlled tests.
- empty model paths resolve to the package's `models/` directory.

**Hardware confirmation still required:** the current default is `odom_twist_frame: world`, matching the existing deployment assumption. Confirm the actual Odin1 ROS 2 firmware twist convention before speed testing. A wrong setting rotates velocity twice or not at all.

## Verification

```bash
bash scripts/verify_port.sh
colcon test --packages-select sru_nav_go2
colcon test-result --verbose
```

The included local `nav_policy.onnx` intentionally differs from upstream and must not be replaced by the upstream B2W policy. Real Go2/Odin1 closed-loop hardware behavior remains to be validated on jack stands at low speed.
