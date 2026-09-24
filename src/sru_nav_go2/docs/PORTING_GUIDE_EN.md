# SRU migration notes: ROS 2 Humble, Odin1, and Go2

This package upgrades the local ROS 1 deployment in place, using the current `leggedrobotics/sru-robot-deployment` ROS 2 implementation as its API baseline. It supports Ubuntu 22.04, ROS 2 Humble, and Python 3.10 only. It does not modify `odin_ros_driver` and does not include a Go2 command bridge.

## Why upstream is not drop-in

Upstream targets B2W with ZED/DLIO topics, publishes a different velocity topic, embeds model code in one large node, uses a different `nav_policy.onnx`, and applies B2W output scaling. This package retains the local Odin topic contract, local Go2 policy, `[0.6, 0.3, 0.6]` scale, lateral damping, low-pass filtering, joystick deadman, and waypoint runner.

The ROS 2 layer follows upstream's `rclpy`, Marker, and launch patterns but adds:

- parameterized local topics and installed model discovery;
- Reliable + Volatile Odin QoS (depth 2, odometry 50);
- separate depth and odometry callback groups under a four-thread executor;
- locked state snapshots so inference does not block high-rate odometry;
- monotonic control/deadman/cooldown timing;
- a non-blocking timer-driven waypoint runner;
- explicit `odom_twist_frame: world|body` instead of ambiguous `use_sim`.

## Runtime pipeline

Odin depth triggers inference at 5 Hz. The VAE emits a 2560-element latent. The local recurrent policy consumes that latent plus velocity, projected gravity, previous action, target encoding, and its 512-element LSTM state. Output is scaled and filtered before publishing `/cmd_vel`.

`require_joystick=true` is the hardware default. Without fresh Joy input, policy motion is clamped to zero after 15 seconds. Disable it only for controlled headless tests.

## Critical hardware check

The default `odom_twist_frame: world` preserves the old local assumption and rotates odometry twist into the body frame. Confirm the actual convention used by the deployed Odin1 ROS 2 firmware before real speed testing. Select `body` if twist is already expressed in `child_frame_id`.

## Build and acceptance

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
COLCON_WS=<workspace> bash scripts/setup_conda_env.sh --build
source <miniforge>/etc/profile.d/conda.sh
conda activate sru_nav_ros2
source /opt/ros/humble/setup.bash
source <workspace>/install/setup.bash
python -m colcon test --packages-select sru_nav_go2
python -m colcon test-result --verbose
bash scripts/verify_port.sh
```

Acceptance covers package/executable discovery, local ONNX inference, parameters and QoS, synthetic odometry/goal/depth command generation, waypoint parsing/state behavior, and documentation. Closed-loop Go2/Odin1 hardware validation remains required.
