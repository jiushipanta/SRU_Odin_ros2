# Jetson Orin NX 部署：Go2 + Odin1 + ROS 2 Humble

## 1. 基础环境

目标环境是 Ubuntu 22.04、ROS 2 Humble、Conda Python 3.10 和 CPU ONNX Runtime。ROS 2 仍由系统 apt 安装，推理与构建 Python 依赖隔离在 `sru_nav_ros2` 环境中。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/sru_ws/src
# 将 Deployment 复制或软链接为 ~/sru_ws/src/sru_nav_go2
cd ~/sru_ws
rosdep install --from-paths src --ignore-src -r -y
cd ~/sru_ws/src/sru_nav_go2
COLCON_WS=~/sru_ws bash scripts/setup_conda_env.sh --build
```

## 2. 启动顺序

1. 使用 `odin_ros_driver` 自带的 ROS 2 构建和 launch，确认深度及高频里程计话题存在。
2. 单独启动 Go2 `/cmd_vel` 控制桥（不属于本次迁移范围）。
3. 启动导航：

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py
```

`launch_sru_nav.sh` 默认自动激活 `sru_nav_ros2`：`COLCON_WS=~/sru_ws bash scripts/launch_sru_nav.sh`。`--no-joy`、`--no-tf`、`--node-only` 可关闭对应组件；`--no-deadman` 仅限架空或仿真测试。

## 3. 上机前检查

```bash
ros2 topic info -v /odin1/depth_img_competetion
ros2 topic info -v /odin1/odometry_highfreq
ros2 topic hz /odin1/depth_img_competetion
ros2 topic hz /odin1/odometry_highfreq
ros2 run tf2_ros tf2_echo base_link odin1_base_link
ros2 topic echo /cmd_vel
```

Odin 输入必须匹配 Reliable + Volatile QoS。默认静态 TF 是 xyz `[0.25, 0, 0.18]`、rpy `[0, 0.349, 0]`，必须按实测安装位姿修改。

## 4. 安全测试

- 首次测试将 Go2 架空，保留 `require_joystick: true`。
- 从 `policy_scale: [0.6, 0.3, 0.6]` 开始，不要直接提高。
- 验证 Joy axis 4 能缩放输出，断开 Joy 15 秒后 `/cmd_vel` 回到零。
- 用近距离、无遮挡目标验证，再逐步扩大范围。

## 5. 必须再次确认的 Odin twist 帧

默认 `odom_twist_frame: world`，节点会把 odometry twist 反旋到机体坐标系。这继承了原本本地代码的假设，但仍需根据当前 Odin1 ROS 2 固件实机确认：

- twist 为 world/odom frame：保持 `world`；
- twist 已为 `child_frame_id` 机体坐标：改成 `body`。

该项未确认前不要进行高速闭环测试。

## 6. Waypoint runner

```bash
ros2 run sru_nav_go2 waypoint_runner --file \
  ~/sru_ws/src/sru_nav_go2/config/waypoints_example.yaml
```

它使用 10 Hz timer 状态机，不会在回调中 sleep；支持到达稳定时间、单点超时、卡滞检测、定时重发和返航。
