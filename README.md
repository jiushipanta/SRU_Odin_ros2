# sru_nav 启动与使用说明

本文档适用于 `/home/unitree/sru_ws` 工作空间，说明 Odin ROS Driver、sru_nav、unitree_control 的启动顺序、目标位置发送方式和速度输出检查方法。

## 1. ROS topic 数据链路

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

注意：当前 sru_nav 的速度输出 topic 是 `/cmd_vel`，不是 `/vel_cmd`。

## 2. 推荐使用 4 个 Terminal

### Terminal 1：启动 Odin ROS Driver

```bash
source /opt/ros/humble/setup.bash
source /home/unitree/sru_ws/install/setup.bash

ros2 launch odin_ros_driver odin1_ros2.launch.py
```

该命令会启动：

- `host_sdk_sample`
- `pcd2depth_ros2_node`
- `cloud_reprojection_ros2_node`
- `image_overlay_node`
- `rviz2`

无图形界面的 SSH 环境中，`rviz2` 可能因为没有 X11 display 报错；这通常不影响 Odin 驱动、里程计和深度图节点。

检查 Odin topic：

```bash
ros2 topic list | grep odin1
```

检查 topic 类型：

```bash
ros2 topic type /odin1/odometry_highfreq
ros2 topic type /odin1/depth_img_competetion
```

预期结果：

```text
nav_msgs/msg/Odometry
sensor_msgs/msg/Image
```

### Terminal 2：启动 sru_nav

先加载 ROS、工作空间和 Conda 环境：

```bash
source /opt/ros/humble/setup.bash
source /home/unitree/sru_ws/install/setup.bash
source /home/unitree/miniconda3/etc/profile.d/conda.sh

conda activate sru_nav_ros2
export PYTHONNOUSERSITE=1
```

#### 安全模式：需要 joystick 解锁

正常使用推荐此模式：

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:=true \
  require_joystick:=true
```

此时即使收到目标，未通过 joystick 解锁时也会输出零速度。

#### 测试模式：不需要 joystick

仅在机器人周围安全、底盘不会误动作时使用：

```bash
ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:=false \
  require_joystick:=false
```

该模式允许 sru_nav 输出非零速度指令。

也可以直接启动导航节点：

```bash
ros2 run sru_nav_go2 sru_nav_node \
  --ros-args -p require_joystick:=false
```

### Terminal 3：启动 unitree_control

> 安全提示：启动该节点会让机器人执行 `StandUp()` 和 `BalanceStand()`。启动前必须确认机器人周围无人、无障碍物，并且底盘有足够活动空间。

先加载 ROS、工作空间和 Unitree SDK 动态库：

```bash
cd /home/unitree/sru_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

unset RMW_IMPLEMENTATION
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH
```

确认连接机器人的网卡名称：

```bash
ip -br addr
```

当前主机连接机器人使用 `enP8p1s0`，启动命令为：

```bash
ros2 launch unitree_control unitree_control.launch.xml \
  network_interface:=enP8p1s0
```

如果网卡名称不同，应使用 `ip -br addr` 显示的实际网卡替换 `enP8p1s0`。

节点保持运行且机器人成功站立后，可在另一终端检查：

```bash
ros2 node list
ros2 topic info /cmd_vel -v
ros2 service list | grep classic_walk_mode
```

预期节点列表包含：

```text
/unitree_cmd_vel_controller
```

以下可选功能错误不一定表示控制器启动失败：

```text
Failed to switch to AI Walk mode: 3203
Failed to disable obstacle avoidance: 3203
```

如果节点仍在运行且机器人状态正常，可以继续检查导航链路。不要为了测试控制器而手动向 `/cmd_vel` 发布非零速度。

按 `Ctrl+C` 停止时，控制器会：

1. 调用 `StopMove()` 停止移动。
2. 最多调用三次 `StandDown()`，尝试正常趴下。
3. 如果 Go2W 的高层运动服务持续拒绝 `StandDown()`，调用 `Damp()` 进入阻尼模式作为回退。
4. 等待 3 秒，让机器人姿态稳定后再退出。

当前 Go2W/SDK 环境的实测结果如下：

- `StopMove()` 返回 `0`，能够正常停止运动。
- `StandDown()` 连续三次返回 `-1`，机器人不会通过该接口正常趴下。
- 回退调用 `Damp()` 返回 `0`，机器人能够趴下，但下降速度较快，不是平滑的趴下轨迹。

典型退出日志：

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

> **安全警告：** `Damp()` 是阻尼/泄力回退，不是受控的平滑趴下动作。按 `Ctrl+C` 后机身会较快降低。测试前必须保证地面平整、清空机器人周围区域、让人员远离，并避免机器人携带易损设备或处于台阶、斜坡等危险位置。

### Terminal 4：发送目标位置

目标 topic：

```text
/goal_pose
```

消息类型：

```text
geometry_msgs/msg/PoseStamped
```

目标坐标使用 `odom` 坐标系。

发送目标 `(2.0, 0.0, 0.0)`：

```bash
source /opt/ros/humble/setup.bash

ros2 topic pub --once /goal_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

发送目标 `(1.0, -0.5, 0.0)`：

```bash
ros2 topic pub --once /goal_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 1.0, y: -0.5, z: 0.0}, orientation: {w: 1.0}}}"
```

注意：

- `frame_id` 应为 `odom`
- 四元数至少需要设置 `orientation.w: 1.0`
- 目标位置是 Odin odometry 使用的世界/odom 坐标

## 3. 查看速度输出

查看连续速度指令：

```bash
ros2 topic echo /cmd_vel
```

只查看一条：

```bash
ros2 topic echo /cmd_vel --once
```

检查消息类型：

```bash
ros2 topic type /cmd_vel
```

预期结果：

```text
geometry_msgs/msg/Twist
```

检查发布者和订阅者：

```bash
ros2 topic info /cmd_vel -v
```

## 4. 检查传感器数据

检查里程计频率：

```bash
ros2 topic hz /odin1/odometry_highfreq
```

检查深度图频率：

```bash
ros2 topic hz /odin1/depth_img_competetion
```

查看运行节点：

```bash
ros2 node list
```

## 5. 推荐启动顺序

1. Terminal 1 启动 Odin ROS Driver
2. 等待出现 `Device ready and streams activated`
3. Terminal 3 启动 `unitree_control`，确认机器人成功站立且节点持续运行
4. Terminal 2 启动 sru_nav
5. 确认出现 `Navigation policy ready`
6. Terminal 4 发布 `/goal_pose`
7. 在 Terminal 4 或额外窗口观察 `/cmd_vel`

## 6. 停止顺序

优先停止速度发布者，再停止机器人控制器，最后停止传感器驱动：

```text
Terminal 2: Ctrl+C    # 停止 sru_nav，停止产生新的速度指令
Terminal 3: Ctrl+C    # StopMove 后 StandDown，让机器人趴下
Terminal 1: Ctrl+C    # 停止 Odin Driver
```

使用 `require_joystick=false` 时，应先停止 sru_nav，确认不再产生速度指令，再停止 `unitree_control`。
