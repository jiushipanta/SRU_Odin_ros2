# unitree_control ROS 2 Humble 部署说明

本包已从 ROS1/catkin 迁移到 ROS2 Humble/ament_cmake，底层仍直接使用 Unitree 官方 `unitree_sdk2` C++ API。

## 运行接口

- 订阅：`/cmd_vel`，类型 `geometry_msgs/msg/Twist`
- 服务：`/unitree/classic_walk_mode`，类型 `std_srvs/srv/SetBool`
- 节点：`unitree_cmd_vel_controller`

启动时仍保持原有行为：`StandUp`、`BalanceStand`、`FreeWalk`，并关闭 `FreeAvoid`。退出时执行 `StopMove` 和 `StandDown`。

## 1. 安装 ROS 2 依赖

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y \
  build-essential cmake git \
  ros-humble-rclcpp \
  ros-humble-geometry-msgs \
  ros-humble-std-srvs \
  python3-colcon-common-extensions
```

## 2. 安装 Unitree SDK2

使用官方仓库：

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2
sudo apt install -y libyaml-cpp-dev libeigen3-dev libboost-all-dev libfmt-dev
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
make -j$(nproc)
sudo make install
```

每次构建本包前，确保 SDK2 的 CMake 配置可以被找到：

```bash
export CMAKE_PREFIX_PATH=/opt/unitree_robotics:$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH
```

## 3. 构建本包

建议使用独立 ROS2 工作空间。不要在同一个工作空间中混用 catkin 和 ament 构建产物。

```bash
mkdir -p ~/ros2_ws/src
cp -a ros_ws/src/unitree_control ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select unitree_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

如果 SDK2 安装在非标准目录，使用：

```bash
colcon build --packages-select unitree_control \
  --cmake-args \
    -DCMAKE_PREFIX_PATH=/opt/unitree_robotics
```

## 4. 启动

确认控制电脑与 Go2 处于正确网络，并将 `eth0` 替换为实际网卡名：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH
ros2 launch unitree_control unitree_control.launch.xml \
  network_interface:=eth0
```

## 5. 无实机接口检查

本次迁移未连接 Go2 实机，因此不要在真实机器人附近直接启动节点。可以先检查接口：

```bash
ros2 node list
ros2 topic info /cmd_vel
ros2 service list | grep classic_walk_mode
ros2 interface show geometry_msgs/msg/Twist
ros2 interface show std_srvs/srv/SetBool
```

不要执行真实运动指令，除非已确认网络接口和机器人状态。

## 6. 注意事项

- 本包不再使用 ROS1 `roscpp`、`catkin` 或 `roslaunch`。
- 其他 Odin 项目包仍是 ROS1，不能直接由 ROS2 launch 启动。
- 当前控制器没有新增速度 watchdog，行为保持与原始代码一致。
- SDK2 使用 DDS；如果节点能够启动但无法连接 Go2，需要检查网卡、DDS 配置和 Unitree SDK2 版本。
