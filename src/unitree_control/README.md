# unitree_control

ROS 2 Humble 下的 Unitree Go2/Go2W 速度控制节点。

节点名称：`/unitree_cmd_vel_controller`

主要接口：

- 订阅 `/cmd_vel`（`geometry_msgs/msg/Twist`）
- 服务 `/unitree/classic_walk_mode`（`std_srvs/srv/SetBool`）

## 安全提示

启动节点会立即执行以下动作：

1. `StandUp()`
2. `BalanceStand()`
3. 尝试切换到 `FreeWalk()`
4. 尝试关闭避障 `FreeAvoid(false)`

启动前必须确保机器人周围没有人员、障碍物或可能被碰撞的设备。未经确认不要向 `/cmd_vel` 发布速度消息。

按 `Ctrl+C` 退出时，节点会依次调用：

1. `StopMove()`
2. `StandDown()`

`StandDown()` 会让机器人趴下，但不会进入完全泄力的 `Damp()` 模式。

## 环境要求

- Ubuntu / ROS 2 Humble
- Unitree SDK2 已安装到 `/opt/unitree_robotics`
- 工作空间：`~/sru_ws`
- 控制电脑与机器人位于同一网络

先确认实际连接机器人的网卡：

```bash
ip -br addr
```

本机当前使用的网卡是：

```text
enP8p1s0    192.168.123.18/24
```

不要直接照搬 `eth0`；网卡名称必须以当前机器的实际输出为准。

## 构建

```bash
cd ~/sru_ws
source /opt/ros/humble/setup.bash

export CMAKE_PREFIX_PATH=/opt/unitree_robotics:$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH

colcon build --packages-select unitree_control \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

构建成功时应看到：

```text
Finished <<< unitree_control
Summary: 1 package finished
```

## 启动

每次打开新终端后执行：

```bash
cd ~/sru_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

unset RMW_IMPLEMENTATION
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH

ros2 launch unitree_control unitree_control.launch.xml \
  network_interface:=enP8p1s0
```

如果使用其他网卡，请替换 `enP8p1s0`。

节点成功启动后进程应持续运行，机器人会执行站立流程。下面两条可选功能如果返回错误码，节点仍可能正常运行：

```text
Failed to switch to AI Walk mode: 3203
Failed to disable obstacle avoidance: 3203
```

此时不要仅根据这两条日志判断节点启动失败，应同时确认节点是否仍在运行以及机器人状态是否符合预期。

## 检查 ROS 接口

另开一个终端：

```bash
source /opt/ros/humble/setup.bash
source ~/sru_ws/install/setup.bash

ros2 node list
ros2 topic info /cmd_vel
ros2 service list | grep classic_walk_mode
```

预期节点列表中包含：

```text
/unitree_cmd_vel_controller
```

不要在未确认机器人周围安全时执行 `ros2 topic pub /cmd_vel ...`。

## 停止节点

在启动终端按：

```text
Ctrl+C
```

正常日志包括：

```text
Initiating safe shutdown...
Safety procedures completed.
```

关闭 ROS context 时偶尔会出现：

```text
Failed to publish log message to rosout: publisher's context is invalid
```

这是退出过程中的日志发布警告，不代表 `StopMove()` 或 `StandDown()` 没有被调用。

## 常见问题

### `network interface does not exist`

传入的网卡名称不存在。执行：

```bash
ip -br addr
```

然后将 `network_interface` 改为连接机器人的实际网卡。

### `librmw_cyclonedds_cpp.so: cannot open shared object file`

当前机器没有安装 ROS 2 Cyclone DDS RMW。此节点不要求强制使用该 RMW，启动前执行：

```bash
unset RMW_IMPLEMENTATION
```

### `exit code -11`

`-11` 表示段错误。当前实现要求先初始化 `ChannelFactory`，再构造 `SportClient`。不要把 `SportClient` 改回在构造函数主体执行前自动构造的值成员，否则可能再次触发该问题。

### 找不到 Unitree SDK 动态库

确认：

```bash
export LD_LIBRARY_PATH=/opt/unitree_robotics/lib:$LD_LIBRARY_PATH
ldd ~/sru_ws/install/unitree_control/lib/unitree_control/unitree_vel_controller
```

输出中不应出现 `not found`。
