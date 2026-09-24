# SRU 导航迁移说明：ROS 2 Humble + Odin1 + Go2

## 目标和边界

本包以 `leggedrobotics/sru-robot-deployment` 的 ROS 2 API 为基线，将原本本地 ROS1 Noetic 代码原地升级到 ROS 2 Humble。只支持 Ubuntu 22.04/Python 3.10；不保留 ROS1 兼容层，不修改 `Deployment/odin_ros_driver`，也不实现 Go2 控制桥。

## 上游与本包的差异

| 项目 | 上游 ROS 2 | 本包 |
| --- | --- | --- |
| 机器人/传感器 | B2W、ZED、DLIO | Go2、Odin1 |
| 深度 | `/zed/zed_node/depth/depth_registered` | `/odin1/depth_img_competetion` |
| 里程计 | `/dlio/odom_node/odom` | `/odin1/odometry_highfreq` |
| 输出 | `/path_manager/path_manager_ros/nav_vel` | `/cmd_vel` |
| 代码布局 | 单个大型节点内含模型 | `model.py`、节点、可视化、waypoint 分模块 |
| policy | 上游 B2W ONNX | 保留本地不同权重的 Go2 `nav_policy.onnx` |
| 输出限制 | `[1.5, 1.0, 1.0]` | `[0.6, 0.3, 0.6]`，另有横向抑制与低通 |
| 操作安全 | Joy 逻辑 | `require_joystick=true` 默认 deadman，可显式关闭测试 |
| 并发 | 单线程 spin | 4 线程 executor，depth/odom 独立 callback group，锁保护快照 |
| 参数 | 代码参数为主 | ROS 2 参数 YAML，topic 保持本地接口 |
| waypoint CLI | 无本地 runner | 非阻塞 timer 状态机 runner |

因此不能直接把上游包原样用于 Go2：topic、policy 权重、动作幅值、Odin QoS、twist 帧约定和安全开关都会不匹配。本迁移复用上游 ROS 2 Node/Marker/launch 思路，同时保留本地策略语义。

## 运行数据流

1. Odin1 发布 Reliable + Volatile 的 depth 和 odometry。
2. odom callback 更新姿态、速度和重力向量；`odom_twist_frame=world` 时将速度反旋到机体系。
3. depth callback 用单调时钟限频到 5 Hz，清理无效深度后取得一致的状态快照。
4. 本地 VAE 输出 2560 维 latent，本地 LSTM policy 使用 `obs/h_in/c_in` 推理。
5. 动作经过 Go2 scale、横向抑制、低通和 Joy 比例，发布到 `/cmd_vel`。

推理仍由 depth 驱动；没有新增 depth/odom watchdog。Joy deadman、触发冷却和控制节拍使用 `time.monotonic()`，消息 header 使用 ROS/odom 时间。

## QoS 与并发

Odin1 输入必须使用与发布端相同的 Reliable + Volatile：depth KeepLast(2)，odom KeepLast(50)。Joy 使用 Sensor Data QoS。深度推理和里程计分别位于互斥 callback group，并由 `MultiThreadedExecutor(num_threads=4)` 调度。LSTM 只从串行的 depth callback 调用；其他共享状态经 `RLock` 快照，避免推理期间阻塞高频 odom。

## 参数迁移

ROS1 的 `use_sim` 含义模糊，已替换为：

- `odom_twist_frame: world`：twist 在 world/odom 坐标，节点转换到 body；
- `odom_twist_frame: body`：twist 已在机体坐标，直接使用。

默认 `world` 继承旧代码行为，但必须在真实 Odin1 ROS 2 固件上再次确认。

## 构建与验收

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

验收包括：包及 executable 可发现、本地 ONNX 推理、参数/QoS、合成 odom+goal+depth 后产生 `/cmd_vel`、waypoint 解析与状态行为。静态检查不能替代 Go2/Odin1 实机低速测试。
