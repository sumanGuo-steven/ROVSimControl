# Mini ROV（ROS 2 Jazzy）仿真与控制链路

本仓库是一个面向“Mini ROV 控制链路验证/调参”的 ROS 2（Jazzy）工作区源码集合：

- `sim_bridge`：轻量物理积分器（推力/扭矩 → 速度/位姿），发布仿真 DVL/IMU，并提供真值位姿 `/sim_ground_truth`。
- `control_node`：闭环控制器（死推算 + 状态机 + 4 组 PID），通过 service 下发目标点/切换模式。
- 可视化两种方式：
  - **推荐**：`pygame_visualizer` 订阅 `/sim_ground_truth` 显示真值轨迹，可直观看到侧滑/漂移。
  - 兼容：turtlesim（会丢掉侧向速度 `vy`，无法表现侧滑）。
- 另外还包含一条“上位机 GUI + 串口驱动”链路，以及一个独立的 PID 定深仿真小包。

> 深入理解整条链路的设计/痛点/参数建议：见 [control_node/PIPELINE_OVERVIEW.md](control_node/PIPELINE_OVERVIEW.md)
> 
> 手把手运行/调参/排错：见 [control_node/USAGE_TUTORIAL.md](control_node/USAGE_TUTORIAL.md)

---

## 1. 包与可执行节点速查

| ROS 包 | 作用 | `ros2 run` 可执行 | 说明 |
|---|---|---|---|
| `custom_msgs` | 自定义消息/服务 | — | `ThrustTorque`、`DvlData`、`ImuData`、`SetTarget.srv` |
| `sim_bridge` | 物理仿真 + 可视化/适配 | `sim_bridge_node` | 接收 `/sim_thrust`，发布 `/sim_dvl`、`/sim_imu`、`/sim_ground_truth` |
|  |  | `pygame_visualizer` | Pygame 真值可视化（订阅 `/sim_ground_truth`） |
|  |  | `turtlesim_cmd_vel_bridge` | 将 `/sim_dvl`+`/sim_imu` 转为 `/turtle1/cmd_vel` |
| `control_node` | 控制器 | `controller_node` | 订阅 `/sim_dvl`、`/sim_imu`，发布 `/sim_thrust`，提供 `/set_target`、`/set_mode` |
| `gui_controller` | PyQt6 上位机面板 | `gui_exec` | 发布 LED 命令、订阅 GPIO 状态 |
| `serial_driver` | 串口驱动 | `driver_exec` | 串口↔ROS 话题桥接（需要 `pyserial`） |
| `rov_pid_sim` | PID 定深小仿真 | `param_publisher` / `pid_controller` | 终端输入 PID 参数，下发到控制器并输出深度 |

---

## 2. 环境与依赖

### 2.1 必需

- ROS 2 **Jazzy**（本文默认安装在 `/opt/ros/jazzy`）
- `colcon` 构建工具链

建议先装 ROS 依赖（在工作区根目录执行，`src` 是包含各包的目录）：

```bash
rosdep update
rosdep install --from-paths . --ignore-src -r -y
```

> 如果你采用更常见的外层工作区布局（`~/ros2_ws/src/<this_repo>`），请在外层工作区根目录执行：
>
> ```bash
> cd ~/ros2_ws
> rosdep install --from-paths src --ignore-src -r -y
> ```

### 2.2 Python 额外依赖（按需）

这些依赖通常不会出现在 `package.xml`（属于纯 Python 第三方库），需要你自己安装：

- `pygame_visualizer`：需要 `pygame`
- `gui_exec`：需要 `PyQt6`
- `driver_exec`：需要 `pyserial`

可选安装方式（任选其一，按你的系统习惯）：

- pip：

```bash
python3 -m pip install -U pygame PyQt6 pyserial
```

- 或者使用系统包管理器（例如 Ubuntu 的 `python3-pygame` 等）。

---

## 3. 构建

在“包含 `control_node/`、`sim_bridge/`、`custom_msgs/` 的目录”（即本仓库根目录）执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

验证包已可见：

```bash
ros2 pkg list | grep -E "control_node|sim_bridge|custom_msgs"
```

---

## 4. 运行：仿真 + 控制 + 可视化

### 方案 A（推荐）：Pygame 真值可视化（3 个终端）

终端 A：启动物理仿真 `sim_bridge_node`

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run sim_bridge sim_bridge_node
```

终端 B：启动控制器 `controller_node`

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run control_node controller_node
```

终端 C：启动 Pygame 可视化 `pygame_visualizer`

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run sim_bridge pygame_visualizer
```

启动后可检查关键话题：

```bash
ros2 topic list | grep -E "/sim_thrust|/sim_dvl|/sim_imu|/sim_ground_truth"
ros2 topic echo /sim_ground_truth --once
```

### 方案 B：turtlesim 可视化（4 个终端，兼容展示）

> 注意：turtlesim 不支持侧滑，`vy` 会被丢弃，轨迹与真值可能不一致（这是预期现象）。

```bash
# 终端 A
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run turtlesim turtlesim_node

# 终端 B
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run sim_bridge sim_bridge_node

# 终端 C
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run control_node controller_node

# 终端 D
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run sim_bridge turtlesim_cmd_vel_bridge
```

---

## 5. 接口速查（话题 / 服务）

### 5.1 话题

| 名称 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/sim_thrust` | `custom_msgs/msg/ThrustTorque` | controller → sim | `thrust`(N), `torque`(Nm) |
| `/sim_dvl` | `custom_msgs/msg/DvlData` | sim → controller | 体坐标速度 `velocity_x`,`velocity_y` (m/s) |
| `/sim_imu` | `custom_msgs/msg/ImuData` | sim → controller | 体坐标加速度 + 角速度 |
| `/sim_ground_truth` | `geometry_msgs/msg/Pose` | sim → viz | 世界坐标真值位姿（Pygame 可视化使用） |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | bridge → turtlesim | 兼容 turtlesim 的速度指令 |

### 5.2 服务

| 名称 | 类型 | 说明 |
|---|---|---|
| `/set_target` | `custom_msgs/srv/SetTarget` | 下发目标点 `(x, y)`，并强制回到“去目标点”模式 |
| `/set_mode` | `std_srvs/srv/SetBool` | `true`=转圈；`false`=去目标点 |

示例：

```bash
# 下发目标点
ros2 service call /set_target custom_msgs/srv/SetTarget "{x: 2.0, y: 8.0}"

# 切到转圈
ros2 service call /set_mode std_srvs/srv/SetBool "{data: true}"

# 切回去目标点
ros2 service call /set_mode std_srvs/srv/SetBool "{data: false}"
```

---

## 6. 关键参数（调参入口）

### 6.1 `controller_node`（`control_node`）

常用行为参数：

- `auto_circle_on_arrival` / `auto_circle_on_timeout`：到达/超时后是否自动转圈（默认 **false**：到点即停）
- `use_heading_thrust_gating`：航向误差大时抑制前向推力（默认 true）
- `heading_gating_threshold_rad`：gating 阈值（默认 0.3 rad ≈ 17°）
- `use_velocity_control_in_move_to_target`：Phase0 使用“距离→期望速度→速度 PID”（默认 true）
- `move_to_target_max_speed` / `move_to_target_speed_gain`
- `init_x` / `init_y` / `init_yaw`：死推算起点（默认 5.544, 5.544, 0，与 turtlesim 画布对齐）

PID 增益（都以 ROS 参数暴露）：

- `heading_kp/ki/kd`
- `distance_kp/ki/kd`
- `velocity_kp/ki/kd`
- `angular_velocity_kp/ki/kd`

### 6.2 `sim_bridge_node`（`sim_bridge`）

- `init_x` / `init_y` / `init_yaw`：仿真真值起点（默认同上）

---

## 7. 可选：GUI 上位机 + 串口驱动

### 7.1 GUI（`gui_controller/gui_exec`）

- 发布：`/cmd_led_switch`（`std_msgs/Int8`，0=关，1=开，2=反转）
- 发布：`/cmd_led_brightness`（`std_msgs/Float32`，0.0~1.0）
- 订阅：`/gpio_state`（`std_msgs/Bool`）

运行：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run gui_controller gui_exec
```

### 7.2 串口驱动（`serial_driver/driver_exec`）

- 参数：
  - `device_port`（默认 `/dev/ttyUSB0`）
  - `baud_rate`（默认 `115200`）
- 订阅：`/cmd_led_switch`、`/cmd_led_brightness`
- 发布：`/gpio_state`

运行：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run serial_driver driver_exec --ros-args -p device_port:=/dev/ttyUSB0 -p baud_rate:=115200
```

---

## 8. 独立小实验：PID 定深（`rov_pid_sim`）

两个节点配合：

- `pid_controller`：订阅 `/pid_command`（`Float64MultiArray`，4 个数：Kp Ki Kd TargetDepth），发布 `/current_depth`（`Float64`）
- `param_publisher`：从终端读取输入并发布 `/pid_command`

运行：

```bash
# 终端 A
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run rov_pid_sim pid_controller

# 终端 B
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run rov_pid_sim param_publisher

# 在终端 B 输入（示例）：
# 1.0 0.1 0.05 20.0
```

---

## 9. 文档入口与进一步阅读

- 运行/调参/排错： [control_node/USAGE_TUTORIAL.md](control_node/USAGE_TUTORIAL.md)
- 架构全解/痛点与建议： [control_node/PIPELINE_OVERVIEW.md](control_node/PIPELINE_OVERVIEW.md)
- 串口节点设计草案： [serial_driver/plans/serial_node_architecture.md](serial_driver/plans/serial_node_architecture.md)
- GUI 节点设计草案： [gui_controller/plans/gui_controller_architecture.md](gui_controller/plans/gui_controller_architecture.md)

---

## 10. 常见问题（快速定位）

- Pygame 窗口不动：通常是只启动了 `pygame_visualizer`，但没启动 `sim_bridge_node`（导致 `/sim_ground_truth` 没数据）。
- turtlesim 轨迹和真值不一致：侧滑开启后 `vy` 被丢弃是预期行为；调参请以 Pygame 真值为准。

更完整的排错清单见 [control_node/USAGE_TUTORIAL.md](control_node/USAGE_TUTORIAL.md)。
