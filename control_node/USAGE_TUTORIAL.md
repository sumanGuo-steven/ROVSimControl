# control_node 使用教程（Jazzy）

本文教你如何把本仓库的控制链路跑起来、用 service 下发目标点/切换模式，以及如何在 rqt 里快速操作与调参。

---

## 0. 先理解整体链路

系统现在有**两套可视化方案**，推荐用新的 Pygame 节点：

### 方案 A（推荐）：Pygame 全向可视化

```
controller_node  ──/sim_thrust──►  sim_bridge_node  ──/sim_ground_truth──►  pygame_visualizer
                                        │
                                   /sim_dvl, /sim_imu
                                        │
                                   controller_node（传感器反馈）
```

- `sim_bridge_node` 的物理引擎**已解除非完整约束**，侧向速度 `body_vy` 真实积分，ROV 转弯时有真实的**侧滑漂移**。
- `sim_bridge_node` 同时发布 `/sim_ground_truth`（`geometry_msgs/Pose`），包含含侧滑的真实绝对坐标。
- `pygame_visualizer` 订阅 `/sim_ground_truth`，弹出独立窗口，实时绘制 ROV 矩形、方向箭头和轨迹尾迹。

### 方案 B（兼容旧方式）：turtlesim 可视化

```
controller_node  ──/sim_thrust──►  sim_bridge_node  ──/sim_dvl,/sim_imu──►  turtlesim_cmd_vel_bridge  ──►  turtlesim_node
```

- 注意：turtlesim 不支持侧滑，`turtlesim_cmd_vel_bridge` 会丢弃 `velocity_y` 分量，**无法直观地看到甩尾效果**。

---

控制相关的两个 service：
- `/set_target`（`custom_msgs/srv/SetTarget`）：下发目标点 (x, y)，并强制切回”去目标点”模式
- `/set_mode`（`std_srvs/srv/SetBool`）：直接切换模式（true=转圈，false=去目标点）

补充：`controller_node` 默认行为是**到达目标点/超时后自动切到转圈模式**。
如果你希望”到点后停住，不自动转圈”，可以把参数关掉：

```bash
ros2 param set /controller_node auto_circle_on_arrival false
ros2 param set /controller_node auto_circle_on_timeout false
```

---

## 1. 编译与环境加载

在一个终端执行（你有 `sros` 的话也可以用它完成同样的 source）：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

确认包可见：

```bash
ros2 pkg list | grep -E “control_node|sim_bridge|custom_msgs”
```

---

## 2. 启动

### 方案 A：Pygame 图形化节点（推荐，3 个终端）

#### 终端 A：启动物理仿真 sim_bridge

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run sim_bridge sim_bridge_node
```

#### 终端 B：启动控制器 controller_node

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run control_node controller_node
```

#### 终端 C：启动 Pygame 可视化窗口

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run sim_bridge pygame_visualizer
```

启动后会弹出一个 900×700 的窗口，显示 ROV 实时位置和轨迹尾迹。

**窗口快捷键：**
- `C`：清除轨迹
- `Q` 或点击关闭按钮：退出可视化节点

**窗口说明：**
- 蓝色矩形 + 黄色箭头：ROV 当前位置和朝向
- 绿色折线：历史轨迹（最多 3000 个点）
- 左上角 HUD：实时显示 x、y、yaw 数值
- 坐标系以 ROV 当前位置为中心，比例尺 50px/m，Y 轴向上与 ROS 一致

启动后确认数据正常：

```bash
ros2 topic list | grep -E “/sim_thrust|/sim_dvl|/sim_imu|/sim_ground_truth”
ros2 topic echo /sim_ground_truth --once
```

---

### 方案 B：turtlesim 可视化（旧方式，4 个终端）

#### 终端 A：启动 turtlesim

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run turtlesim turtlesim_node
```

#### 终端 B：启动物理仿真 sim_bridge

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run sim_bridge sim_bridge_node
```

#### 终端 C：启动控制器 controller_node

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run control_node controller_node
```

#### 终端 D：启动 turtlesim 适配器

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run sim_bridge turtlesim_cmd_vel_bridge
```

启动后你可以用下面命令确认话题都有数据：

```bash
ros2 topic list | grep -E “/sim_thrust|/sim_dvl|/sim_imu|/turtle1/cmd_vel”
```

---

## 3. 用命令行控制：下发目标点 + 切换模式

> 注意：你在 `ros2 service list` 里会看到很多类似 `/controller_node/get_parameters` 的服务，
> 这些是 ROS 2 为“参数系统”自动生成的，不是我们手写的控制接口。
>
> 我们手写的控制 service 名字是**全局的**：`/set_target`、`/set_mode`（因为代码里用的是 `'/set_target'`、`'/set_mode'`）。
> 所以你不会看到 `/controller_node/set_target` 这种形式。

快速确认两者是否存在：

```bash
ros2 service list | grep -E "^/set_target$|^/set_mode$"
ros2 service type /set_target
ros2 service type /set_mode
```

### 3.1 下发目标点（去指定坐标）

下发目标点会：
- 更新 `controller_node` 内部目标点
- 强制切回 Phase 0：MOVE_TO_TARGET
- 重置 phase 计时，避免超时逻辑立刻跳转

```bash
ros2 service call /set_target custom_msgs/srv/SetTarget "{x: 2.0, y: 8.0}"
```

查看服务类型/接口：

```bash
ros2 service type /set_target
ros2 interface show custom_msgs/srv/SetTarget
```

### 3.2 直接切换模式（不改目标点）

- `true`：切到 Phase 1：CIRCULAR（转圈）
- `false`：切到 Phase 0：MOVE_TO_TARGET（去目标点）

```bash
# 转圈
ros2 service call /set_mode std_srvs/srv/SetBool "{data: true}"

# 去目标点
ros2 service call /set_mode std_srvs/srv/SetBool "{data: false}"
```

---

## 4. 用 rqt 快速操作（推荐）

启动 rqt：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
rqt
```

### 4.1 用 rqt 调用 service（最常用）

#### 调 `/set_target`（下发坐标）

1) `Plugins` → `Services` → `Service Caller`
2) 在 Service 下拉框选择：`/set_target`
3) Type 选择：`custom_msgs/srv/SetTarget`
4) Request 填：
   - `x: 2.0`
   - `y: 8.0`
5) 点 `Call`

#### 调 `/set_mode`（切模式）

同样在 `Service Caller`：
- Service：`/set_mode`
- Type：`std_srvs/srv/SetBool`
- Request：
  - `data: true`（转圈）
  - `data: false`（去目标点）

### 4.2 用 rqt 看当前系统连线/数据

- `Plugins` → `Introspection` → `Node Graph`：查看节点和话题连接关系
- `Plugins` → `Topics` → `Topic Monitor`：查看 `/sim_thrust`、`/turtle1/cmd_vel` 是否在刷新

---

## 5. 怎么在 rqt / 命令行改 PID（调参）

`controller_node` 内部每个控制周期都会刷新 PID 参数（从 ROS 参数读取），所以你改完会立刻生效。

### 5.1 命令行方式（最稳）

列出参数：

```bash
ros2 param list /controller_node
```

读取一个参数：

```bash
ros2 param get /controller_node heading_kp
```

设置一个参数：

```bash
ros2 param set /controller_node heading_kp 6.0
```

常用参数组（示例）：
- 航向 PID：`heading_kp/heading_ki/heading_kd`
- 距离 PID：`distance_kp/distance_ki/distance_kd`
- 速度 PID：`velocity_kp/velocity_ki/velocity_kd`
- 角速度 PID：`angular_velocity_kp/angular_velocity_ki/angular_velocity_kd`

### 5.2 rqt 方式（如果你装了参数插件）

不同系统的 rqt 插件菜单可能略不同；如果你看到类似下面的入口就可以用：

- `Plugins` → `Configuration` → `Parameters`（或叫 `Parameter`/`rqt_param`）

打开后：
1) 选择节点：`/controller_node`
2) 找到对应参数（例如 `heading_kp`）
3) 修改数值并应用

如果你的 rqt 菜单里没有 Parameters 插件：
- 直接用上面的 `ros2 param set` 命令行方式即可（推荐）

---

## 6. 常见问题排查

### 6.1 rqt 里看不到 `/set_target` 或 `/set_mode`

先确认节点在跑：

```bash
ros2 node list | grep controller_node
ros2 service list | grep -E "set_target|set_mode"
```

### 6.2 Pygame 窗口不动 / 没有轨迹

按顺序检查：

1) `/sim_ground_truth` 是否有数据（sim_bridge_node 必须在跑）：
```bash
ros2 topic echo /sim_ground_truth --once
```

2) `/sim_dvl`、`/sim_imu` 是否有数据：
```bash
ros2 topic echo /sim_dvl --once
ros2 topic echo /sim_imu --once
```

3) `/sim_thrust` 是否有数据（控制器是否在发推力）：
```bash
ros2 topic echo /sim_thrust --once
```

如果只启动了 `controller_node`，但没启动 `sim_bridge_node`，那么 `/sim_dvl`/`/sim_imu`/`/sim_ground_truth` 都不会更新，Pygame 窗口会显示 ROV 停在原点不动。

### 6.3 乌龟不动（turtlesim 方案）

按顺序检查：

1) `/turtle1/cmd_vel` 有没有在发布：
```bash
ros2 topic echo /turtle1/cmd_vel --once
```

2) `/sim_dvl`、`/sim_imu` 是否有数据：
```bash
ros2 topic echo /sim_dvl --once
ros2 topic echo /sim_imu --once
```

3) `/sim_thrust` 是否有数据（控制器是否在发）：
```bash
ros2 topic echo /sim_thrust --once
```

如果只启动了 `controller_node`，但没启动 `sim_bridge_node`，那么 `/sim_dvl`/`/sim_imu` 不会更新，控制器也无法闭环工作。

---

## 7. 快速操作清单（背下来就够用）

**启动（Pygame 方案，3 条命令分 3 个终端）：**
```bash
ros2 run sim_bridge sim_bridge_node
ros2 run control_node controller_node
ros2 run sim_bridge pygame_visualizer
```

**控制指令：**
- 下发目标：
  - `ros2 service call /set_target custom_msgs/srv/SetTarget "{x: 1.0, y: 9.0}"`
- 切转圈：
  - `ros2 service call /set_mode std_srvs/srv/SetBool "{data: true}"`
- 切回去目标：
  - `ros2 service call /set_mode std_srvs/srv/SetBool "{data: false}"`

**Pygame 窗口快捷键：**
- `C`：清除轨迹历史
- `Q`：退出可视化

**确认侧滑生效（`velocity_y` 不再全为 0）：**
```bash
ros2 topic echo /sim_dvl
```

---

## 8. PID 调参指南（重点：原地转圈 / 画 8 / 蛇形）

这一章给你一套**可复现、可收敛**的调参流程：先把系统调到“能稳定去目标点”，再逐步加快响应。

> 你看到的“去目标点时也在转”并不一定是 bug：控制器本质是“边走边修正航向”。
> 真正需要调参的典型现象是：**原地持续转圈、明显画 8、蛇形越来越大、接近目标仍剧烈摆头**。

### 8.0 调参前 30 秒：先排除“不是 PID 的问题”

1) **确认处于去目标点模式**（Phase 0）

```bash
ros2 service call /set_mode std_srvs/srv/SetBool "{data: false}"
```

2) **下发一个“明显不在当前位置”的目标点**

```bash
ros2 service call /set_target custom_msgs/srv/SetTarget "{x: 2.0, y: 8.0}"
```

> 很多“原地转圈”的根因其实是：你当前推算的位置 (x,y) 已经接近目标点，
> 导致距离误差很小 → 推力(thrust)≈0；但航向误差仍在 → 扭矩(torque)≠0，于是只剩原地转。

3) **确认闭环数据在刷新**（任意一个没数据都会导致控制表现异常）

```bash
ros2 topic echo /sim_dvl --once
ros2 topic echo /sim_imu --once
ros2 topic echo /sim_thrust --once
ros2 topic echo /turtle1/cmd_vel --once
```

### 8.1 先搞清楚：每组 PID 在控制什么

控制节点里有 4 组 PID（都能在 rqt/命令行改）：

- `heading_*`：**航向角误差** → 输出 `torque`（去目标点时用）
- `distance_*`：**距离误差** → 输出 `thrust`（去目标点时用）
- `velocity_*`：**速度误差** → 输出 `thrust`（画圆/巡航时用）
- `angular_velocity_*`：**角速度误差** → 输出 `torque`（画圆时用）

对应关系你可以直接理解为：

- 去目标点（MOVE_TO_TARGET）：
  - `torque = heading_pid(angle_error)`
  - `thrust = distance_pid(distance_error)`
- 画圆（CIRCULAR）：
  - `thrust = velocity_pid(speed_error)`
  - `torque = angular_velocity_pid(omega_error)`

所以：

- “**原地转圈但不走**”优先看 `distance_*`（推力太小/被抑制）以及目标点是否在脚下
- “**走路像蛇形/画 8**”优先看 `heading_*`（转向太猛/阻尼不够）

### 8.2 观测手段：你需要盯哪几条量

调参时最有效的观测是“控制器输出”和“反馈量”两对：

1) 控制器输出（看它到底在命令什么）

```bash
ros2 topic echo /sim_thrust --once
```

2) 反馈量（看系统到底怎么动了）

```bash
ros2 topic echo /sim_dvl --once     # 体坐标速度
ros2 topic echo /sim_imu --once     # 角速度
ros2 topic echo /turtle1/cmd_vel --once
```

3) 最推荐：直接看 `controller_node` 自带日志

它每秒会输出一次：相位、X/Y/Yaw、速度、推力、扭矩。调参时非常直观。

### 8.3 一套“最容易收敛”的调参顺序（推荐照做）

目标：先让 Phase 0（去目标点）稳定。Phase 1（画圆）先别管。

#### Step 1：先关掉所有积分项（KI 全置 0）

积分项在你还没稳定之前，最容易造成：**持续偏转、停不下来、越调越怪**。

用 rqt 改，或用命令行一次性改：

```bash
ros2 param set /controller_node heading_ki 0.0
ros2 param set /controller_node distance_ki 0.0
ros2 param set /controller_node velocity_ki 0.0
ros2 param set /controller_node angular_velocity_ki 0.0
```

#### Step 2：把航向 D 降到很小（先让转向不“抽搐”）

你的截图里 `heading_kd=2.0` 偏大，常见表现是：**摆头、画 8、甚至在目标点附近抽动转圈**。

建议先这样起步：

```bash
ros2 param set /controller_node heading_kd 0.2
```

（如果你仍然抖得厉害，可以先试 `heading_kd=0.0`，把问题简化成纯 P。）

#### Step 3：只调航向环（heading_kp），把“蛇形/画 8”消掉

固定一个远一点目标，例如：

```bash
ros2 service call /set_target custom_msgs/srv/SetTarget "{x: 2.0, y: 8.0}"
```

观察现象并调整：

- **蛇形/画 8（左右来回摆，摆幅不减）**：`heading_kp` 太大 → 每次下调 10%~20%
  - 例：`3.0 → 2.5 → 2.0`
- **对准太慢、转不过去、路线很弯才慢慢对齐**：`heading_kp` 太小 → 每次上调 10%~20%
  - 例：`2.0 → 2.5 → 3.0`

命令行调法：

```bash
ros2 param set /controller_node heading_kp 2.5
```

#### Step 4：再调距离环（distance_kp），让它“走得动但不冲过头”

`distance_*` 直接决定推力大小（也就是“走不走/走多快”）。

- **几乎不往前走，/sim_thrust 里 thrust 很小**：`distance_kp` 太小 → 上调
- **冲得太猛、接近目标减速不明显**：`distance_kp` 太大 → 下调

建议起步范围（仿真用）：`distance_kp` 先在 `4 ~ 12` 之间找。

```bash
ros2 param set /controller_node distance_kp 8.0
```

> 小提示：当前实现里 `distance_pid` 的输入是“距离误差 dist_error”，不是“距离误差的变化率”。
> 所以把 `distance_kd` 调太大意义不大，反而容易把噪声放大。

#### Step 5：系统稳定后，再小心加回积分项（每次加很小）

当你已经做到：能稳定到点、不会画 8、不会原地抽搐转圈，这时再加 I 来消除小的稳态误差。

建议从非常小开始：

- `heading_ki`: `0.00 → 0.02 → 0.05`
- `distance_ki`: `0.00 → 0.01 → 0.03`

每次只改一个参数，观察 10~20 秒再决定下一步。

### 8.4 现象 → 原因 → 怎么改（对照表）

#### A) 直行模式原地一直转（几乎不走）

优先排查顺序：

1) `/sim_thrust` 的 `thrust` 是否接近 0？
   - 如果 `thrust≈0` 且 `torque` 明显非 0：多半是**目标点在脚下/距离误差太小**
   - 解决：重新 `/set_target` 到远一点的点；或重启节点让 x/y 从 0 开始
2) `distance_kp` 是否太小？
   - 解决：上调 `distance_kp`（例如 +20%）
3) `heading_kd` 是否太大导致“抽搐转向”？
   - 解决：把 `heading_kd` 降到 `0 ~ 0.2`
4) 积分导致持续偏转（尤其是 heading_ki 不为 0）
   - 解决：先把所有 `*_ki` 置 0

#### B) 走路画 8 / 蛇形

- 典型原因：转向太猛（`heading_kp` 大）或阻尼不足（`heading_kd` 太小/太大都可能）
- 建议：
  - 先把 `heading_ki=0`
  - 把 `heading_kd` 固定在 `0 ~ 0.2`
  - 再逐步下调 `heading_kp`

#### C) 接近目标还在疯狂摆头，甚至停不下来

- 典型原因：积分项过大（`heading_ki` 或 `distance_ki`）
- 建议：
  - 先把对应 `*_ki` 直接设为 0
  - 稳定后再从很小的值加回去

#### D) 画圆模式不稳定（转圈半径乱、速度忽快忽慢）

画圆模式用的是 `velocity_*` 和 `angular_velocity_*`，跟 `heading_*`/`distance_*` 不是一套环。

- 速度忽快忽慢：优先调 `velocity_kp`（必要时加一点 `velocity_kd`）
- 角速度不稳：优先调 `angular_velocity_kp`（必要时加一点 `angular_velocity_kd`）
- 同样建议：先把 `velocity_ki`、`angular_velocity_ki` 设为 0，稳定后再加。

### 8.5 推荐“稳定起步”参数（先用它跑通 Phase 0）

下面这组是偏保守、容易先稳定的起步值（适合先解决原地转圈/画 8）：

```text
heading_kp = 2.5
heading_ki = 0.0
heading_kd = 0.2

distance_kp = 8.0
distance_ki = 0.0
distance_kd = 0.0
```

你可以在 rqt 里直接填，或者命令行：

```bash
ros2 param set /controller_node heading_kp 2.5
ros2 param set /controller_node heading_ki 0.0
ros2 param set /controller_node heading_kd 0.2
ros2 param set /controller_node distance_kp 8.0
ros2 param set /controller_node distance_ki 0.0
ros2 param set /controller_node distance_kd 0.0
```

### 8.6 一键恢复“代码默认值”（忘了调到哪了就用这个）

控制器在代码里声明的默认参数是：

```text
heading:          kp=8.0,  ki=0.1,  kd=2.0
distance:         kp=10.0, ki=0.05, kd=1.0
velocity:         kp=25.0, ki=0.5,  kd=3.0
angular_velocity: kp=5.0,  ki=0.2,  kd=1.0
```

命令行恢复：

```bash
ros2 param set /controller_node heading_kp 8.0
ros2 param set /controller_node heading_ki 0.1
ros2 param set /controller_node heading_kd 2.0

ros2 param set /controller_node distance_kp 10.0
ros2 param set /controller_node distance_ki 0.05
ros2 param set /controller_node distance_kd 1.0

ros2 param set /controller_node velocity_kp 25.0
ros2 param set /controller_node velocity_ki 0.5
ros2 param set /controller_node velocity_kd 3.0

ros2 param set /controller_node angular_velocity_kp 5.0
ros2 param set /controller_node angular_velocity_ki 0.2
ros2 param set /controller_node angular_velocity_kd 1.0
```
