# Mini ROV 仿真链路全解 & 核心痛点

> 配套阅读：`USAGE_TUTORIAL.md`（怎么跑、怎么调）。
> 本文回答的是：**整条链路里每一颗螺丝在干什么、它们之间靠什么粘起来、当前架构有哪些天生的坑。**

---

## 📌 当前实现状态（2026-05-28 更新）

§8.7 优先级表里的 **步骤 1~4 已经落地**，代码默认行为已改变。本文后续章节凡涉及"默认值/初始值"处**已同步更新为新值**，原痛点处标注 `✅ 已缓解`。

| 步骤 | 改动 | 落点 | 状态 |
|---|---|---|---|
| 1 | 起点对齐（`init_x/y/yaw` 默认 5.544, 5.544, 0）+ `auto_circle_*` 默认关闭 | `controller.py` / `bridge_node.py` | ✅ 已实施 |
| 2 | sim_bridge 解除非完整约束：`body_vy` 真实积分（有侧滑） | `bridge_node.py` | ✅ 已实施 |
| 3 | 航向 PID 默认 (8.0, 0.1, 2.0) → (2.5, 0, 0.2) + gating 阈值 1.0 → 0.3 rad | `controller.py` | ✅ 已实施 |
| 4 | 发布 `/sim_ground_truth`（`geometry_msgs/Pose`）+ 新增 `pygame_visualizer` 可视化 | `bridge_node.py` / `pygame_visualizer.py` | ✅ 已实施 |

> 这四步把「初始绕圈假象」「转向过激蛇形」两个控制层面的表层现象基本压平，
> 并且补齐了**可视化真值通道**（`/sim_ground_truth` + Pygame）用来观察侧滑与真实轨迹。
> ⚠️ 需要注意：turtlesim 方案依然**无法表现侧滑**（`velocity_y` 会被丢弃），因此当你打开侧滑后，
> “controller 死推算/真值轨迹”与“乌龟轨迹”出现不一致是**预期现象**，见 §5。

---

## 1. 一张图看穿整条链路

```
┌──────────────────┐                                ┌─────────────────────┐
│ controller_node  │                                │  sim_bridge_node    │
│ (control_node)   │── /sim_thrust (ThrustTorque)──►│  (物理积分器)        │
│  - 状态机        │                                │  欧拉积分 m,I,阻力   │
│  - 4 组 PID      │◄── /sim_dvl  (DvlData)  ───────│  发布体速度          │
│  - 死推算(x,y,ψ) │◄── /sim_imu  (ImuData)  ───────│  发布加速度/ω        │
└──────────────────┘                                │  发布 /sim_ground_truth│
   ▲                                           └──────────┬──────────┘
   │ /set_target  (custom_msgs/srv/SetTarget)              │
   │ /set_mode    (std_srvs/srv/SetBool)                   │
   │                                                       │
   你（命令行/rqt）                                             │
                        │
            方案 A（推荐）：真值可视化                │
            ┌──────────────────────┐                 │
            │  pygame_visualizer   │◄────────────────┘
            │  订阅 /sim_ground_truth│
            └──────────────────────┘

            方案 B（兼容旧方式）：turtlesim 可视化
            ┌─────────────────────────┐
            │ turtlesim_cmd_vel_bridge│
            │  vx → linear.x          │
            │  ω  → angular.z         │
            │  (vy 被丢弃，无法表现侧滑)│
            └─────────┬───────────────┘
            │ /turtle1/cmd_vel
            ▼  (geometry_msgs/Twist)
            ┌─────────────────────┐
            │  turtlesim_node     │
            │  画出小海龟         │
            └─────────────────────┘
```

**最重要的一句话**：从 `controller_node` 出来的不是 `cmd_vel`，而是**力学指令**（`thrust + torque`）。
中间隔了一个物理仿真器把力变成速度。
如果你用 Pygame 方案，就直接用 sim_bridge 的 `/sim_ground_truth` 画真值轨迹；
如果你用 turtlesim 方案，turtlesim 由于非完整约束会丢掉侧向速度 `vy`，因此它只能当“兼容展示”。

---

## 2. 每个节点逐一拆解

### 2.1 `controller_node` —— `control_node/control_node/controller.py`

控制大脑。50Hz 主循环做四件事：

#### (a) 订阅传感器
- `/sim_dvl` → 缓存到 `self._dvl_data`（体坐标系 `vx, vy`）
- `/sim_imu` → 缓存到 `self._imu_data`（角速度 ω + 加速度）

#### (b) 死推算 `_dead_reckoning()` （`controller.py:364`）
**不**信任 sim_bridge 的绝对位置（现实里 DVL/IMU 也不直接给绝对位置），自己用欧拉积分维护一套 `(self.x, self.y, self.yaw)`：

```
yaw      += ω * dt
world_vx  = body_vx*cos(yaw) - body_vy*sin(yaw)
world_vy  = body_vx*sin(yaw) + body_vy*cos(yaw)
x        += world_vx * dt
y        += world_vy * dt
```

**初始值 = `(init_x, init_y, init_yaw)` 参数，默认 (5.544, 5.544, 0)**，与 turtlesim 画布起点对齐。
✅ 步骤 1 后坑 1 的"起点错位"已消除（运行时仍是各积各的，但起点一致，`/set_target` 语义直接对应画布坐标）。

#### (c) 状态机（`controller.py:600` 附近）

| Phase | 名字 | 用的 PID | 目标 |
|---|---|---|---|
| 0 | `MOVE_TO_TARGET` | `heading` + `velocity`（或 `distance`） | 去 `(target_x, target_y)` |
| 1 | `CIRCULAR` | `velocity` + `angular_velocity` | 维持 v=1.0 m/s, ω=0.5 rad/s 画圆 |

切换条件（✅ 现默认 `auto_circle_on_arrival=False`、`auto_circle_on_timeout=False`）：
- **默认行为**：Phase 0 到达（`dist<0.3 m && speed<0.1 m/s`，`_check_arrival()`）或超时 60s 后**停住不动**，不再自动画圆。
- 想画圆需显式 `ros2 service call /set_mode std_srvs/srv/SetBool "{data: true}"`。
- 把 `auto_circle_on_arrival` 设回 `true` 即恢复"到点自动画圆"的旧行为。
- Phase 1 不会自动退出，必须通过 `/set_mode {data: false}` 切回。

#### (d) 4 组 PID（`controller.py:31` PID, `controller.py:101` AnglePID）

| PID | 输入误差 | 输出 | 用在 | 默认增益 (kp, ki, kd) |
|---|---|---|---|---|
| `heading` | 期望航向 − yaw（归一化到 [-π, π]） | `torque` | Phase 0 | **2.5, 0, 0.2**（原 8.0, 0.1, 2.0）|
| `distance` | 距目标距离 | `thrust` | Phase 0（旧逻辑） | 10.0, 0.05, 1.0 |
| `velocity` | 期望速度 − 体速 | `thrust` | Phase 0（新逻辑）+ Phase 1 | 25.0, 0.5, 3.0 |
| `angular_velocity` | 期望ω − 当前ω | `torque` | Phase 1 | 5.0, 0.2, 1.0 |

PID 类自带：
- **输出限幅**（`THRUST_MAX=50`, `TORQUE_MAX=20`）
- **Anti-Windup**：输出饱和且会继续推离限幅方向时，回退本次积分（`controller.py:90-96`）
- `AnglePID`：微分项对误差差再做一次 `_wrap`，避免误差从 +π 跳到 -π 时 D 项炸掉

#### (e) Phase 0 的两个小开关
- `use_heading_thrust_gating`（默认 `True`） + `heading_gating_threshold_rad=0.3`（✅ 原 1.0）：
  当航向误差 > **17°**（原 57°）时，**把前向推力压成 0**，原地对准后再走（`controller.py:457-479`）。阈值收紧后会更早进入"先对准再走"，蛇形明显减弱。
- `use_velocity_control_in_move_to_target`（默认 `True`）：
  Phase 0 前向控制走**两层**——`desired_speed = clamp(0.6 * dist, 0, 1.0)`，再用 `velocity_pid` 闭环。
  关掉就退回老逻辑：`distance_pid` 直接出 thrust（接近目标不会自动刹停）。

---

### 2.2 `sim_bridge_node` —— `sim_bridge/sim_bridge/bridge_node.py`

物理引擎。**独立**维护一套 `(x, y, yaw, body_vx, body_vy, ω)`，初始 `(init_x, init_y, init_yaw)`，默认 `(5.544, 5.544, 0)`（✅ 步骤 1 同步对齐）。50Hz 步骤：

1. 读最新 `/sim_thrust`（latest-value 模式，不排队）
2. 算流体阻力（**二次阻力** `F_d = -c·v·|v|`，c=2.0，c_ang=1.0）
3. 加速度 = `(thrust + drag) / m`，角加速度 = `(torque + drag_torque) / I`（m=10, I=5）
4. 欧拉积分得 `body_vx, body_vy, ω` —— ✅ 步骤 2 后**解除非完整约束**，`body_vy` 真实积分（可侧滑）
5. 再积分得 `yaw` 与世界坐标 `x, y`
6. **发布**：
   - `/sim_dvl`：`velocity_x, velocity_y`（体坐标系，`velocity_y` 可能非 0）
   - `/sim_imu`：`linear_accel_x, _y, angular_velocity`
   - `/sim_ground_truth`：`geometry_msgs/Pose`（世界坐标真值位姿，含侧滑，用于可视化/调试）

⚠️ **关键点**：控制闭环仍然只依赖 `/sim_dvl` + `/sim_imu`；`/sim_ground_truth` 是仿真真值，
用于可视化/调试对照（控制节点不应把它当作闭环反馈输入，见 §8.0 的约束说明）。

---

### 2.3 `turtlesim_cmd_vel_bridge` —— `sim_bridge/sim_bridge/turtlesim_cmd_vel_bridge.py`

极简适配器，50Hz：
- `/sim_dvl.velocity_x` → `Twist.linear.x`
- `/sim_imu.angular_velocity` → `Twist.angular.z`
- **`velocity_y` 直接丢掉**（turtlesim 是非完整约束载体，没有侧向速度）

⚠️ 因为 `velocity_y` 会被丢弃，所以当 sim_bridge 侧滑开启（`velocity_y` 非 0）时：
- turtlesim 看到的轨迹会“更像无侧滑小车”，无法直观反映甩尾/漂移
- `pygame_visualizer`（订阅 `/sim_ground_truth`）才是推荐的真值可视化手段

---

### 2.4 `pygame_visualizer` —— `sim_bridge/sim_bridge/pygame_visualizer.py`

订阅 `/sim_ground_truth`，弹出独立窗口实时绘制：ROV 矩形、朝向箭头、轨迹尾迹。

它只负责显示，不参与控制；推荐用它来观察侧滑、转弯漂移以及 PID 调参效果。

### 2.5 `turtlesim_node`（ROS 自带）

订阅 `/turtle1/cmd_vel`，每收一帧自己再积分一次，画出乌龟。
**第三套位姿状态**，起点在画布的 **(5.544, 5.544)**。

---

## 3. 消息 / 服务接口速查

| 名字 | 类型 | 字段 | 方向 |
|---|---|---|---|
| `/sim_thrust` | `custom_msgs/ThrustTorque` | `thrust, torque` | controller → sim_bridge |
| `/sim_dvl` | `custom_msgs/DvlData` | `velocity_x, velocity_y` | sim_bridge → controller |
| `/sim_imu` | `custom_msgs/ImuData` | `linear_accel_x, _y, angular_velocity` | sim_bridge → controller |
| `/sim_ground_truth` | `geometry_msgs/Pose` | `position(x,y), orientation(z,w)`（2D yaw 四元数） | sim_bridge → pygame_visualizer |
| `/turtle1/cmd_vel` | `geometry_msgs/Twist` | `linear.x, angular.z` | bridge → turtlesim |
| `/set_target` | `custom_msgs/srv/SetTarget` | req: `x, y` / resp: `success, message` | 你 → controller |
| `/set_mode` | `std_srvs/srv/SetBool` | req: `data` (true=画圆, false=去点) | 你 → controller |

---

## 4. 两条控制律一图流

### Phase 0（去目标点）每 50Hz tick
```
dist_error  = ||target - self.pos||
desired_yaw = atan2(target_y - y, target_x - x)
angle_error = wrap(desired_yaw - self.yaw)

torque = heading_pid(angle_error)               # 转向

if |angle_error| > 0.3 rad:                      # ✅ 原 1.0 rad
    desired_speed = 0                            # gating：先对准
else:
    desired_speed = clamp(0.6 * dist_error, 0, 1.0)
thrust = velocity_pid(desired_speed - ||体速||)  # 前进 / 刹车
```

### Phase 1（画圆）每 50Hz tick
```
thrust = velocity_pid(1.0 - ||体速||)
torque = angular_velocity_pid(0.5 - ω)
```
稳态下 v=1, ω=0.5 → **半径 r = v/ω = 2.0 m** 的圆。

---

## 5. 🔥 核心痛点：多套位姿（真值 / 死推算 / 可视化）

| 谁 | 维护者 | 初始值 | 怎么更新 |
|---|---|---|---|
| `controller.x/y/yaw` | controller_node | ✅ **(5.544, 5.544, 0)**（原 (0,0,0)） | 50Hz 用 DVL+IMU 积分 |
| `sim_bridge.x/y/yaw`（真值） | sim_bridge_node | ✅ **(5.544, 5.544, 0)**（原 (0,0,0)） | 50Hz 由力学方程积分，并发布 `/sim_ground_truth` |
| pygame 画面坐标 | pygame_visualizer | — | 订阅 `/sim_ground_truth` 直接显示真值 |
| turtle1 画布坐标（兼容展示） | turtlesim 自己 | **(5.544, 5.544)** | 收到 cmd_vel 时积分（⚠️ 无法表达 `vy`） |

✅ 步骤 1 后**controller 与 sim_bridge 的状态起点已对齐**，`/set_target` 的坐标与人眼直觉一致。

⚠️ 但仍存在两类“看起来不一致”的来源：
1) **死推算误差/漂移**：controller 只能靠 DVL/IMU 积分，长期必然漂移（架构级约束）。
2) **turtlesim 的模型限制**：turtlesim 无侧滑，`vy` 被丢弃；当你开启侧滑后，乌龟轨迹与真值轨迹不一致是预期现象。

因此：调参/验证轨迹请优先看 `pygame_visualizer`（真值），turtlesim 只做兼容展示。

---

## 6. 你看到的三个现象，对应代码里的哪一行

### 现象 ① — 「初始时自己绕水流画标准圆圈」

> ✅ **已修复（步骤 1）**：`auto_circle_on_arrival/on_timeout` 默认已改 `false`，到点即停不再自动画圆；且起点对齐后 controller 的 (5,5) 与乌龟视觉位置一致，不会再"在画布上随机位置凭空起圈"。下面是原理回顾。

**直接原因**：到达目标后自动切到 CIRCULAR。

**代码位置**：`controller.py:600-608`
```python
if self._check_arrival():
    if bool(self.get_parameter('auto_circle_on_arrival').value):
        ...
        self._switch_phase(1)
```
Phase 1 永远是 `circular_trajectory(v=1.0, ω=0.5)`（`controller.py:625-629`），稳态就是半径 2m 的圆。

**为什么"初始就发生"**：
- controller 内部 (x,y)=(0,0)，目标 (5,5)，需要走 7.07m。
- 但乌龟视觉上在 turtlesim 的 (5.544, 5.544)，是另一套坐标。
- 等 controller 内部死推算积到 (5,5) → 触发 `_check_arrival` → 切 Phase 1 → 画圆。
- 此时乌龟在画布上的位置跟 (5,5) 无关，可能已经撞墙或飘到任何地方。

**现在已是默认行为**（无需手动设置）。若想恢复"到点自动画圆"的旧行为：
```bash
ros2 param set /controller_node auto_circle_on_arrival true
ros2 param set /controller_node auto_circle_on_timeout true
```

---

### 现象 ② — 「A 点到 B 点不能走直线」

> ✅ **大部分已缓解（步骤 3）**：航向 PID 降到 (2.5, 0, 0.2)、gating 阈值收紧到 0.3 rad，转向不再过激、先对准再走，蛇形显著减弱。
> ⚠️ **残留**："期望航向是动态量"（`desired_yaw` 每 tick 重算）这一根因未动，接近目标时仍可能有小幅摆动——需 §8.5 第 1 条的 `desired_yaw` 冻结才能彻底消除。

**直接原因**：航向 PID 偏激进 + 期望航向是动态量 + gating 阈值只有 1.0 rad。

**机制**：
- `desired_yaw` 每 tick 都从当前位置重算（`controller.py:446-449`），是个"移动的目标"。
- 一旦 `|angle_error| < 1.0 rad`，gating 解开，乌龟一边走一边继续修正航向。
- `heading_kp=8.0, kd=2.0` 默认偏大，转向反应猛，世界坐标系下的速度方向就跟着摆头来回偏转。
- 表现为 **蛇形 / 画 8 / S 弯**。

**代码位置**：
- 误差计算：`controller.py:446-455`
- 默认增益：`controller.py:190`
- 推力闸门：`controller.py:457-479`

---

### 现象 ③ — 「方向控制挺混乱」

> ✅ **第 2、3 点已修复**；第 4 点在“打开侧滑 + 用 turtlesim 观察”时会以“视觉不一致”的形式重新出现，
> 但这是 turtlesim 的模型限制，不是控制器逻辑本身的 bug。

四个原因叠加：

1. **死推算 vs 真实位置不一致** ⚠️ **未修复（架构级）**
   sim_bridge 的 yaw 和 controller 的 yaw 都从 `/sim_imu.angular_velocity` 积分，但 controller 总是滞后一个调度周期使用，长期会漂移。约束下无法获取真值修正，只能靠 §8.4 提升积分精度来减缓。

2. **`heading_ki=0.1` 默认开着** ✅ **已修复（步骤 3：`heading_ki=0`）**
   原本未到目标前积分项一直累积，稍有稳态偏差就把 torque 推到限幅 → 方向像被卡住。关掉积分后不再有 windup。

3. **`heading_kd=2.0` 偏大** ✅ **已修复（步骤 3：`heading_kd=0.2`）**
   原本对噪声敏感，瞬时摆头引发反向大扭矩 → 抽搐式转向。减小后转向平顺。

4. **`turtlesim_cmd_vel_bridge` 把 `velocity_y` 丢了**（`turtlesim_cmd_vel_bridge.py:48-58`）⚠️ **模型限制**
   - 当 sim_bridge 允许侧滑（`velocity_y` 非 0）时，turtlesim 仍然只会显示 `(vx, ω)` 的“无侧滑”运动。
   - 这会造成“真值/死推算轨迹”和“乌龟轨迹”不一致。
   - 解决手段不是改控制器，而是**换用 Pygame 真值可视化**（`pygame_visualizer` + `/sim_ground_truth`）。

✅ 已落地的步骤 3（`heading_ki=0`、`heading_kd=0.2`、`heading_kp=2.5`、gating=0.3）解决了 ②③ 里的第 2、3 点（控制器本身的“转向过激/积分 windup”）。
第 4 点属于 turtlesim 展示层面的限制，现通过步骤 4 的 `/sim_ground_truth` + `pygame_visualizer` 来避免“看错了就以为是控制器 bug”。

**只剩根因 1（死推算长期漂移）是架构层面的问题，PID 调参修不了**——这正是 §8.4 / §8.5 后续要做的。

---

## 7. 一句话总结

> **controller 闭着眼睛凭 DVL/IMU 积分位姿、用 4 组 PID 算力矩；sim_bridge 收力矩做物理积分发回 DVL/IMU；如果用 Pygame 方案，就直接显示 sim_bridge 的真值 `/sim_ground_truth`；如果用 turtlesim 方案，则是把 (vx, ω) 喂给 turtlesim 积分画海龟（并且会丢掉 vy）。**

因此：链路中并不存在“controller 死推算”与“turtlesim 画布位置”的运行时对齐机制；需要看真实轨迹时应以 `/sim_ground_truth` 为准。

---

## 8. 修复方向（受硬约束限制）

### 8.0 项目三条硬约束（先把红线划清楚）

本仿真有三条**不可越过**的设计约束，所有修复方案都必须满足：

1. **控制闭环禁止使用绝对位置**
   `sim_bridge` 可以发布 `/sim_ground_truth`（世界坐标真值）用于可视化/调试对照；
   但控制节点（`control_node`）**不能**把它当作闭环反馈输入。
   控制闭环仍然只能使用机器人坐标系下的 DVL（$v_x, v_y$）和 IMU（$a_x, a_y, \omega$）数据。
2. **强制死推算**
   控制节点只能通过订阅 `/sim_dvl` 和 `/sim_imu` 来自己积分推算当前位置。
3. **底层驱动控制**
   控制节点必须输出前向推力（Thrust）和绕轴扭矩（Torque）作为控制指令，**不能直接发 `cmd_vel`**。

#### 🚫 因此下面这些路被堵死了（不要再想）：
- ~~让 controller 直接订阅 `/sim_ground_truth` / `nav_msgs/Odometry` 真值来闭环~~ — 违反约束 1、2
- ~~让 controller 订阅 `/turtle1/pose`（turtlesim 自带真值）来修正死推算~~ — 违反约束 1、2
- ~~让 controller 直接发 `/turtle1/cmd_vel` 跳过 `sim_bridge`~~ — 违反约束 3
- ~~在 sim_bridge → controller 之间加任何 (x, y) 反馈通道~~ — 违反约束 1

#### ✅ 因此真正能下手的只剩"约束之内的修复"，分四类：

---

### 8.1 起点对齐（一次性初始化，不算闭环反馈，合规）

这是最低成本的修复，纯粹改常量。

**问题**：controller 起点 (0, 0, 0) ≠ turtlesim 起点 (5.544, 5.544, 0)，目标 (5, 5) 在 controller 眼里要走 7m，乌龟视觉上却是从 (5.544, 5.544) 出发走 7m，方向也是 controller 自己的 yaw=0 方向（即体坐标系 +X 轴）。

**做法**：
- 把 `controller.py:208-210` 的 `self.x, self.y, self.yaw` 初始化为 turtlesim 的起点（可以做成 ROS 参数 `init_x, init_y, init_yaw`，默认 5.544, 5.544, 0）。
- 把 `sim_bridge` 的初始 `(x, y, yaw)` 同步改成同样的值（虽然 sim_bridge 的 x/y 没人用，但日志看起来会一致）。
- 这只是把"以乌龟为原点"换成"以画布原点"，**不构成运行时反馈**，不违反约束。

→ 修完之后，`/set_target {x:2, y:8}` 的语义会从"相对乌龟起点的 (2,8)"变成"画布的 (2,8)"，跟人眼直觉对上了。

---

### 8.2 侧滑与可视化选择（合规）

**现状**：sim_bridge 已解除非完整约束，`body_vy` 会真实积分，因此 DVL 的 `velocity_y` 可能非 0。

**结论**：
- 想观察侧滑/甩尾/漂移，请使用 `/sim_ground_truth` + `pygame_visualizer`（真值轨迹）。
- 如果你用 turtlesim 方案，`velocity_y` 必然丢弃，因此乌龟轨迹无法表达侧滑；用它评估“轨迹是否正确”会产生误判。

---

### 8.3 行为参数默认值（纯配置，合规）

- **关掉自动画圆**：把 `auto_circle_on_arrival` 和 `auto_circle_on_timeout` 默认改成 `false`，到点就停。
- **航向 PID 降激进**：起步用 `heading_kp=2.5, heading_ki=0, heading_kd=0.2`（教程 8.5 节的推荐值）。
- **gating 阈值收紧**：把 `heading_gating_threshold_rad` 从 1.0（57°）调到 0.3（17°）左右，强制更早进入"原地对准"状态，蛇形会显著减弱。

这一组改完就能消掉「初始绕圈」和大部分蛇形，**不动任何代码逻辑**。

---

### 8.4 改善死推算精度（只动 controller 内部数学，合规）

死推算本身就是用 DVL+IMU 积分，完全在约束允许范围内，可以优化它的数值精度：

- **欧拉 → 中点法 / RK2**：当前 `_dead_reckoning()` 用最简单的前向欧拉（`x += vx*dt`），改成中点法可以把单步误差从 O(dt²) 降到 O(dt³)。
- **传感器时间戳对齐**：现在 controller 永远用"最新缓存"的 DVL/IMU，没有时间戳同步。可以给 `DvlData / ImuData` 加 `header.stamp`，controller 用与当前 tick 时间戳最接近的那一帧。
- **IMU 一阶低通**：在使用 `angular_velocity` 前加一个低通滤波，避免 D 项被噪声放大（不过 sim_bridge 现在没注噪声，等真机才有用）。

---

### 8.5 Phase 0 控制策略改进（只改 controller 的控制律，合规）

最关键的"走不直"问题，根因是控制律本身可以更稳：

- **"移动目标"问题**：`desired_yaw = atan2(target_y - y, target_x - x)` 每个 tick 都重算 —— 乌龟一边走 y 一边变，desired_yaw 也跟着变，导致越接近目标摆得越厉害。
  - **修法**：进入 Phase 0 时一次性算出 `desired_yaw`，**冻结**，直到 dist_error > 某阈值才重算。或者在 dist_error < 1.0 m 之后冻结。
- **两段式逼近**：把 Phase 0 拆成两个子状态：
  1. `ALIGN`：thrust=0，只用 heading_pid 把 |angle_error| 拉到 < 0.1 rad
  2. `CRUISE`：heading_pid 输出做软限幅（torque 上限调小），velocity_pid 全力前进
  - 比同时跑两个 PID 稳得多。
- **速度自适应转向**：`heading_kp` 随当前速度递减（高速少打方向），低速时再允许大角度修正。

---

### 8.6 Phase 1（画圆）解耦优化（可选，合规）

画圆模式只用 `velocity` 和 `angular_velocity` 两组 PID，跟 Phase 0 完全独立，可以单独按教程 8.5 节的方法调，互不影响。**目前不是主要痛点**，主要痛点都集中在 Phase 0。

---

### 8.7 优先级建议

如果按"性价比"排序，建议这样推进：

| 步骤 | 改动 | 改哪里 | 预期效果 | 状态 |
|---|---|---|---|---|
| 1 | 起点对齐（8.1）+ 关闭 auto_circle（8.3） | 改默认参数 | 消掉"初始绕圈"假象 | ✅ 已实施 |
| 2 | sim_bridge 解除侧滑约束（8.2） | `bridge_node.py` | 更真实的转弯漂移（侧滑出现） | ✅ 已实施 |
| 3 | PID 重调 + gating 收紧（8.3） | 改默认 PID 参数 | 蛇形大幅缓解 | ✅ 已实施 |
| 4 | 发布真值 + Pygame 可视化（链路图 方案 A） | sim_bridge 包 | 侧滑/轨迹可直观看到 | ✅ 已实施 |
| 5 | desired_yaw 冻结（8.5 第 1 条） | `move_to_target()` 内 | 消掉接近目标时的摆动 | ⬜ 待做 |
| 6 | 两段式逼近（8.5 第 2 条） | 状态机加一个子状态 | 走直线 + 稳定到点 | ⬜ 待做 |

✅ **前四步已落地**，现在已经能"基本走直线 + 到点停下"，并且能用 Pygame 直观看到真值轨迹与侧滑。
第 5、6 步是控制律层面的重构，留到要做"画 8 字"或"路径跟踪"等更复杂任务时再做。
