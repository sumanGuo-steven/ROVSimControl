# ROS2 水下机器人 PID 定深控制系统 - 架构计划

## 一、项目现状分析

### 已有文件
| 文件 | 状态 | 说明 |
|------|------|------|
| [`package.xml`](package.xml) | ✅ 已有依赖 | 已声明 `rclpy`、`std_msgs` 依赖 |
| [`setup.py`](setup.py) | ❌ 需修改 | `entry_points.console_scripts` 为空，需注册节点 |
| [`setup.cfg`](setup.cfg) | ✅ 已完成 | 路径配置正确 |
| [`rov_pid_sim/__init__.py`](rov_pid_sim/__init__.py) | ✅ 已完成 | 空的 init 文件 |
| `rov_pid_sim/param_publisher.py` | ❌ 需创建 | 命令下发节点 |
| `rov_pid_sim/pid_controller.py` | ❌ 需创建 | PID 控制器与物理仿真节点 |

---

## 二、系统架构设计

### 2.1 节点通信拓扑

```mermaid
graph LR
    A[terminal input] -->|Kp Ki Kd TargetDepth| B[param_publisher]
    B -->|Float64MultiArray /pid_command| C[pid_controller]
    C -->|Float64 /current_depth| D[rqt_plot]
    C -->|Float64 /current_depth| E[logging/monitor]
```

### 2.2 数据流说明

| 话题 | 方向 | 消息类型 | 数据格式 |
|------|------|----------|----------|
| `/pid_command` | param_publisher → pid_controller | `Float64MultiArray` | `[Kp, Ki, Kd, TargetDepth]` |
| `/current_depth` | pid_controller → (外部) | `Float64` | 当前深度值 |

### 2.3 PID 控制仿真循环 (50Hz)

```mermaid
flowchart TD
    A[Timer触发 dt=0.02] --> B{is_active?}
    B -->|No| Z[跳过本次回调]
    B -->|Yes| C[计算误差 error = Target - depth]
    C --> D[更新积分项 integral += error * dt]
    D --> E[积分限幅 Anti-windup]
    E --> F[计算PID输出 F = Kp*e + Ki*I + Kd*d/dt]
    F --> G[推力限幅 min_thrust ~ max_thrust]
    G --> H[计算加速度 a = F - kv*v - f / m]
    H --> I[更新速度 v = v + a * dt]
    I --> J[更新深度 depth = depth + v * dt]
    J --> K[发布 /current_depth]
    K --> L[保存 last_error = error]
```

---

## 三、待完成任务清单

### 任务 1: 修改 setup.py 注册节点
**文件:** [`setup.py`](setup.py:25)

在 `entry_points.console_scripts` 中添加：
```python
entry_points={
    'console_scripts': [
        'param_publisher = rov_pid_sim.param_publisher:main',
        'pid_controller = rov_pid_sim.pid_controller:main',
    ],
},
```

### 任务 2: 创建 param_publisher.py
**文件:** `rov_pid_sim/param_publisher.py`

**类结构：**
```
class ParamPublisher(Node):
    __init__:
        - 创建 Publisher: /pid_command (Float64MultiArray), queue=10
        - 创建后台守护线程 running user_input_loop()

    user_input_loop: (在 daemon thread 中运行)
        - while rclpy.is_shutdown() == False:
            - input() 获取用户输入
            - 解析 4 个浮点数 (Kp, Ki, Kd, TargetDepth)
            - try-except 捕获格式错误
            - 发布 Float64MultiArray 消息
            - logger.info 打印发送内容

main:
    - rclpy.init()
    - 创建节点实例
    - try: rclpy.spin(node)
    - except KeyboardInterrupt: pass
    - finally: node.destroy_node(); rclpy.shutdown()
```

**关键实现要点：**
- `threading.Thread(target=self.user_input_loop, daemon=True)` 确保主线程退出时线程自动终止
- 输入解析使用 `float()` 转换，捕获 `ValueError`
- 日志：收到输入时打印 Info，格式错误时打印 Error

### 任务 3: 创建 pid_controller.py
**文件:** `rov_pid_sim/pid_controller.py`

**类结构：**
```
class PIDController(Node):
    __init__:
        # 通信接口
        - Subscriber: /pid_command (Float64MultiArray)
        - Publisher: /current_depth (Float64)

        # 物理参数常量
        - m = 10.0, kv = 1.0, f = 1.0

        # 运动状态
        - depth = 0.0, v = 0.0, a = 0.0

        # PID 参数 (默认值)
        - Kp = 0.0, Ki = 0.0, Kd = 0.0
        - TargetDepth = 20.0

        # PID 状态
        - last_error = 0.0, integral = 0.0

        # 控制器限制
        - max_thrust = 50.0, min_thrust = -50.0
        - integral_limit = 20.0

        # 仿真启动锁
        - is_active = False

        # Timer: 50Hz (0.02s)
        - create_timer(0.02, self.timer_callback)

    command_callback: (Subscriber 回调)
        - 解析 msg.data: Kp, Ki, Kd, TargetDepth
        - 更新 self.Kp, self.Ki, self.Kd, self.TargetDepth
        - 设置 self.is_active = True (首次激活)
        - logger.info 打印接收到的参数

    timer_callback: (50Hz 仿真循环)
        - if not self.is_active: return
        - error = TargetDepth - depth
        - integral += error * dt; 限幅 integral_limit
        - derivative = (error - last_error) / dt
        - F = Kp*error + Ki*integral + Kd*derivative
        - F = clamp(F, min_thrust, max_thrust)
        - a = (F - kv*v - f) / m
        - v += a * dt
        - depth += v * dt
        - 发布 depth 到 /current_depth
        - last_error = error  # 绝对不能遗漏

main:
    - rclpy.init()
    - 创建节点实例
    - try: rclpy.spin(node)
    - except KeyboardInterrupt: pass
    - finally: node.destroy_node(); rclpy.shutdown()
```

**关键实现要点：**
- `is_active = False` 防止初始静态阻力导致深度漂移
- 积分抗饱和：`integral = max(-integral_limit, min(integral, integral_limit))`
- 推力限幅：`F = max(min_thrust, min(F, max_thrust))`
- Timer 回调中禁止高频打印，仅在收到新参数时打印

---

## 四、物理公式汇总

| 公式 | 表达式 |
|------|--------|
| PID 输出力 | $F = K_p \cdot e + K_i \cdot \int e\,dt + K_d \cdot \frac{de}{dt}$ |
| 推力限幅 | $F_{clamped} = \text{clamp}(F, -50, 50)$ |
| 积分限幅 | $I_{clamped} = \text{clamp}(I, -20, 20)$ |
| 加速度 | $a = \frac{F - k_v \cdot v - f}{m}$ |
| 速度更新 | $v_{new} = v + a \cdot dt$ |
| 深度更新 | $depth_{new} = depth + v \cdot dt$ |

---

## 五、代码规范要求

1. **面向对象**: 继承 `Node` 类，变量在 `__init__` 中按类别归组
2. **日志规范**: Timer 回调禁止高频打印，仅在收到新参数或初始化时打印 Info
3. **异常处理**: input() 解析使用 try-except，rclpy 使用 KeyboardInterrupt 处理
4. **线程安全**: param_publisher 使用 daemon thread，确保 Ctrl+C 时干净退出
4. **极高的可读性**：要求设计规范 详细的注释 尽量简单的代码逻辑 确保可读性。
