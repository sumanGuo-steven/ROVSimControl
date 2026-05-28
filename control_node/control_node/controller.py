#!/usr/bin/env python3
"""
control_node/controller.py —— Mini ROV 控制节点。

功能：
  1. 订阅 /sim_dvl (DvlData) 和 /sim_imu (ImuData)，缓存最新传感器数据。
  2. 50Hz 定时器驱动：
     - 死推算 (Dead Reckoning)：积分 IMU 角速度更新 yaw，
       将 DVL 体速度通过 yaw 旋转到世界坐标系，积分更新 x, y。
     - 控制解算：根据状态机选择 move_to_target / cruise_control /
       circular_trajectory，计算 thrust / torque。
  3. 发布 /sim_thrust (ThrustTorque) 控制指令。
  4. 内置 4 组 PID 控制器（航向/距离/速度/角速度），
     全部增益通过 ROS param 动态可调，带 Anti-Windup 和输出限幅。
  5. 状态机：
     - PHASE 0: MOVE_TO_TARGET → (5.0, 5.0)，到达后切换
     - PHASE 1: CIRCULAR → v=1.0 m/s, ω=0.5 rad/s，持续运行
"""

import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from custom_msgs.msg import DvlData, ImuData, ThrustTorque
from custom_msgs.srv import SetTarget


# =============================================================================
# PID 控制器类（带 Anti-Windup 和输出限幅）
# =============================================================================
class PID:
    """离散 PID 控制器。

    Attributes:
        kp, ki, kd: 比例、积分、微分增益。
        output_min, output_max: 输出限幅（用于限幅和 Anti-Windup）。
        dt: 控制周期 (s)，用于积分和微分计算。
    """

    def __init__(
        self,
        kp: float = 1.0,
        ki: float = 0.0,
        kd: float = 0.0,
        output_min: float = -float('inf'),
        output_max: float = float('inf'),
        dt: float = 0.02,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.dt = dt

        # 内部状态
        self._integral = 0.0   # 积分项累积
        self._prev_error = 0.0 # 上一拍误差，用于微分计算

    def reset(self):
        """重置积分项和上一拍误差（切换控制模式时调用）。"""
        self._integral = 0.0
        self._prev_error = 0.0

    def update(self, error: float) -> float:
        """根据当前误差计算 PID 输出。

        Args:
            error: 当前误差 = 期望值 - 实际值。

        Returns:
            限幅后的 PID 输出。
        """
        # 比例项
        p_term = self.kp * error

        # 积分项（梯形积分）
        self._integral += error * self.dt

        # 微分项（后向差分，对误差微分）
        d_term = self.kd * (error - self._prev_error) / self.dt
        self._prev_error = error

        # 原始输出
        raw = p_term + self.ki * self._integral + d_term

        # 限幅 + Anti-Windup：仅当输出未饱和时累加积分，
        # 若输出已饱和且积分项与误差同方向（继续推离限幅方向），
        # 则回退本次积分累积。
        output = max(self.output_min, min(self.output_max, raw))

        if raw != output:
            # 输出被限幅 —— Anti-Windup：回退积分项，防止饱和
            if (raw > self.output_max and error > 0) or \
               (raw < self.output_min and error < 0):
                self._integral -= error * self.dt

        return output


class AnglePID(PID):
    """PID variant for angular errors in [-pi, pi].

    The derivative term uses the wrapped angular difference to avoid 2π jumps
    when the error crosses the -π/π boundary.
    """

    @staticmethod
    def _wrap(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def update(self, error: float) -> float:
        # 比例项
        p_term = self.kp * error

        # 积分项
        self._integral += error * self.dt

        # 微分项：使用角度环绕差
        d_error = self._wrap(error - self._prev_error)
        d_term = self.kd * d_error / self.dt
        self._prev_error = error

        raw = p_term + self.ki * self._integral + d_term
        output = max(self.output_min, min(self.output_max, raw))

        if raw != output:
            if (raw > self.output_max and error > 0) or \
               (raw < self.output_min and error < 0):
                self._integral -= error * self.dt

        return output


# =============================================================================
# 控制节点主类
# =============================================================================
class ControllerNode(Node):
    """Mini ROV 控制节点：死推算 + 状态机调度 + PID 控制。"""

    # =========================================================================
    # 物理与控制常量
    # =========================================================================
    DT = 0.02                # 50Hz 控制周期 (s)
    ARRIVE_DIST_THRESH = 0.3 # 到达目标距离阈值 (m)
    ARRIVE_SPEED_THRESH = 0.1 # 到达目标速度阈值 (m/s)
    ARRIVE_TIMEOUT = 60.0    # 到达超时 (s)

    # =========================================================================
    # 输出限幅
    # =========================================================================
    THRUST_MIN = -50.0
    THRUST_MAX = 50.0
    TORQUE_MIN = -20.0
    TORQUE_MAX = 20.0

    # =========================================================================
    # 画圆轨迹默认参数
    # =========================================================================
    DEFAULT_CIRCLE_VEL = 1.0    # 线速度 (m/s)
    DEFAULT_CIRCLE_YAW_RATE = 0.5  # 角速度 (rad/s)

    def __init__(self):
        super().__init__('controller_node')

        # =====================================================================
        # 行为参数
        #   到达/超时后是否自动切到画圆。默认关闭：到点即停，便于调试与对齐
        #   人眼直觉。需要画圆时显式 `ros2 service call /set_mode … data: true`。
        # =====================================================================
        self.declare_parameter('auto_circle_on_arrival', False)
        self.declare_parameter('auto_circle_on_timeout', False)

        # 去目标点控制策略：是否在航向偏差较大时抑制前向推力。
        # 默认开启，可显著减少“边猛冲边打方向导致绕圈/画 8”的情况。
        self.declare_parameter('use_heading_thrust_gating', True)
        # 当 |angle_error| > 阈值时，将前向推力缩放为 0（原地对准后再前进）。
        # 收紧到 0.3 rad (~17°)，让小车更早进入“先对准再走”的状态。
        self.declare_parameter('heading_gating_threshold_rad', 0.3)

        # =====================================================================
        # 死推算起点（与 sim_bridge / turtlesim 画布对齐）
        #   默认 (5.544, 5.544, 0) 与 turtlesim 起点重合，使
        #   /set_target {x, y} 的语义直接对应画布坐标。
        # =====================================================================
        self.declare_parameter('init_x', 5.544)
        self.declare_parameter('init_y', 5.544)
        self.declare_parameter('init_yaw', 0.0)

        # MOVE_TO_TARGET 的前向控制：推荐用“距离 → 期望速度 → 速度 PID”。
        # 这样能在接近目标时自动降速并刹停，满足到达判据中的 speed 阈值。
        # 若想回退到旧逻辑（距离 PID 直接输出 thrust），设为 false。
        self.declare_parameter('use_velocity_control_in_move_to_target', True)
        self.declare_parameter('move_to_target_max_speed', 1.0)
        self.declare_parameter('move_to_target_speed_gain', 0.6)

        # =====================================================================
        # 声明 ROS 参数（PID 增益，4 组 × 3 参数 = 12 个）
        # =====================================================================
        # 航向 PID 默认值取自 8.3 节推荐：降比例、关积分、减微分，
        # 配合 gating_threshold=0.3 让转向不再过激。
        self._declare_pid_params('heading', 2.5, 0.0, 0.2)
        self._declare_pid_params('distance', 10.0, 0.05, 1.0)
        self._declare_pid_params('velocity', 25.0, 0.5, 3.0)
        self._declare_pid_params('angular_velocity', 5.0, 0.2, 1.0)

        # =====================================================================
        # 创建 4 组 PID 控制器
        # =====================================================================
        self._heading_pid = self._make_pid('heading', -self.TORQUE_MAX, self.TORQUE_MAX)
        self._distance_pid = self._make_pid('distance', -self.THRUST_MAX, self.THRUST_MAX)
        self._velocity_pid = self._make_pid('velocity', -self.THRUST_MAX, self.THRUST_MAX)
        self._angvel_pid = self._make_pid(
            'angular_velocity', -self.TORQUE_MAX, self.TORQUE_MAX
        )

        # =====================================================================
        # 死推算状态（绝对位姿）—— 由 init_x / init_y / init_yaw 参数初始化，
        # 默认与 turtlesim 画布起点对齐
        # =====================================================================
        self.x = float(self.get_parameter('init_x').value)
        self.y = float(self.get_parameter('init_y').value)
        self.yaw = float(self.get_parameter('init_yaw').value)

        # =====================================================================
        # 最新传感器数据缓存
        # =====================================================================
        self._dvl_data = None   # 最新 DvlData 消息
        self._imu_data = None   # 最新 ImuData 消息

        # =====================================================================
        # 状态机
        #   phase 0: MOVE_TO_TARGET  → target=(5.0, 5.0)
        #   phase 1: CIRCULAR        → 持续画圆
        # =====================================================================
        self._phase = 0
        self._target_x = 5.0
        self._target_y = 5.0
        self._phase_start_time = 0.0  # 进入当前 phase 的时刻 (s)

        # =====================================================================
        # 订阅 /sim_dvl 和 /sim_imu
        # =====================================================================
        self.dvl_sub = self.create_subscription(
            DvlData, '/sim_dvl', self._dvl_callback, 10
        )
        self.imu_sub = self.create_subscription(
            ImuData, '/sim_imu', self._imu_callback, 10
        )

        # =====================================================================
        # 发布 /sim_thrust
        # =====================================================================
        self.thrust_pub = self.create_publisher(ThrustTorque, '/sim_thrust', 10)

        # =====================================================================
        # Service: /set_target (custom_msgs/SetTarget)
        #   动态下发目标坐标，并强制切回 Phase 0: MOVE_TO_TARGET
        # =====================================================================
        self.set_target_srv = self.create_service(
            SetTarget,
            '/set_target',
            self._set_target_callback,
        )

        # =====================================================================
        # Service: /set_mode (std_srvs/SetBool)
        #   - data=false → Phase 0: MOVE_TO_TARGET
        #   - data=true  → Phase 1: CIRCULAR
        # =====================================================================
        self.set_mode_srv = self.create_service(
            SetBool,
            '/set_mode',
            self._set_mode_callback,
        )

        # =====================================================================
        # 50Hz 控制定时器
        # =====================================================================
        self.timer = self.create_timer(self.DT, self._control_loop)
        self._phase_start_time = self.get_clock().now().nanoseconds * 1e-9

        self.get_logger().info(
            'controller_node 已启动 —— 控制节点就绪 '
            '| 初始阶段: MOVE_TO_TARGET (5.0, 5.0)'
        )

    def _set_target_callback(
        self,
        request: SetTarget.Request,
        response: SetTarget.Response,
    ) -> SetTarget.Response:
        self._target_x = float(request.x)
        self._target_y = float(request.y)

        # 强制切回 Phase 0，并重置进入 Phase 的时间戳和 PID 状态
        self._switch_phase(0)

        response.success = True
        response.message = 'Target updated, moving to new position.'
        return response

    def _set_mode_callback(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        if request.data:
            self._switch_phase(1)
            response.success = True
            response.message = 'Switched to CIRCULAR.'
            return response

        self._switch_phase(0)
        response.success = True
        response.message = (
            f'Switched to MOVE_TO_TARGET, '
            f'target=({self._target_x:.2f}, {self._target_y:.2f}).'
        )
        return response

    # =========================================================================
    # 参数声明辅助方法
    # =========================================================================

    def _declare_pid_params(self, name: str, kp: float, ki: float, kd: float):
        """声明一组 PID 的三个增益参数。"""
        self.declare_parameter(f'{name}_kp', kp)
        self.declare_parameter(f'{name}_ki', ki)
        self.declare_parameter(f'{name}_kd', kd)

    def _read_pid_params(self, name: str) -> tuple[float, float, float]:
        """读取一组 PID 三个增益的最新参数值。"""
        kp = self.get_parameter(f'{name}_kp').value
        ki = self.get_parameter(f'{name}_ki').value
        kd = self.get_parameter(f'{name}_kd').value
        return kp, ki, kd

    def _make_pid(self, name: str, out_min: float, out_max: float) -> PID:
        """工厂方法：用当前参数创建 PID 实例。"""
        kp, ki, kd = self._read_pid_params(name)
        if name == 'heading':
            return AnglePID(kp, ki, kd, out_min, out_max, self.DT)
        return PID(kp, ki, kd, out_min, out_max, self.DT)

    def _refresh_pid_params(self):
        """每个控制周期检查并刷新 PID 参数（从 ROS param 同步）。"""
        for name, pid, out_min, out_max in [
            ('heading', self._heading_pid, -self.TORQUE_MAX, self.TORQUE_MAX),
            ('distance', self._distance_pid, -self.THRUST_MAX, self.THRUST_MAX),
            ('velocity', self._velocity_pid, -self.THRUST_MAX, self.THRUST_MAX),
            ('angular_velocity', self._angvel_pid, -self.TORQUE_MAX, self.TORQUE_MAX),
        ]:
            kp, ki, kd = self._read_pid_params(name)
            pid.kp = kp
            pid.ki = ki
            pid.kd = kd
            pid.output_min = out_min
            pid.output_max = out_max

    # =========================================================================
    # 传感器回调（仅缓存最新数据，不在此处积分）
    # =========================================================================

    def _dvl_callback(self, msg: DvlData):
        """缓存最新的 DVL 数据（体坐标系速度）。"""
        self._dvl_data = msg

    def _imu_callback(self, msg: ImuData):
        """缓存最新的 IMU 数据（角速度 + 线性加速度）。"""
        self._imu_data = msg

    # =========================================================================
    # 死推算 (Dead Reckoning)
    # =========================================================================

    def _dead_reckoning(self):
        """
        利用缓存的传感器数据，执行一步欧拉积分更新位姿。

        - yaw: 积分 IMU 角速度
        - x, y: 将 DVL 体坐标系速度通过 yaw 旋转矩阵转换到世界坐标系，
                积分得到世界坐标位移。
        - IMU 线性加速度暂不使用。
        """
        # 若传感器数据尚未到达，跳过积分
        if self._dvl_data is None or self._imu_data is None:
            return

        dt = self.DT

        # ------------------------------------------------------------------
        # 1. 积分 yaw：yaw += ω * dt
        # ------------------------------------------------------------------
        self.yaw += self._imu_data.angular_velocity * dt

        # ------------------------------------------------------------------
        # 2. DVL 体速度 → 世界速度（绕 Z 轴旋转 yaw 弧度）
        #
        #    world_vx = body_vx * cos(yaw) - body_vy * sin(yaw)
        #    world_vy = body_vx * sin(yaw) + body_vy * cos(yaw)
        # ------------------------------------------------------------------
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        world_vx = (
            self._dvl_data.velocity_x * cos_yaw
            - self._dvl_data.velocity_y * sin_yaw
        )
        world_vy = (
            self._dvl_data.velocity_x * sin_yaw
            + self._dvl_data.velocity_y * cos_yaw
        )

        # ------------------------------------------------------------------
        # 3. 积分世界坐标位移：x += world_vx * dt, y += world_vy * dt
        # ------------------------------------------------------------------
        self.x += world_vx * dt
        self.y += world_vy * dt

    # =========================================================================
    # 辅助方法
    # =========================================================================

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """将角度归一化到 [-π, π] 区间。"""
        return math.atan2(math.sin(angle), math.cos(angle))

    def _speed_norm(self) -> float:
        """返回当前 DVL 体坐标系速度范数 (m/s)。"""
        if self._dvl_data is None:
            return 0.0
        return math.sqrt(
            self._dvl_data.velocity_x ** 2 + self._dvl_data.velocity_y ** 2
        )

    # =========================================================================
    # PID 控制方法
    # =========================================================================

    def move_to_target(self, target_x: float, target_y: float) -> ThrustTorque:
        """
        定点移动控制：航向 PID（对准目标） + 距离 PID（靠近目标）。

        角度误差通过 _normalize_angle 归一化到 [-π, π]。

        Args:
            target_x, target_y: 目标世界坐标 (m)。

        Returns:
            ThrustTorque 消息（thrust 由距离 PID 计算，torque 由航向 PID 计算）。
        """
        # 距离误差（世界坐标系下的欧几里得距离）
        dist_error = math.sqrt(
            (target_x - self.x) ** 2 + (target_y - self.y) ** 2
        )

        # 期望航向角：从当前位置指向目标点的方向
        desired_yaw = math.atan2(
            target_y - self.y,
            target_x - self.x,
        )

        # 角度误差（归一化到 [-π, π]）
        angle_error = self._normalize_angle(desired_yaw - self.yaw)

        # 航向 PID → torque
        torque = self._heading_pid.update(angle_error)

        use_gating = bool(self.get_parameter('use_heading_thrust_gating').value)
        threshold = float(self.get_parameter('heading_gating_threshold_rad').value)
        gating_active = use_gating and abs(angle_error) > threshold

        # 前向控制策略：
        #   - 新逻辑（默认）：距离 → 期望速度，再用速度 PID 控制 thrust
        #     可自动减速并输出反向 thrust 刹车。
        #   - 旧逻辑：距离 PID 直接输出 thrust（不一定能刹停）。
        if bool(self.get_parameter('use_velocity_control_in_move_to_target').value):
            max_speed = float(self.get_parameter('move_to_target_max_speed').value)
            speed_gain = float(self.get_parameter('move_to_target_speed_gain').value)

            desired_speed = max(0.0, min(max_speed, speed_gain * dist_error))
            if gating_active:
                desired_speed = 0.0

            current_speed = self._speed_norm()
            speed_error = desired_speed - current_speed
            thrust = self._velocity_pid.update(speed_error)
        else:
            thrust = self._distance_pid.update(dist_error)
            if gating_active:
                thrust = 0.0

        msg = ThrustTorque()
        msg.thrust = thrust
        msg.torque = torque
        return msg

    def cruise_control(self, target_velocity: float) -> ThrustTorque:
        """
        定速巡航控制：速度 PID 维持恒定速率，torque = 0。

        反馈信号为 DVL 体坐标系速度范数 sqrt(vx² + vy²)。

        Args:
            target_velocity: 期望巡航速率 (m/s)。

        Returns:
            ThrustTorque 消息（thrust 由速度 PID 计算，torque = 0）。
        """
        current_speed = self._speed_norm()
        speed_error = target_velocity - current_speed

        thrust = self._velocity_pid.update(speed_error)

        msg = ThrustTorque()
        msg.thrust = thrust
        msg.torque = 0.0
        return msg

    def circular_trajectory(
        self, target_velocity: float, target_yaw_rate: float
    ) -> ThrustTorque:
        """
        画圆轨迹控制：速度 PID 维持恒定线速度 + 角速度 PID 维持恒定角速度。

        Args:
            target_velocity: 期望线速率 (m/s)。
            target_yaw_rate: 期望角速度 (rad/s)。

        Returns:
            ThrustTorque 消息。
        """
        # 速度 PID — 反馈为 DVL 速度范数
        current_speed = self._speed_norm()
        speed_error = target_velocity - current_speed
        thrust = self._velocity_pid.update(speed_error)

        # 角速度 PID — 反馈为 IMU 角速度
        current_omega = (
            self._imu_data.angular_velocity if self._imu_data is not None else 0.0
        )
        omega_error = target_yaw_rate - current_omega
        torque = self._angvel_pid.update(omega_error)

        msg = ThrustTorque()
        msg.thrust = thrust
        msg.torque = torque
        return msg

    # =========================================================================
    # 状态机调度
    # =========================================================================

    def _check_arrival(self) -> bool:
        """
        检查是否到达目标点。

        条件：
          1. 距离误差 < ARRIVE_DIST_THRESH
          2. 当前速度 < ARRIVE_SPEED_THRESH
        """
        dist = math.sqrt(
            (self._target_x - self.x) ** 2 + (self._target_y - self.y) ** 2
        )
        return dist < self.ARRIVE_DIST_THRESH and self._speed_norm() < self.ARRIVE_SPEED_THRESH

    def _check_timeout(self) -> bool:
        """检查当前阶段是否超时。"""
        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self._phase_start_time
        return elapsed > self.ARRIVE_TIMEOUT

    def _switch_phase(self, new_phase: int):
        """切换状态机阶段，重置 PID 积分项和时间戳。"""
        self._phase = new_phase
        self._phase_start_time = self.get_clock().now().nanoseconds * 1e-9

        # 重置所有 PID 控制器内部状态
        self._heading_pid.reset()
        self._distance_pid.reset()
        self._velocity_pid.reset()
        self._angvel_pid.reset()

    # =========================================================================
    # 主控制循环 (50Hz)
    # =========================================================================

    def _control_loop(self):
        """
        50Hz 定时器回调：
          1. 同步 ROS param 到 PID 实例
          2. 死推算更新位姿
          3. 状态机调度 → 调用对应的 PID 控制方法
          4. 发布 /sim_thrust
          5. 打印终端日志
        """
        # ------------------------------------------------------------------
        # 1. 刷新 PID 参数
        # ------------------------------------------------------------------
        self._refresh_pid_params()

        # ------------------------------------------------------------------
        # 2. 死推算
        # ------------------------------------------------------------------
        self._dead_reckoning()

        # ------------------------------------------------------------------
        # 3. 状态机调度
        # ------------------------------------------------------------------
        cmd = ThrustTorque()

        if self._phase == 0:
            # ----- 阶段 0：定点移动到 (5.0, 5.0) -----
            if self._check_arrival():
                if bool(self.get_parameter('auto_circle_on_arrival').value):
                    self.get_logger().info(
                        f'✅ 已到达目标 ({self._target_x}, {self._target_y})，'
                        f'切换至画圆轨迹模式 (v=1.0 m/s, ω=0.5 rad/s)'
                    )
                    self._switch_phase(1)
                else:
                    # 到点后停住：不自动进入画圆
                    cmd = ThrustTorque()
            elif self._check_timeout():
                if bool(self.get_parameter('auto_circle_on_timeout').value):
                    self.get_logger().warn(
                        f'⏰ 到达超时 ({self.ARRIVE_TIMEOUT}s)，'
                        f'强制切换至画圆轨迹模式'
                    )
                    self._switch_phase(1)
                else:
                    # 超时后停住：不自动进入画圆
                    cmd = ThrustTorque()
            else:
                cmd = self.move_to_target(self._target_x, self._target_y)

        if self._phase == 1:
            # ----- 阶段 1：画圆轨迹 -----
            cmd = self.circular_trajectory(
                self.DEFAULT_CIRCLE_VEL, self.DEFAULT_CIRCLE_YAW_RATE
            )

        # ------------------------------------------------------------------
        # 4. 发布 /sim_thrust
        # ------------------------------------------------------------------
        self.thrust_pub.publish(cmd)

        # ------------------------------------------------------------------
        # 5. 终端日志（50Hz 较频繁，使用 throttled info 避免刷屏）
        # ------------------------------------------------------------------
        yaw_deg = math.degrees(self.yaw)
        phase_label = 'MOVE_TO_TARGET' if self._phase == 0 else 'CIRCULAR'
        speed = self._speed_norm()
        self.get_logger().info(
            f'[{phase_label}] '
            f'位姿: X={self.x:+.3f}, Y={self.y:+.3f}, Yaw={yaw_deg:+.2f}° '
            f'| 速度={speed:.3f} m/s '
            f'| 指令: 推力={cmd.thrust:+.2f} N, 扭矩={cmd.torque:+.2f} Nm',
            throttle_duration_sec=1.0,  # 1 秒最多输出一次日志
        )


# =============================================================================
# 节点入口
# =============================================================================
def main(args=None):
    """节点入口：初始化 rclpy、创建 ControllerNode、进入 spin 循环。"""
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到键盘中断，正在关闭 controller_node ...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
