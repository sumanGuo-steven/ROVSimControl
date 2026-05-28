#!/usr/bin/env python3
"""
sim_bridge/bridge_node.py — Mini ROV 物理引擎桥梁节点.

功能：
  1. 订阅 /sim_thrust，获取前向推力(thrust)和绕轴旋转扭矩(torque)。
  2. 50Hz 定时器驱动欧拉积分，模拟水下机器人在流体阻力下的运动。
  3. 发布 /sim_dvl (DvlData) 和 /sim_imu (ImuData) 传感器仿真数据。
  4. 终端日志输出当前位姿和速度。

物理模型：
  - 质量 m=10 kg，转动惯量 I=5 kg·m²
  - 线性阻力系数 c=2.0，角速度阻尼系数 c_ang=1.0
  - 阻力公式：F_d = -c * v * |v|（方向与速度相反，大小正比于速度平方）
  - 推力仅作用于体坐标系 X 轴
  - 欧拉积分步长 dt=0.02s（50Hz）
"""

import math
import rclpy
from rclpy.node import Node
from custom_msgs.msg import ThrustTorque, DvlData, ImuData
from geometry_msgs.msg import Pose


class SimBridgeNode(Node):
    """物理引擎桥梁节点：接收推力/扭矩指令，模拟 ROV 运动并发布传感器数据."""

    # =========================================================================
    # 物理常量
    # =========================================================================
    MASS = 10.0          # 质量 (kg)
    INERTIA = 5.0        # 转动惯量 (kg·m²)
    DRAG_COEFF = 2.0     # 线性阻力系数 c
    ANG_DRAG_COEFF = 1.0  # 角速度阻尼系数 c_ang
    DT = 0.02            # 积分时间步长 (s)，对应 50Hz

    def __init__(self):
        super().__init__('sim_bridge_node')

        # ---------------------------------------------------------------------
        # 起点参数（默认与 turtlesim 画布起点 (5.544, 5.544) 对齐）
        # 这里的 x/y 仅用于日志输出，不会回灌给控制节点。
        # ---------------------------------------------------------------------
        self.declare_parameter('init_x', 5.544)
        self.declare_parameter('init_y', 5.544)
        self.declare_parameter('init_yaw', 0.0)

        # ---------------------------------------------------------------------
        # 机器人状态
        # ---------------------------------------------------------------------
        self.x = float(self.get_parameter('init_x').value)
        self.y = float(self.get_parameter('init_y').value)
        self.yaw = float(self.get_parameter('init_yaw').value)
        self.body_vx = 0.0  # 体坐标系 X 轴线速度 (m/s)
        self.body_vy = 0.0  # 体坐标系 Y 轴线速度 (m/s)（允许侧滑，参与积分）
        self.omega = 0.0    # 绕 Z 轴角速度 (rad/s)

        # ---------------------------------------------------------------------
        # 最新推力/扭矩指令（收到 /sim_thrust 消息时更新，默认 0）
        # ---------------------------------------------------------------------
        self.latest_thrust = 0.0  # 前向推力 (N)
        self.latest_torque = 0.0  # 旋转扭矩 (Nm)

        # ---------------------------------------------------------------------
        # 订阅 /sim_thrust
        # ---------------------------------------------------------------------
        self.thrust_sub = self.create_subscription(
            ThrustTorque,
            '/sim_thrust',
            self._thrust_callback,
            10  # QoS: 队列深度 10
        )

        # ---------------------------------------------------------------------
        # 发布 /sim_dvl 和 /sim_imu
        # ---------------------------------------------------------------------
        self.dvl_pub = self.create_publisher(DvlData, '/sim_dvl', 10)
        self.imu_pub = self.create_publisher(ImuData, '/sim_imu', 10)
        self.ground_truth_pub = self.create_publisher(Pose, '/sim_ground_truth', 10)

        # ---------------------------------------------------------------------
        # 50Hz 定时器：驱动物理积分和传感器数据发布
        # ---------------------------------------------------------------------
        self.timer = self.create_timer(self.DT, self._timer_callback)

        self.get_logger().info(
            'sim_bridge_node 已启动 —— 物理引擎桥梁节点就绪'
        )

    # =========================================================================
    # 回调函数
    # =========================================================================

    def _thrust_callback(self, msg: ThrustTorque):
        """
        接收 /sim_thrust 消息，仅存储最新 thrust / torque 值.

        采用"最新值"模式：控制端以任意频率发布指令，
        物理引擎以固定 50Hz 消费最新值进行积分。
        """
        self.latest_thrust = msg.thrust
        self.latest_torque = msg.torque

    def _timer_callback(self):
        """
        50Hz 定时器回调：执行一步欧拉积分并发布传感器数据.

        单步计算流程（详见物理模型注释）：
          1. 计算体坐标系下的流体阻力（线性 + 角速度）
          2. 计算体坐标系加速度（推力/质量 + 阻力/质量）
          3. 计算角加速度
          4. 欧拉积分更新体坐标系速度、角速度
          5. 积分更新偏航角
          6. 将体坐标系速度旋转到世界坐标系
          7. 积分更新世界坐标 (X, Y)
          8. 发布 /sim_dvl 和 /sim_imu
          9. 打印终端日志
        """
        thrust = self.latest_thrust
        torque = self.latest_torque
        dt = self.DT

        # ------------------------------------------------------------------
        # 步骤 1：计算流体阻力
        #
        # 线性阻力公式（体坐标系下分别作用于 X 和 Y 轴）：
        #   F_d = -c * v * |v|
        # 其中 c 为阻力系数，v * |v| 确保阻力大小正比于速度平方，
        # 方向始终与速度方向相反。
        #
        # 角速度阻尼公式（同样为平方阻尼）：
        #   τ_d = -c_ang * ω * |ω|
        # ------------------------------------------------------------------
        drag_fx = -self.DRAG_COEFF * self.body_vx * abs(self.body_vx)
        drag_fy = -self.DRAG_COEFF * self.body_vy * abs(self.body_vy)
        drag_torque = -self.ANG_DRAG_COEFF * self.omega * abs(self.omega)

        # ------------------------------------------------------------------
        # 步骤 2：计算体坐标系下的净加速度
        #
        # 推力仅作用于体坐标系 X 轴（向前方向）。
        # 体坐标系 Y 轴没有直接推力，仅受阻力影响。
        #
        #   body_ax = (thrust + F_dx) / m
        #   body_ay = (0     + F_dy) / m
        #
        # 这里发布的是净加速度（含阻力），模拟真实 IMU 行为。
        # ------------------------------------------------------------------
        body_ax = (thrust + drag_fx) / self.MASS
        body_ay = drag_fy / self.MASS

        # ------------------------------------------------------------------
        # 步骤 3：计算角加速度
        #
        #   α = (torque + τ_d) / I
        # ------------------------------------------------------------------
        alpha = (torque + drag_torque) / self.INERTIA

        # ------------------------------------------------------------------
        # 步骤 4：欧拉积分 —— 更新体坐标系速度和角速度
        #
        # 欧拉法是最简单的一阶数值积分方法：
        #   v(t + dt) = v(t) + a(t) * dt
        # ------------------------------------------------------------------
        self.body_vx += body_ax * dt
        self.body_vy += body_ay * dt
        self.omega += alpha * dt


        # ------------------------------------------------------------------
        # 步骤 5：积分更新偏航角 (Yaw)
        # ------------------------------------------------------------------
        self.yaw += self.omega * dt

        # ------------------------------------------------------------------
        # 步骤 6：体坐标系速度 → 世界坐标系速度（旋转矩阵）
        #
        # 体坐标系速度 (body_vx, body_vy) 需要绕 Z 轴旋转 yaw 角度
        # 才能得到世界坐标系下的速度分量：
        #
        #   world_vx = body_vx * cos(yaw) - body_vy * sin(yaw)
        #   world_vy = body_vx * sin(yaw) + body_vy * cos(yaw)
        # ------------------------------------------------------------------
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)

        world_vx = self.body_vx * cos_yaw - self.body_vy * sin_yaw
        world_vy = self.body_vx * sin_yaw + self.body_vy * cos_yaw

        # ------------------------------------------------------------------
        # 步骤 7：积分更新世界坐标 (X, Y)
        # ------------------------------------------------------------------
        self.x += world_vx * dt
        self.y += world_vy * dt

        # ------------------------------------------------------------------
        # 步骤 8：发布 /sim_dvl（体坐标系速度）
        # ------------------------------------------------------------------
        dvl_msg = DvlData()
        dvl_msg.velocity_x = self.body_vx
        dvl_msg.velocity_y = self.body_vy
        self.dvl_pub.publish(dvl_msg)

        # ------------------------------------------------------------------
        # 发布 /sim_imu（体坐标系净加速度 + 角速度）
        # ------------------------------------------------------------------
        imu_msg = ImuData()
        imu_msg.linear_accel_x = body_ax
        imu_msg.linear_accel_y = body_ay
        imu_msg.angular_velocity = self.omega
        self.imu_pub.publish(imu_msg)

        # ------------------------------------------------------------------
        # 发布 /sim_ground_truth（真实绝对坐标，含侧滑）
        # yaw 编码为绕 Z 轴四元数：q = [0, 0, sin(yaw/2), cos(yaw/2)]
        # ------------------------------------------------------------------
        gt_msg = Pose()
        gt_msg.position.x = self.x
        gt_msg.position.y = self.y
        gt_msg.orientation.z = math.sin(self.yaw / 2.0)
        gt_msg.orientation.w = math.cos(self.yaw / 2.0)
        self.ground_truth_pub.publish(gt_msg)

        # ------------------------------------------------------------------
        # 步骤 9：终端日志
        #
        # 格式：位姿: X=..., Y=... | Yaw=...° | Vx=..., Vy=... m/s | ω=... rad/s
        # ------------------------------------------------------------------
        yaw_deg = math.degrees(self.yaw)
        self.get_logger().info(
            f'位姿: X={self.x:+.3f}, Y={self.y:+.3f} '
            f'| Yaw={yaw_deg:+.2f}° '
            f'| Vx={self.body_vx:+.3f}, Vy={self.body_vy:+.3f} m/s '
            f'| ω={self.omega:+.3f} rad/s'
        )


def main(args=None):
    """节点入口：初始化 rclpy、创建 SimBridgeNode、进入 spin 循环."""
    rclpy.init(args=args)
    node = SimBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到键盘中断，正在关闭 sim_bridge_node ...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
