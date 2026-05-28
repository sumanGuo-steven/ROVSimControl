"""
PID 控制器与水下物理仿真节点

融合 PID 控制器与水下运动学仿真，以 50Hz 驱动物理积分，
控制水下机器人从深度 0 下潜至目标深度。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


class PIDController(Node):
    """PID 定深控制器节点，含物理仿真引擎。"""

    def __init__(self):
        super().__init__('pid_controller')

        # ==================== 通信接口 ====================
        self.subscriber_ = self.create_subscription(
            Float64MultiArray, '/pid_command', self._command_callback, 10
        )
        self.depth_publisher_ = self.create_publisher(
            Float64, '/current_depth', 10
        )

        # ==================== 物理参数常量 ====================
        self.mass = 10.0          # 质量 m (kg)
        self.kv = 1.0             # 速度比例阻力系数
        self.static_friction = 1.0  # 静态阻力 f (N)

        # ==================== 运动状态 ====================
        self.depth = 0.0          # 当前深度 (m)
        self.velocity = 0.0       # 当前速度 (m/s)
        self.acceleration = 0.0   # 当前加速度 (m/s^2)

        # ==================== PID 参数 (默认值) ====================
        self.Kp = 0.0
        self.Ki = 0.0
        self.Kd = 0.0
        self.target_depth = 20.0

        # ==================== PID 状态 ====================
        self.last_error = 0.0
        self.integral = 0.0

        # ==================== 控制器限制 ====================
        self.max_thrust = 50.0
        self.min_thrust = -50.0
        self.integral_limit = 20.0

        # ==================== 仿真启动锁 ====================
        self.is_active = False

        # ==================== 定时器: 50Hz (dt=0.02s) ====================
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self._timer_callback)

        self.get_logger().info('PIDController 节点已启动，等待 /pid_command 指令...')

    def _command_callback(self, msg: Float64MultiArray):
        """订阅回调：接收 PID 参数并激活仿真。"""
        if len(msg.data) != 4:
            self.get_logger().error(
                f'指令格式错误: 需要 4 个参数，收到 {len(msg.data)} 个'
            )
            return

        self.Kp = msg.data[0]
        self.Ki = msg.data[1]
        self.Kd = msg.data[2]
        self.target_depth = msg.data[3]

        # 首次收到指令后激活仿真
        if not self.is_active:
            self.is_active = True
            self.get_logger().info('仿真已激活，开始物理积分')

        self.get_logger().info(
            f'参数已更新 -> Kp={self.Kp}, Ki={self.Ki}, Kd={self.Kd}, '
            f'Target={self.target_depth}'
        )

    def _timer_callback(self):
        """50Hz 定时器回调：执行 PID 控制律 + 物理欧拉积分。"""
        # ==================== 步骤 A: 检查激活状态 ====================
        if not self.is_active:
            return

        # ==================== 步骤 B: 计算误差 ====================
        error = self.target_depth - self.depth

        # ==================== 步骤 C: PID 控制律 ====================
        # 积分项累加
        self.integral += error * self.dt

        # 积分抗饱和 (Anti-windup): 对积分项限幅
        self.integral = max(
            -self.integral_limit, min(self.integral, self.integral_limit)
        )

        # 微分项
        derivative = (error - self.last_error) / self.dt

        # PID 输出推力
        force = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

        # 推力限幅
        force = max(self.min_thrust, min(force, self.max_thrust))

        # ==================== 步骤 D: 物理运动学欧拉积分 ====================
        # 加速度: a = (F - kv*v - f) / m
        self.acceleration = (
            (force - self.kv * self.velocity - self.static_friction) / self.mass
        )

        # 速度更新: v = v + a * dt
        self.velocity += self.acceleration * self.dt

        # 深度更新: depth = depth + v * dt
        self.depth += self.velocity * self.dt

        # ==================== 步骤 E: 发布当前深度 ====================
        depth_msg = Float64()
        depth_msg.data = self.depth
        self.depth_publisher_.publish(depth_msg)

        # ==================== 步骤 F: 保存历史误差 ====================
        self.last_error = error


def main(args=None):
    rclpy.init(args=args)
    node = PIDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
