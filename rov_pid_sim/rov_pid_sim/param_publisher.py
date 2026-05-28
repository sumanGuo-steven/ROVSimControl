"""
命令下发节点 (Param Publisher)

接收终端输入的 PID 参数与目标深度，通过 /pid_command 话题下发给控制器。
使用后台守护线程处理输入，避免阻塞 ROS2 主循环。
"""

import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class ParamPublisher(Node):
    """参数发布节点，接收终端输入并发布 PID 参数。"""

    def __init__(self):
        super().__init__('param_publisher')

        # ==================== 通信接口 ====================
        self.publisher_ = self.create_publisher(
            Float64MultiArray, '/pid_command', 10
        )

        # ==================== 后台输入线程 ====================
        self._input_thread = threading.Thread(
            target=self._user_input_loop, daemon=True
        )
        self._input_thread.start()

        self.get_logger().info('ParamPublisher 节点已启动')
        self.get_logger().info(
            '请输入 PID 参数 (格式: Kp Ki Kd TargetDepth)，以空格分隔:'
        )

    def _user_input_loop(self):
        """后台守护线程：循环读取终端输入并发布参数。"""
        while rclpy.ok():
            try:
                raw = input()
                parts = raw.strip().split()
                if len(parts) != 4:
                    self.get_logger().error(
                        f'输入格式错误: 需要 4 个参数，收到 {len(parts)} 个'
                    )
                    continue

                kp, ki, kd, target = (float(x) for x in parts)

                msg = Float64MultiArray()
                msg.data = [kp, ki, kd, target]
                self.publisher_.publish(msg)

                self.get_logger().info(
                    f'已发布参数 -> Kp={kp}, Ki={ki}, Kd={kd}, Target={target}'
                )

            except ValueError:
                self.get_logger().error(
                    '输入格式错误: 参数必须为浮点数 (如: 1.0 0.1 0.05 20.0)'
                )
            except EOFError:
                break


def main(args=None):
    rclpy.init(args=args)
    node = ParamPublisher()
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
