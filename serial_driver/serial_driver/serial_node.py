#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Serial Driver Node for ROS 2 (Jazzy)

该节点实现串口双向通信：
- 下行链路：接收 ROS 话题指令，打包并通过串口发送
- 上行链路：通过滑动窗口解析串口数据，发布 GPIO 状态

作者: steven
"""

import struct
import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8, Float32, Bool


class SerialDriverNode(Node):
    """串口驱动节点"""

    # 帧头常量
    FRAME_HEADER_0 = 0x54
    FRAME_HEADER_1 = 0xA5

    # 命令字常量
    CMD_LED_SWITCH = 0x01
    CMD_LED_BRIGHTNESS = 0x02

    def __init__(self):
        super().__init__('serial_driver_node')

        # 声明 ROS 2 参数
        self.declare_parameter('device_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        # 获取参数值
        self.device_port = self.get_parameter('device_port').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud_rate').get_parameter_value().integer_value

        self.get_logger().info(f'串口配置: 设备={self.device_port}, 波特率={self.baud_rate}')

        # 初始化串口
        self.ser = None
        self._init_serial()

        # 创建订阅者
        self.sub_led_switch = self.create_subscription(
            Int8,
            '/cmd_led_switch',
            self._led_switch_callback,
            10
        )

        self.sub_led_brightness = self.create_subscription(
            Float32,
            '/cmd_led_brightness',
            self._led_brightness_callback,
            10
        )

        # 创建发布者
        self.pub_gpio_state = self.create_publisher(Bool, '/gpio_state', 10)

        # 创建定时器 (20ms 周期)
        self.read_timer = self.create_timer(0.02, self._read_serial_callback)

        self.get_logger().info('Serial Driver Node 已启动')

    def _init_serial(self):
        """初始化串口连接"""
        try:
            self.ser = serial.Serial(
                port=self.device_port,
                baudrate=self.baud_rate,
                timeout=0  # 非阻塞模式
            )
            self.get_logger().info(f'串口 {self.device_port} 打开成功')
        except serial.SerialException as e:
            self.get_logger().error(f'无法打开串口 {self.device_port}: {e}')
            raise

    def _calc_checksum(self, data_bytes: bytes) -> int:
        """
        计算校验和
        
        Args:
            data_bytes: 需要计算校验和的字节序列
            
        Returns:
            校验和 (0-255)
        """
        return sum(data_bytes) % 256

    def _send_frame(self, frame_bytes: bytes):
        """
        发送数据帧到串口
        
        Args:
            frame_bytes: 完整的数据帧字节
        """
        try:
            self.ser.write(frame_bytes)
            self.get_logger().debug(f'发送帧: {frame_bytes.hex()}')
        except serial.SerialException as e:
            self.get_logger().error(f'串口发送失败: {e}')
            self._handle_serial_error()

    def _led_switch_callback(self, msg: Int8):
        """
        LED 开关控制回调函数
        
        帧格式: 0x54 0xA5 0x01 [状态] [校验和]
        """
        state = msg.data
        
        # 限制状态值范围 (0, 1, 2)
        if state not in (0, 1, 2):
            self.get_logger().warning(f'无效的 LED 开关状态: {state}, 应为 0/1/2')
            return

        # 构建帧数据 (不含校验和)
        frame_data = bytes([
            self.FRAME_HEADER_0,
            self.FRAME_HEADER_1,
            self.CMD_LED_SWITCH,
            state & 0xFF
        ])

        # 计算校验和
        checksum = self._calc_checksum(frame_data)

        # 完整帧
        frame_bytes = frame_data + bytes([checksum])

        self.get_logger().info(f'发送 LED 开关指令: 状态={state}')
        self._send_frame(frame_bytes)

    def _led_brightness_callback(self, msg: Float32):
        """
        LED 亮度控制回调函数
        
        帧格式: 0x54 0xA5 0x02 [4字节IEEE754浮点数] [校验和]
        """
        brightness = msg.data

        # 构建帧头和命令字
        frame_data = bytes([
            self.FRAME_HEADER_0,
            self.FRAME_HEADER_1,
            self.CMD_LED_BRIGHTNESS
        ])

        # 将 Float32 转换为 4 字节小端序
        float_bytes = struct.pack('<f', brightness)
        frame_data += float_bytes

        # 计算校验和
        checksum = self._calc_checksum(frame_data)

        # 完整帧
        frame_bytes = frame_data + bytes([checksum])

        self.get_logger().info(f'发送 LED 亮度指令: 亮度={brightness:.2f}')
        self._send_frame(frame_bytes)

    def _read_serial_callback(self):
        """
        定时读取串口回调函数 (20ms 周期)
        
        使用滑动窗口方式解析上行数据帧:
        帧格式: 0x54 0xA5 [GPIO状态] [校验和]
        """
        try:
            # 检查串口是否有数据
            while self.ser.in_waiting > 0:
                # 读取第一个字节
                byte = self.ser.read(1)
                if not byte:
                    continue

                # 检查是否为帧头第一个字节 0x54
                if byte[0] != self.FRAME_HEADER_0:
                    continue

                # 检查是否有更多数据
                if self.ser.in_waiting == 0:
                    return

                # 读取第二个字节
                byte = self.ser.read(1)
                if not byte:
                    return

                # 检查是否为帧头第二个字节 0xA5
                if byte[0] != self.FRAME_HEADER_1:
                    # 如果第二个字节是 0x54，可能是新帧的开始
                    if byte[0] == self.FRAME_HEADER_0:
                        continue
                    return

                # 帧头匹配成功，检查是否有足够的数据 (状态 + 校验和 = 2 字节)
                if self.ser.in_waiting < 2:
                    return

                # 读取状态和校验和
                data_bytes = self.ser.read(2)
                if len(data_bytes) < 2:
                    return

                gpio_state = data_bytes[0]
                received_checksum = data_bytes[1]

                # 计算本地校验和 (帧头 + 状态)
                local_checksum = self._calc_checksum(bytes([
                    self.FRAME_HEADER_0,
                    self.FRAME_HEADER_1,
                    gpio_state
                ]))

                # 校验和验证
                if local_checksum != received_checksum:
                    self.get_logger().warning(
                        f'校验和不匹配: 本地={local_checksum}, 接收={received_checksum}, '
                        f'丢弃数据并清空缓冲区'
                    )
                    self.ser.reset_input_buffer()
                    return

                # 验证 GPIO 状态值
                if gpio_state not in (0, 1):
                    self.get_logger().warning(f'无效的 GPIO 状态值: {gpio_state}')
                    return

                # 发布 GPIO 状态
                gpio_msg = Bool()
                gpio_msg.data = bool(gpio_state)
                self.pub_gpio_state.publish(gpio_msg)

                self.get_logger().info(f'发布 GPIO 状态: {bool(gpio_state)}')

        except serial.SerialException as e:
            self.get_logger().error(f'串口读取失败: {e}')
            self._handle_serial_error()

    def _handle_serial_error(self):
        """处理串口错误，退出节点"""
        self.get_logger().error('串口发生错误，节点即将退出')
        # 关闭定时器
        if self.read_timer:
            self.read_timer.cancel()
        # 关闭串口
        if self.ser and self.ser.is_open:
            self.ser.close()
        # 请求关闭节点
        raise SystemExit(1)

    def destroy_node(self):
        """节点销毁时的清理工作"""
        self.get_logger().info('正在关闭 Serial Driver Node...')
        
        # 取消定时器
        if self.read_timer:
            self.read_timer.cancel()

        # 关闭串口
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.get_logger().info('串口已关闭')

        super().destroy_node()


def main(args=None):
    """主函数"""
    rclpy.init(args=args)

    try:
        node = SerialDriverNode()
        rclpy.spin(node)
    except SystemExit:
        pass
    except Exception as e:
        # 捕获未处理的异常
        print(f'节点异常退出: {e}')
    finally:
        # 确保清理
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
