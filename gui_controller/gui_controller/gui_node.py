#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GUI Controller Node - 基于 ROS 2 和 PyQt6 的图形化上位机控制面板

本模块实现了一个纯图形化的上位机控制面板节点，用于：
- 控制 LED 开关（开灯/关灯/状态反转）
- 调节 LED 亮度（0-100%）
- 监控 GPIO 状态（高电平/低电平）

架构说明：
- 主线程：运行 PyQt6 UI 界面
- 子线程（QThread）：运行 ROS 2 Node 和 rclpy.spin()
- 跨线程通信：通过 pyqtSignal/pyqtSlot 机制

严禁导入 pyserial 等底层硬件库，仅通过 ROS 2 Topic 网络交互。
"""

import sys
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Int8, Float32, Bool

from PyQt6.QtCore import (
    Qt,
    QThread,
    pyqtSignal,
    pyqtSlot,
)
from PyQt6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QSlider,
    QLabel,
    QGroupBox,
    QSizePolicy,
)
from PyQt6.QtGui import QColor, QPalette, QFont


# =============================================================================
# ROS 2 节点类
# =============================================================================

class GuiControllerNode(Node):
    """
    GUI 控制器 ROS 2 节点
    
    职责：
    - 发布 /cmd_led_switch 话题（std_msgs/Int8）：控制 LED 开关
    - 发布 /cmd_led_brightness 话题（std_msgs/Float32）：控制 LED 亮度
    - 订阅 /gpio_state 话题（std_msgs/Bool）：监控 GPIO 状态
    
    注意：此类不直接操作 UI，通过回调函数将数据传递给 RosThread
    """
    
    def __init__(self, gpio_callback):
        """
        初始化 ROS 2 节点
        
        Args:
            gpio_callback: GPIO 状态回调函数，接收 bool 参数
        """
        super().__init__('gui_controller_node')
        
        # 保存 GPIO 状态回调函数
        self._gpio_callback = gpio_callback
        
        # =====================================================================
        # 创建 Publisher
        # =====================================================================
        
        # LED 开关控制发布者：发布 Int8 消息到 /cmd_led_switch
        # 值域：0=关灯, 1=开灯, 2=状态反转
        self._pub_switch = self.create_publisher(
            Int8,
            '/cmd_led_switch',
            10  # QoS 队列深度
        )
        
        # LED 亮度控制发布者：发布 Float32 消息到 /cmd_led_brightness
        # 值域：0.0~1.0（归一化后的亮度值）
        self._pub_brightness = self.create_publisher(
            Float32,
            '/cmd_led_brightness',
            10  # QoS 队列深度
        )
        
        # =====================================================================
        # 创建 Subscriber
        # =====================================================================
        
        # GPIO 状态订阅者：订阅 Bool 消息
        # True=高电平, False=低电平
        self._sub_state = self.create_subscription(
            Bool,
            '/gpio_state',
            self._gpio_state_callback,
            10  # QoS 队列深度
        )
        
        self.get_logger().info('GUI 控制器节点已初始化')
        self.get_logger().info('  - 发布者: /cmd_led_switch (Int8)')
        self.get_logger().info('  - 发布者: /cmd_led_brightness (Float32)')
        self.get_logger().info('  - 订阅者: /gpio_state (Bool)')
    
    def _gpio_state_callback(self, msg: Bool):
        """
        GPIO 状态订阅回调函数
        
        当收到 /gpio_state 话题消息时调用，将状态传递给外部回调函数。
        
        Args:
            msg: Bool 消息，data 字段为 True 或 False
        """
        self.get_logger().info(f'收到 GPIO 状态: {msg.data}')
        if self._gpio_callback:
            self._gpio_callback(msg.data)
    
    def publish_switch_command(self, command: int):
        """
        发布 LED 开关命令
        
        Args:
            command: 开关命令值
                - 0: 关灯
                - 1: 开灯
                - 2: 状态反转
        """
        msg = Int8()
        msg.data = command
        self._pub_switch.publish(msg)
        self.get_logger().info(f'发布开关命令: {command}')
    
    def publish_brightness(self, brightness: float):
        """
        发布 LED 亮度命令
        
        Args:
            brightness: 亮度值，范围 0.0~1.0
        """
        msg = Float32()
        msg.data = brightness
        self._pub_brightness.publish(msg)
        self.get_logger().info(f'发布亮度命令: {brightness:.2f}')


# =============================================================================
# ROS 线程类（QThread 子类）
# =============================================================================

class RosThread(QThread):
    """
    ROS 2 线程类
    
    职责：
    - 在独立线程中运行 ROS 2 Node
    - 使用 rclpy.spin() 处理 ROS 2 事件循环
    - 通过 pyqtSignal 将 ROS 数据传递给 UI 线程
    
    信号：
    - gpio_state_signal(bool): GPIO 状态变化信号
    
    槽函数：
    - on_cmd_switch(int): 处理开灯/关灯/反转命令
    - on_brightness_change(float): 处理亮度变化
    - on_shutdown(): 优雅关闭 ROS 节点
    """
    
    # =========================================================================
    # 定义跨线程信号
    # =========================================================================
    
    # GPIO 状态变化信号：当收到 /gpio_state 消息时发出
    gpio_state_signal = pyqtSignal(bool)
    
    def __init__(self, parent=None):
        """
        初始化 ROS 线程
        
        Args:
            parent: 父对象（可选）
        """
        super().__init__(parent)
        
        # ROS 2 节点实例（在 run() 中创建）
        self._node: Optional[GuiControllerNode] = None
        
        # 关闭标志
        self._shutdown_flag = False
    
    def run(self):
        """
        线程主函数
        
        在独立线程中执行以下操作：
        1. 初始化 rclpy
        2. 创建 GuiControllerNode
        3. 运行 rclpy.spin() 事件循环
        4. 清理资源
        """
        try:
            # 初始化 ROS 2 Python 客户端库
            rclpy.init()
            
            # 创建 GUI 控制器节点，传入 GPIO 状态回调函数
            self._node = GuiControllerNode(
                gpio_callback=self._on_gpio_state
            )
            
            # 运行 ROS 2 事件循环（阻塞直到 shutdown）
            # 使用 MultiThreadedExecutor 以支持多线程回调
            executor = MultiThreadedExecutor()
            executor.add_node(self._node)
            
            self._node.get_logger().info('ROS 线程已启动，开始 spin...')
            
            while rclpy.ok() and not self._shutdown_flag:
                executor.spin_once(timeout_sec=0.1)
            
        except Exception as e:
            print(f'ROS 线程异常: {e}')
        finally:
            # 清理资源
            self._cleanup()
    
    def _on_gpio_state(self, state: bool):
        """
        GPIO 状态回调函数（由 GuiControllerNode 调用）
        
        此函数在 ROS 线程中执行，通过信号将数据传递给 UI 线程。
        
        Args:
            state: GPIO 状态，True=高电平, False=低电平
        """
        # 发出信号，由 UI 线程的槽函数接收
        self.gpio_state_signal.emit(state)
    
    def _cleanup(self):
        """
        清理 ROS 资源
        
        安全地销毁节点并关闭 rclpy。
        """
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        
        if rclpy.ok():
            rclpy.shutdown()
        
        print('ROS 线程已退出')
    
    # =========================================================================
    # 槽函数：接收来自 UI 线程的命令
    # =========================================================================
    
    @pyqtSlot(int)
    def on_cmd_switch(self, command: int):
        """
        处理 LED 开关命令（槽函数）
        
        由 UI 线程通过信号调用，在 ROS 线程中执行。
        
        Args:
            command: 开关命令值 (0=关灯, 1=开灯, 2=反转)
        """
        if self._node is not None:
            self._node.publish_switch_command(command)
    
    @pyqtSlot(float)
    def on_brightness_change(self, brightness: float):
        """
        处理亮度变化命令（槽函数）
        
        由 UI 线程通过信号调用，在 ROS 线程中执行。
        
        Args:
            brightness: 亮度值，范围 0.0~1.0
        """
        if self._node is not None:
            self._node.publish_brightness(brightness)
    
    @pyqtSlot()
    def on_shutdown(self):
        """
        优雅关闭 ROS 节点（槽函数）
        
        由 UI 线程在窗口关闭时调用，设置关闭标志以退出 spin 循环。
        """
        self._shutdown_flag = True
        print('收到关闭请求，正在停止 ROS 线程...')


# =============================================================================
# 主窗口类
# =============================================================================

class MainWindow(QMainWindow):
    """
    GUI 控制器主窗口
    
    职责：
    - 提供图形化用户界面
    - 管理 ROS 线程的生命周期
    - 通过信号/槽机制与 ROS 线程通信
    
    组件：
    - 下行控制区：3 个按钮（开灯/关灯/反转）+ 1 个亮度滑块
    - 上行监控区：GPIO 状态指示灯
    """
    
    # =========================================================================
    # 定义发送给 ROS 线程的信号
    # =========================================================================
    
    # LED 开关命令信号：0=关灯, 1=开灯, 2=反转
    cmd_led_switch_signal = pyqtSignal(int)
    
    # LED 亮度命令信号：0.0~1.0
    cmd_led_brightness_signal = pyqtSignal(float)
    
    # 关闭请求信号
    shutdown_signal = pyqtSignal()
    
    def __init__(self):
        """初始化主窗口"""
        super().__init__()
        
        # =====================================================================
        # 窗口基本设置
        # =====================================================================
        self.setWindowTitle('ROS 2 GUI 控制面板')
        self.setMinimumSize(400, 300)
        self.resize(500, 400)
        
        # =====================================================================
        # 创建中心部件和主布局
        # =====================================================================
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setSpacing(15)
        main_layout.setContentsMargins(20, 20, 20, 20)
        
        # =====================================================================
        # 创建下行控制区
        # =====================================================================
        self._create_control_section(main_layout)
        
        # =====================================================================
        # 创建上行监控区
        # =====================================================================
        self._create_monitor_section(main_layout)
        
        # =====================================================================
        # 添加弹性空间
        # =====================================================================
        main_layout.addStretch()
        
        # =====================================================================
        # 启动 ROS 线程
        # =====================================================================
        self._start_ros_thread()
    
    def _create_control_section(self, parent_layout: QVBoxLayout):
        """
        创建下行控制区
        
        包含：
        - 3 个动作按钮：开灯、关灯、状态反转
        - 1 个亮度滑块（0-100）
        
        Args:
            parent_layout: 父布局
        """
        # 创建分组框
        control_group = QGroupBox('下行控制区')
        control_layout = QVBoxLayout(control_group)
        control_layout.setSpacing(10)
        
        # =====================================================================
        # 按钮行
        # =====================================================================
        button_layout = QHBoxLayout()
        button_layout.setSpacing(10)
        
        # 开灯按钮
        self._btn_on = QPushButton('开灯')
        self._btn_on.setMinimumHeight(40)
        self._btn_on.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                border: none;
                border-radius: 5px;
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
            QPushButton:pressed {
                background-color: #3d8b40;
            }
        """)
        self._btn_on.clicked.connect(lambda: self._on_switch_command(1))
        button_layout.addWidget(self._btn_on)
        
        # 关灯按钮
        self._btn_off = QPushButton('关灯')
        self._btn_off.setMinimumHeight(40)
        self._btn_off.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                border: none;
                border-radius: 5px;
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #da190b;
            }
            QPushButton:pressed {
                background-color: #c62828;
            }
        """)
        self._btn_off.clicked.connect(lambda: self._on_switch_command(0))
        button_layout.addWidget(self._btn_off)
        
        # 状态反转按钮
        self._btn_toggle = QPushButton('状态反转')
        self._btn_toggle.setMinimumHeight(40)
        self._btn_toggle.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                border: none;
                border-radius: 5px;
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #1976D2;
            }
            QPushButton:pressed {
                background-color: #1565C0;
            }
        """)
        self._btn_toggle.clicked.connect(lambda: self._on_switch_command(2))
        button_layout.addWidget(self._btn_toggle)
        
        control_layout.addLayout(button_layout)
        
        # =====================================================================
        # 亮度滑块行
        # =====================================================================
        brightness_layout = QHBoxLayout()
        brightness_layout.setSpacing(10)
        
        # 亮度标签
        brightness_label = QLabel('亮度:')
        brightness_label.setFont(QFont('Arial', 12))
        brightness_layout.addWidget(brightness_label)
        
        # 亮度滑块（0-100）
        self._slider_brightness = QSlider(Qt.Orientation.Horizontal)
        self._slider_brightness.setMinimum(0)
        self._slider_brightness.setMaximum(100)
        self._slider_brightness.setValue(50)  # 默认值 50%
        self._slider_brightness.setTickPosition(QSlider.TickPosition.TicksBelow)
        self._slider_brightness.setTickInterval(10)
        self._slider_brightness.setMinimumHeight(30)
        
        # 连接信号：滑块值变化时更新标签，释放时发送命令
        self._slider_brightness.valueChanged.connect(self._on_slider_value_changed)
        self._slider_brightness.sliderReleased.connect(self._on_slider_released)
        brightness_layout.addWidget(self._slider_brightness)
        
        # 亮度值标签
        self._label_brightness_value = QLabel('50%')
        self._label_brightness_value.setFont(QFont('Arial', 12, QFont.Weight.Bold))
        self._label_brightness_value.setMinimumWidth(50)
        self._label_brightness_value.setAlignment(Qt.AlignmentFlag.AlignCenter)
        brightness_layout.addWidget(self._label_brightness_value)
        
        control_layout.addLayout(brightness_layout)
        
        parent_layout.addWidget(control_group)
    
    def _create_monitor_section(self, parent_layout: QVBoxLayout):
        """
        创建上行监控区
        
        包含：
        - GPIO 状态指示灯
        - 状态文字标签
        
        Args:
            parent_layout: 父布局
        """
        # 创建分组框
        monitor_group = QGroupBox('上行监控区')
        monitor_layout = QHBoxLayout(monitor_group)
        monitor_layout.setSpacing(15)
        
        # GPIO 状态标签
        gpio_label = QLabel('GPIO 状态:')
        gpio_label.setFont(QFont('Arial', 14))
        monitor_layout.addWidget(gpio_label)
        
        # 状态指示灯（使用 QLabel 模拟）
        self._indicator = QLabel()
        self._indicator.setFixedSize(60, 60)
        self._indicator.setStyleSheet("""
            QLabel {
                background-color: #808080;
                border: 3px solid #404040;
                border-radius: 30px;
            }
        """)
        self._indicator.setAlignment(Qt.AlignmentFlag.AlignCenter)
        monitor_layout.addWidget(self._indicator)
        
        # 状态文字
        self._label_state = QLabel('低电平')
        self._label_state.setFont(QFont('Arial', 16, QFont.Weight.Bold))
        self._label_state.setStyleSheet("color: #808080;")
        monitor_layout.addWidget(self._label_state)
        
        # 添加弹性空间
        monitor_layout.addStretch()
        
        parent_layout.addWidget(monitor_group)
    
    def _start_ros_thread(self):
        """
        启动 ROS 线程
        
        创建 RosThread 实例，连接信号/槽，启动线程。
        """
        # 创建 ROS 线程
        self._ros_thread = RosThread()
        
        # =====================================================================
        # 连接信号：UI -> ROS 线程
        # =====================================================================
        
        # 开关命令信号
        self.cmd_led_switch_signal.connect(self._ros_thread.on_cmd_switch)
        
        # 亮度命令信号
        self.cmd_led_brightness_signal.connect(self._ros_thread.on_brightness_change)
        
        # 关闭请求信号
        self.shutdown_signal.connect(self._ros_thread.on_shutdown)
        
        # =====================================================================
        # 连接信号：ROS 线程 -> UI
        # =====================================================================
        
        # GPIO 状态信号
        self._ros_thread.gpio_state_signal.connect(self._on_gpio_state_changed)
        
        # 启动线程
        self._ros_thread.start()
        print('ROS 线程已启动')
    
    # =========================================================================
    # 槽函数：处理 UI 事件
    # =========================================================================
    
    def _on_switch_command(self, command: int):
        """
        处理开关按钮点击事件
        
        Args:
            command: 开关命令值 (0=关灯, 1=开灯, 2=反转)
        """
        # 通过信号发送到 ROS 线程
        self.cmd_led_switch_signal.emit(command)
        print(f'发送开关命令: {command}')
    
    def _on_slider_value_changed(self, value: int):
        """
        处理滑块值变化事件（仅更新标签）
        
        Args:
            value: 滑块值 (0-100)
        """
        # 更新亮度值标签
        self._label_brightness_value.setText(f'{value}%')
    
    def _on_slider_released(self):
        """
        处理滑块释放事件（发送亮度命令）
        
        当用户释放滑块时，将值归一化为 0.0~1.0 并发送。
        """
        # 获取当前滑块值
        slider_value = self._slider_brightness.value()
        
        # 归一化为 0.0~1.0
        normalized_value = slider_value / 100.0
        
        # 通过信号发送到 ROS 线程
        self.cmd_led_brightness_signal.emit(normalized_value)
        print(f'发送亮度命令: {slider_value}% -> {normalized_value:.2f}')
    
    @pyqtSlot(bool)
    def _on_gpio_state_changed(self, state: bool):
        """
        处理 GPIO 状态变化（槽函数）
        
        由 ROS 线程通过信号调用，在 UI 线程中执行。
        更新状态指示灯和文字标签。
        
        Args:
            state: GPIO 状态，True=高电平, False=低电平
        """
        if state:
            # 高电平：绿色高亮
            self._indicator.setStyleSheet("""
                QLabel {
                    background-color: #4CAF50;
                    border: 3px solid #388E3C;
                    border-radius: 30px;
                }
            """)
            self._label_state.setText('高电平')
            self._label_state.setStyleSheet("color: #4CAF50;")
        else:
            # 低电平：灰色暗色
            self._indicator.setStyleSheet("""
                QLabel {
                    background-color: #808080;
                    border: 3px solid #404040;
                    border-radius: 30px;
                }
            """)
            self._label_state.setText('低电平')
            self._label_state.setStyleSheet("color: #808080;")
        
        print(f'GPIO 状态更新: {"高电平" if state else "低电平"}')
    
    # =========================================================================
    # 窗口关闭事件
    # =========================================================================
    
    def closeEvent(self, event):
        """
        窗口关闭事件处理
        
        确保在 UI 关闭时：
        1. 发送关闭请求到 ROS 线程
        2. 等待 ROS 线程结束
        3. 清理资源
        
        Args:
            event: 关闭事件
        """
        print('正在关闭窗口...')
        
        # 发送关闭请求到 ROS 线程
        self.shutdown_signal.emit()
        
        # 等待 ROS 线程结束（最多 3 秒）
        if self._ros_thread.isRunning():
            self._ros_thread.wait(3000)
        
        # 接受关闭事件
        event.accept()
        print('窗口已关闭')


# =============================================================================
# 主入口函数
# =============================================================================

def main(args=None):
    """
    主入口函数
    
    初始化 PyQt6 应用程序，创建主窗口，启动事件循环。
    
    Args:
        args: 命令行参数（可选）
    """
    # 创建 PyQt6 应用程序
    app = QApplication(sys.argv)
    
    # 设置应用程序样式
    app.setStyle('Fusion')
    
    # 创建并显示主窗口
    window = MainWindow()
    window.show()
    
    # 运行 UI 事件循环（阻塞直到窗口关闭）
    sys.exit(app.exec())


# =============================================================================
# 脚本入口
# =============================================================================

if __name__ == '__main__':
    main()
