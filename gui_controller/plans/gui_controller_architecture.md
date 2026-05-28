# GUI Controller 架构设计文档

## 1. 系统概述

本项目是一个基于 ROS 2 (Jazzy) 和 PyQt6 的图形化上位机控制面板节点，用于控制 LED 开关和亮度，并监控 GPIO 状态。

## 2. 核心架构原则

### 2.1 零底层依赖
- **禁止导入 pyserial**
- 仅通过 rclpy 与 ROS 2 Topic 网络交互
- 不接触任何底层物理硬件逻辑

### 2.2 线程隔离架构
- **主线程**：专职运行 PyQt6 UI 界面（app.exec()）
- **子线程（QThread）**：专职运行 ROS 2 Node 和 rclpy.spin()
- **跨线程通信**：通过 pyqtSignal/pyqtSlot 机制

## 3. 系统架构图

```mermaid
graph TB
    subgraph 主线程 - PyQt6 UI
        UI[PyQt6 主窗口]
        Slider[亮度滑块 0-100]
        BtnOn[开灯按钮]
        BtnOff[关灯按钮]
        BtnToggle[状态反转按钮]
        StatusLabel[状态标签/指示灯]
    end
    
    subgraph 子线程 - ROS2 Node
        Node[GuiControllerNode]
        PubSwitch[Publisher: /cmd_led_switch]
        PubBrightness[Publisher: /cmd_led_brightness]
        SubState[Subscriber: /gpio_state]
    end
    
    subgraph ROS2 网络
        TopicSwitch[/cmd_led_switch<br>std_msgs/Int8]
        TopicBrightness[/cmd_led_brightness<br>std_msgs/Float32]
        TopicState[/gpio_state<br>std_msgs/Bool]
    end
    
    %% 下行控制流
    BtnOn -->|点击| UI
    BtnOff -->|点击| UI
    BtnToggle -->|点击| UI
    Slider -->|拖动/释放| UI
    UI -->|pyqtSignal| Node
    Node --> PubSwitch
    Node --> PubBrightness
    PubSwitch --> TopicSwitch
    PubBrightness --> TopicBrightness
    
    %% 上行监控流
    TopicState --> SubState
    SubState -->|回调| Node
    Node -->|pyqtSignal| UI
    UI --> StatusLabel
```

## 4. 线程模型详解

```mermaid
sequenceDiagram
    participant User as 用户
    participant UI as 主线程 - PyQt6
    participant Signal as pyqtSignal
    participant ROS as 子线程 - ROS2
    participant Topic as ROS2 Topic
    
    Note over UI,ROS: 系统启动
    UI->>ROS: 创建 QThread，启动 ROS Node
    ROS->>Topic: 订阅 /gpio_state
    
    Note over User,Topic: 下行控制 - 开灯
    User->>UI: 点击 [开灯] 按钮
    UI->>Signal: emit cmd_led_switch(1)
    Signal->>ROS: 槽函数接收
    ROS->>Topic: 发布 Int8(1) 到 /cmd_led_switch
    
    Note over User,Topic: 上行监控
    Topic->>ROS: 收到 Bool 消息
    ROS->>Signal: emit gpio_state_changed(True)
    Signal->>UI: 槽函数接收
    UI->>UI: 更新状态标签为绿色/高亮
    
    Note over User,Topic: 优雅退出
    User->>UI: 关闭窗口
    UI->>UI: closeEvent 触发
    UI->>Signal: emit shutdown_request()
    Signal->>ROS: 槽函数接收
    ROS->>ROS: 销毁 Node
    ROS->>ROS: rclpy.shutdown()
    ROS->>UI: 线程结束
    UI->>UI: 退出应用
```

## 5. 类设计

### 5.1 RosThread (QThread 子类)
```
职责：运行 ROS 2 Node 和 rclpy.spin()
信号：
  - gpio_state_changed(bool)：GPIO 状态变化
槽函数：
  - on_cmd_switch(int)：处理开灯/关灯/反转命令
  - on_brightness_change(float)：处理亮度变化
  - on_shutdown()：优雅关闭
```

### 5.2 GuiControllerNode (Node 子类)
```
职责：ROS 2 节点，管理 Publisher 和 Subscriber
Publisher：
  - /cmd_led_switch (std_msgs/Int8)
  - /cmd_led_brightness (std_msgs/Float32)
Subscriber：
  - /gpio_state (std_msgs/Bool)
```

### 5.3 MainWindow (QMainWindow 子类)
```
职责：PyQt6 主界面
组件：
  - 下行控制区：3 个按钮 + 1 个滑块
  - 上行监控区：状态标签/指示灯
信号：
  - cmd_led_switch(int)：发送到 ROS 线程
  - cmd_led_brightness(float)：发送到 ROS 线程
  - shutdown_request()：请求关闭 ROS 线程
槽函数：
  - on_gpio_state_changed(bool)：更新 UI 状态
```

## 6. Topic 映射表

| 方向 | Topic 名称 | 消息类型 | 值域 | 说明 |
|------|-----------|----------|------|------|
| 下行 | /cmd_led_switch | std_msgs/Int8 | 0=关灯, 1=开灯, 2=反转 | LED 开关控制 |
| 下行 | /cmd_led_brightness | std_msgs/Float32 | 0.0~1.0 | LED 亮度控制 |
| 上行 | /gpio_state | std_msgs/Bool | True/False | GPIO 状态监控 |

## 7. 文件结构

```
gui_controller/
├── __init__.py
└── gui_node.py          # 主程序文件
```

## 8. 实施步骤

1. **创建 gui_node.py**
   - 实现 RosThread 类
   - 实现 GuiControllerNode 类
   - 实现 MainWindow 类
   - 实现 main() 入口函数

2. **配置 setup.py**
   - 添加 entry_points 配置
   - 格式：`gui_exec = gui_controller.gui_node:main`

3. **验证 package.xml**
   - 确认 rclpy 和 std_msgs 依赖已声明
   - PyQt6 通过系统包管理器安装，无需在 package.xml 中声明

## 9. 关键实现细节

### 9.1 跨线程通信
```python
# ROS 线程发出信号
self.gpio_state_signal.emit(msg.data)

# UI 线程接收信号
self.ros_thread.gpio_state_signal.connect(self.on_gpio_state_changed)
```

### 9.2 亮度归一化
```python
# UI 滑块范围 0-100，归一化到 0.0-1.0
normalized_value = slider_value / 100.0
```

### 9.3 优雅退出
```python
def closeEvent(self, event):
    self.ros_thread.shutdown_request.emit()
    self.ros_thread.wait()  # 等待线程结束
    event.accept()
```
