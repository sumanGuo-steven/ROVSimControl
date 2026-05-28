# Serial Driver Node 架构设计文档

## 1. 项目概述

本项目是一个 ROS 2 (Jazzy) Python 节点，用于通过串口与下位机进行双向通信，实现 LED 控制指令下发和 GPIO 状态上报。

## 2. 系统架构图

```mermaid
graph TB
    subgraph ROS2_Topics
        CMD_LED_SWITCH[/cmd_led_switch<br>std_msgs/Int8]
        CMD_LED_BRIGHTNESS[/cmd_led_brightness<br>std_msgs/Float32]
        GPIO_STATE[/gpio_state<br>std_msgs/Bool]
    end

    subgraph SerialDriverNode[serial_driver_node]
        subgraph Subscribers
            SUB1[LED Switch Subscriber]
            SUB2[LED Brightness Subscriber]
        end
        
        subgraph Publishers
            PUB1[GPIO State Publisher]
        end
        
        subgraph CoreLogic
            TIMER[Timer 20ms<br>create_timer]
            TX[下行链路<br>打包与发送]
            RX[上行链路<br>滑动窗口解析]
        end
        
        subgraph SerialPort
            SER[pyserial<br>/dev/ttyUSB0<br>115200]
        end
    end

    CMD_LED_SWITCH --> SUB1
    CMD_LED_BRIGHTNESS --> SUB2
    SUB1 --> TX
    SUB2 --> TX
    TX --> SER
    TIMER --> RX
    SER --> RX
    RX --> PUB1
    PUB1 --> GPIO_STATE
```

## 3. 通信协议定义

### 3.1 下行链路（主机→设备）

#### LED 开关控制帧（5字节）
```
+------+------+------+------+------+
| 0x54 | 0xA5 | 0x01 | 状态 | 校验 |
+------+------+------+------+------+
```
- **帧头**: 0x54 0xA5（固定）
- **命令字**: 0x01（LED开关控制）
- **状态**: 0x00=关, 0x01=开, 0x02=切换
- **校验和**: (0x54 + 0xA5 + 0x01 + 状态) % 256

#### LED 亮度控制帧（8字节）
```
+------+------+------+------+------+------+------+------+
| 0x54 | 0xA5 | 0x02 | B0   | B1   | B2   | B3   | 校验 |
+------+------+------+------+------+------+------+------+
```
- **帧头**: 0x54 0xA5（固定）
- **命令字**: 0x02（LED亮度控制）
- **B0-B3**: IEEE 754 浮点数，小端序（Little-Endian）
- **校验和**: 前7字节累加和 % 256

### 3.2 上行链路（设备→主机）

#### GPIO 状态帧（4字节）
```
+------+------+------+------+
| 0x54 | 0xA5 | 状态 | 校验 |
+------+------+------+------+
```
- **帧头**: 0x54 0xA5（固定）
- **状态**: 0x00=低电平, 0x01=高电平
- **校验和**: (0x54 + 0xA5 + 状态) % 256

## 4. 核心模块设计

### 4.1 类结构

```python
class SerialDriverNode(Node):
    """串口驱动节点"""
    
    # ROS 2 参数
    - device_port: str = '/dev/ttyUSB0'
    - baud_rate: int = 115200
    
    # ROS 2 接口
    - sub_led_switch: Subscription (std_msgs/Int8)
    - sub_led_brightness: Subscription (std_msgs/Float32)
    - pub_gpio_state: Publisher (std_msgs/Bool)
    
    # 定时器
    - read_timer: Timer (20ms 周期)
    
    # 串口对象
    - ser: serial.Serial
```

### 4.2 下行链路流程

```mermaid
sequenceDiagram
    participant Topic as ROS Topic
    participant Callback as 回调函数
    participant Pack as 打包函数
    participant Serial as 串口

    Topic->>Callback: /cmd_led_switch (Int8)
    Callback->>Pack: pack_switch_frame(state)
    Pack->>Pack: 计算校验和
    Pack->>Serial: write(frame_bytes)

    Topic->>Callback: /cmd_led_brightness (Float32)
    Callback->>Pack: pack_brightness_frame(value)
    Pack->>Pack: struct.pack('<f', value)
    Pack->>Pack: 计算校验和
    Pack->>Serial: write(frame_bytes)
```

### 4.3 上行链路滑动窗口解析流程

```mermaid
flowchart TD
    START[Timer 触发 20ms] --> CHECK{ser.in_waiting > 0?}
    CHECK -->|否| END[返回]
    CHECK -->|是| READ1[byte = ser.read 1]
    READ1 --> IS_54{byte == 0x54?}
    IS_54 -->|否| CHECK
    IS_54 -->|是| CHECK2{ser.in_waiting > 0?}
    CHECK2 -->|否| END
    CHECK2 -->|是| READ2[byte = ser.read 1]
    READ2 --> IS_A5{byte == 0xA5?}
    IS_A5 -->|否| IS_54_AGAIN{byte == 0x54?}
    IS_54_AGAIN -->|是| CHECK2
    IS_54_AGAIN -->|否| CHECK
    IS_A5 -->|是| CHECK3{ser.in_waiting >= 2?}
    CHECK3 -->|否| END
    CHECK3 -->|是| READ_DATA[读取2字节: 状态+校验]
    READ_DATA --> CALC[计算本地校验和]
    CALC --> VALID{校验和匹配?}
    VALID -->|否| RESET[ser.reset_input_buffer]
    VALID -->|是| PUBLISH[发布 /gpio_state]
    RESET --> END
    PUBLISH --> END
```

## 5. 关键实现细节

### 5.1 串口初始化
```python
self.ser = serial.Serial(
    port=self.device_port,
    baudrate=self.baud_rate,
    timeout=0  # 非阻塞模式
)
```

### 5.2 定时器设置
```python
self.read_timer = self.create_timer(0.02, self.read_serial_callback)
# 20ms 周期，平衡实时性和 CPU 占用
```

### 5.3 Float32 小端序转换
```python
import struct
bytes_data = struct.pack('<f', float_value)  # '<' 表示小端序
```

### 5.4 校验和计算
```python
def calc_checksum(data_bytes: bytes) -> int:
    return sum(data_bytes) % 256
```

### 5.5 异常处理策略
- 串口打开失败：打印错误日志，抛出异常，节点退出
- 串口运行中断开：在 read 回调中捕获异常，打印错误日志，调用 `rclpy.shutdown()` 退出
- 校验和不匹配：调用 `ser.reset_input_buffer()` 清空缓冲区，丢弃数据

## 6. ROS 2 参数定义

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| device_port | string | /dev/ttyUSB0 | 串口设备路径 |
| baud_rate | integer | 115200 | 波特率 |

## 7. 文件结构

```
serial_driver/
├── __init__.py
└── serial_node.py    # 主节点文件，包含 SerialDriverNode 类和 main 函数
```

## 8. 依赖项

- `rclpy` - ROS 2 Python 客户端库
- `std_msgs` - 标准消息类型
- `pyserial` - 串口通信库
- `struct` - 二进制数据打包（Python 内置）
