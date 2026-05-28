import serial
import struct
import time

# 连到虚拟串口的另一头 (请根据第一步显示的实际数字修改！)
mock_ser = serial.Serial('/dev/pts/5', 115200, timeout=0.1)
print("单片机替身已上线，等待接收 ROS 2 指令...")

try:
    while True:
        # 1. 假装单片机在接收指令
        if mock_ser.in_waiting > 0:
            data = mock_ser.read(mock_ser.in_waiting)
            print(f"[下行] 收到上位机指令 (Hex): {data.hex()}")
            
        # 2. 假装单片机在定时发送 GPIO 状态
        # 每隔 1 秒，轮流发送高低电平
        current_state = int(time.time()) % 2 
        
        # 按照考核要求打包上行帧: 0x54 0xA5 [状态] [校验和]
        checksum = (0x54 + 0xA5 + current_state) % 256
        frame = bytes([0x54, 0xA5, current_state, checksum])
        
        mock_ser.write(frame)
        print(f"[上行] 发送虚假电平状态: {'高' if current_state else '低'} ({frame.hex()})")
        time.sleep(1)

except KeyboardInterrupt:
    mock_ser.close()
    print("替身下线")