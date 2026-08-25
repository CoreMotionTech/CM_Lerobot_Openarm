import serial
import time

# ===================== 请改成你的串口参数 =====================
PORT = "/dev/ttyACM0"  # Windows 填 "COM3" 这类
BAUDRATE = 1000000
TIMEOUT = 1

# 初始化串口
ser = serial.Serial(PORT, BAUDRATE, timeout=TIMEOUT)
# time.sleep(0.5)  # 等待串口稳定

ip='192.168.4.1', port=80
client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
client.connect((ip, port))
time.sleep(0.01)

def send_and_receive(hex_command):
    """发送十六进制指令 → 等待返回 → 读取并打印"""
    # 1. 清空缓冲区（防止读到上一次的数据）
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    # 2. 把 hex 字符串转成字节
    cmd_bytes = bytes.fromhex(hex_command)

    # 3. 发送
    ser.write(cmd_bytes)
    print(f"✅ 发送: {hex_command}")

    # 4. 等待数据返回（等待至少 1 字节）
    time.sleep(0.001)  # 根据设备调整，一般 20~100ms 足够

    # 5. 读取所有返回数据
    read_bytes = ser.readline()
    read_hex = read_bytes.hex()

    # 6. 打印
    print(f"📥 返回: {read_hex}\n")

    return read_hex

def _commmon(self, command_array):

    client.sendall(bytearray(command_array))
    print(f"✅ 发送: {command_array}")

    read_bytes = client.recv()
    read_hex = read_bytes.hex()

    print(f"📥 返回: {read_hex}\n")

    return read_hex

# ===================== 发送你的两条指令 =====================
# 指令1
send_and_receive("FD FD 04 04 01 02 FE")
send_and_receive("FD FD 04 04 01 03 FE")
send_and_receive("FD FD 04 04 01 04 FE")
send_and_receive("FD FD 04 04 01 05 FE")
send_and_receive("FD FD 04 04 01 06 FE")
send_and_receive("FD FD 04 04 01 07 FE")
send_and_receive("FD FD 04 04 01 08 FE")
send_and_receive("FD FD 04 04 01 01 FE")
send_and_receive("FD FD 04 04 02 02 FE")
send_and_receive("FD FD 04 04 02 03 FE")
send_and_receive("FD FD 04 04 02 04 FE")
send_and_receive("FD FD 04 04 02 05 FE")
send_and_receive("FD FD 04 04 02 06 FE")
send_and_receive("FD FD 04 04 02 07 FE")
send_and_receive("FD FD 04 04 02 08 FE")
send_and_receive("FD FD 04 04 02 01 FE")

# 关闭串口
ser.close()