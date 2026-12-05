"""使用物理串口重复发送一组固定的雷达坐标，用于台架收包验证。

从 mas_radar_vision 运行 python -m tools.serial.serial_example_send。脚本一启动就打开 COM19，
按红方发送者的槽位顺序打包 0x0305。发送时只在 B1 槽填入固定坐标，其余槽填零。
每发一帧就在终端显示它的十六进制，间隔 200 ms，按 Ctrl+C 停止。

正常录像调试由 main.py 的串口模式 test 完成。这个示例直接写真实串口，适合接台架接收器。
"""

import time

import serial
from radar.core.constants import ROBOT_IDS
from radar.comm.ser_api import build_send_packet, build_data_radar_all

# ===== 1. 打开台架串口 =====
ser = serial.Serial('COM19', 115200, timeout=1)  # 根据实际情况修改串口号和波特率
seq = 0
while True:
    # ===== 2. 生成固定坐标，封包后发送 =====
    positions = dict.fromkeys(ROBOT_IDS, (0, 0))
    # 这里使用测试坐标，单位 cm。接收端可用它核对 B1 的字节偏移。
    positions['B1'] = (20, 10)
    data = build_data_radar_all(positions, 'R')
    packet, seq = build_send_packet(data, seq, (0x03, 0x05))

    # ===== 2.1 写入串口并按 200 ms 间隔发送 =====
    ser.write(packet)
    print(packet.hex())
    time.sleep(0.2)
