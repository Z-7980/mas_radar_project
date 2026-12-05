"""在台架上用物理串口接收裁判帧，按指定命令码打印载荷。

从 mas_radar_vision 运行 python -m tools.serial.serial_example_receive。启动后打开 COM19，
只选择 expected_cmd_id1 指定的帧，当前值为 0x0303。通过校验的载荷会在终端显示为十六进制。

这是早期的收包示例，用后一处 0xA5 作为当前帧的切分位置。载荷含 0xA5 或最后一帧后面没有
新帧头时，结果可能不完整。正式接收流程见 radar/comm/referee_link.py 的 _feed()。
"""

import time
import serial
from radar.comm.ser_api import receive_packet

# ===== 1. 打开串口并选定要看的命令码 =====
ser              = serial.Serial('COM19', 115200, timeout=1)  # 串口波特率 115200
expected_cmd_id1 = [0x03, 0x03]  # 当前只看 0x0303
buffer           = b''  # 初始化缓冲区

# ===== 2. 追加已收到的字节并尝试找帧 =====
while True:
    # 从串口读取数据
    received_data = ser.read_all()  # 取出当前串口缓冲中已到达的字节
    # 将读取到的数据添加到缓冲区中
    buffer += received_data

    # ===== 2.1 从累计字节中查找帧头 =====的位置
    sof_index = buffer.find(b'\xA5')

    while sof_index != -1:
        # 如果找到帧头，尝试解析数据包
        if len(buffer) >= sof_index + 5:  # 至少需要5字节才能解析帧头
            # 从帧头开始解析数据包
            packet_data = buffer[sof_index:]

            # 查找下一个帧头的位置
            next_sof_index = packet_data.find(b'\xA5', 1)

            if next_sof_index != -1:
                # 旧示例尝试用下一个 0xA5 分帧，再交给 receive_packet 校验。
                packet_data = packet_data[:next_sof_index]
                # print(packet_data)
            else:
                # 如果没找到下一个帧头，说明当前帧头到末尾不是一个完整的数据包
                break

            # ===== 3. 校验并打印符合命令码的载荷 =====
            result1 = receive_packet(packet_data, expected_cmd_id1, info=True)  # info=True 会打印解析失败原因
            if result1 is not None:
                received_cmd_id1, received_data1, received_seq1 = result1

                # received_data1[0]=bytes(0x30)
                # received_data1 = b'\x10\x21\x00\x00\x00'
                # received_data1 = list(received_data1)

                # print("成功接收到命令ID为{}的数据包，数据为{}，序列号为{}".format(received_cmd_id1, received_data1, received_seq1))

                # result = (list(received_data1)[1] & 0b1100000) >> 5
                # ===== 3.1 将载荷逐字节显示为十六进制 =====
                hex_representation = ' '.join(format(byte, '02X') for byte in received_data1)
                print(hex_representation)
                # for received_datas in received_data1:
                #     print(received_datas)
            # 从缓冲区中移除已解析的数据包
            buffer = buffer[sof_index + len(packet_data):]

            # 继续寻找下一个帧头的位置
            sof_index = buffer.find(b'\xA5')

        else:
            # 缓冲区中的数据不足以解析帧头，继续读取串口数据
            break

    time.sleep(1)  # 解析频率为1hz



