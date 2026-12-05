"""在视觉主程序和裁判串口之间收发数据。

接收线程从字节流中拼出完整帧，校验通过后更新 RefereeRx。main.py 调用 snapshot() 读取最新裁判状态。
主程序通过 publish() 交入本轮场地坐标和待发指令。发送线程按不超过 5 Hz 上报坐标，并处理待发指令。

ser_api.py 负责按协议编解码字节。本文件负责什么时候读、什么时候发，以及如何处理半包和比赛阶段变化。
配置 serial.mode=test 时仍执行封包流程，物理串口保持关闭。
"""

import logging
import time
from collections import deque
from dataclasses import replace
from threading import Event, Lock, Thread
from types import MappingProxyType

import serial

from radar.core.constants import MATCH_ACTIVE, ROBOT_IDS, opponent_team
from radar.core.types import RefereeRx

from .ser_api import Get_CRC8_Check_Sum, build_data_decision, build_data_radar_all, build_send_packet, receive_packet


LOG = logging.getLogger(__name__)


class RefereeLink:
    def __init__(self, team, mode, port):
        self.team     = team
        self.mode     = mode
        self.port     = port
        self._serial  = None
        self._stop    = Event()
        self._lock    = Lock()
        self._threads = []
        # 收包状态、最新坐标和待发指令共享同一把锁。解析缓冲只由接收线程操作。
        self._state        = RefereeRx()
        self._positions    = {}
        self._positions_at = float('-inf')
        self._pending      = deque()
        self._buffer       = bytearray()

    def start(self):
        # ===== 串口启动 =====
        # 测试模式也走封包节奏，但只启动发送模拟线程。
        targets = [self._send_loop]
        if self.mode == 'serial':
            self._serial = serial.Serial(self.port, 115200, timeout=0.1, write_timeout=0.2)
            targets.append(self._receive)
        elif self.mode != 'test':
            raise ValueError(f'未知串口模式 {self.mode}')
        if self._serial is None:
            LOG.info('裁判链路 测试模式')
        else:
            LOG.info('裁判链路 %s', self.port)
        for target in targets:
            thread = Thread(target=target, daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self):
        self._stop.set()
        for thread in self._threads:
            thread.join()
        if self._serial is not None:
            self._serial.close()

    def snapshot(self):
        with self._lock:
            return self._state

    def publish(self, world, commands):
        """由主线程提交位置映射和本轮指令列表。位置更新采用覆盖，指令按入队顺序交给发送线程。
        """
        with self._lock:
            # 主循环计算期间若裁判已切换阶段，丢弃这轮旧快照。
            if self._state.phase_at != world.referee.phase_at:
                return
            self._positions    = world.positions
            self._positions_at = world.timestamp
            if self._state.phase == MATCH_ACTIVE:
                self._pending.extend(commands)

    def _receive(self):
        try:
            while not self._stop.is_set():
                # 优先取走已到达的字节。缓冲为空时等一个字节或串口读超时。
                bytes_to_read = max(1, self._serial.in_waiting)
                data          = self._serial.read(bytes_to_read)
                if data:
                    self._feed(data)
        except (serial.SerialException, OSError):
            LOG.exception('裁判串口读取中断')
            self._stop.set()

    def _feed(self, data):
        """拼接串口收到的任意长度字节串，从帧头恢复完整帧，再派发已校验的载荷。

        按 N 字节载荷计，帧总长 = N + 9。字节均从 0 开始编号。
          0     帧首 0xA5       1~2   载荷长度 N，小端       3   序号
          4     CRC8           5~6   命令码，小端           7~(6+N) 载荷
          7+N、8+N            CRC16，小端
        CRC8 校验 0~3。CRC16 校验帧头、命令码与数据。载荷也可包含 0xA5，不能把它当成下一帧起点。
        """
        # ===== 1. 拼接串口数据并查找帧头 =====
        # 一次读取可能只有半帧，也可能有多帧。未收齐的尾部保留到下次。
        buffer = self._buffer
        buffer.extend(data)
        while buffer:
            start = buffer.find(b'\xA5')
            if start < 0:
                buffer.clear()
                break
            del buffer[:start]
            if len(buffer) < 5:
                break

            # ===== 2. 检查帧长与帧头 CRC =====
            # 载荷允许出现 0xA5，以帧长与 CRC 确认边界。
            # 总长为 5 字节帧头、2 字节命令码、载荷与 2 字节 CRC16。
            length = int.from_bytes(buffer[1:3], 'little') + 9
            # ===== 2.1 排除超长帧和 CRC8 错误 =====
            if length > 127:
                del buffer[0]
                continue
            expected_crc8 = Get_CRC8_Check_Sum(buffer[:4], 4)
            if expected_crc8 != buffer[4]:
                del buffer[0]
                continue
            if len(buffer) < length:
                break

            # ===== 3. 解码并更新裁判状态 =====
            # 线上的命令码是小端，调用编解码器时传高字节、低字节。
            command = (buffer[6], buffer[5])
            packet  = receive_packet(buffer[:length], command, info=False)
            if packet is None:
                del buffer[0]
                continue
            del buffer[:length]
            self._update_state(command, packet[1])

    def _update_state(self, command, payload):
        """解析本项目用到的裁判下行字段。command 按 (高字节, 低字节) 传入。

          0x0001  byte0[7:4] 比赛阶段，byte1~2 剩余时间（秒，小端）
          0x0003  红方前哨血量从 byte12 读，蓝方按 24 字节版或 32 字节版的表定位
          0x020C  对方 1、3、4 号取 byte0 的 bit0、2、3，哨兵取 bit5（旧单字节版取 bit4）
          0x020E  byte0[1:0] 易伤机会，bit2 易伤是否生效，byte0[4:3] 己方加密等级
                  byte1[3:1] 加固机会，旧单字节版缺此字段
        """
        now = time.monotonic()
        with self._lock:
            # replace 复制快照并替换指定字段。主线程手里已经拿到的旧快照仍可安全读取。
            state = self._state
            # ===== 处理裁判下行数据 =====
            if command == (0x02, 0x0C) and payload:
                enemy = opponent_team(self.team)
                # 0x020C 取对方四车标记位。双字节格式的哨兵在 bit5，旧单字节在 bit4。
                sentry_bit = 4
                if len(payload) >= 2:
                    sentry_bit = 5
                bits  = {1: 0, 3: 2, 4: 3, 7: sentry_bit}
                marks = {}
                for number, bit in bits.items():
                    robot_id = f'{enemy}{number}'
                    marks[robot_id] = (payload[0] >> bit) & 1
                self._state = replace(state, marks=MappingProxyType(marks))
            elif command == (0x02, 0x0E) and payload:
                # 0x020E byte0 的 bit0~1 为机会数、bit2 为易伤状态、bit3~4 为己方加密等级。
                flags = payload[0]
                vulnerability_chances = flags & 0b11
                vulnerability_active = bool(flags & 0b100)
                encryption_level = (flags >> 3) & 0b11
                # byte1 的 bit1~3 为加固剩余机会。旧单字节格式不提供该字段。
                fortify_chances = -1
                if len(payload) >= 2:
                    fortify_chances = (payload[1] >> 1) & 0b111
                self._state = replace(
                    state,
                    vulnerability_chances=vulnerability_chances,
                    vulnerability_active=vulnerability_active,
                    encryption_level=encryption_level,
                    fortify_chances=fortify_chances,
                    radar_status_at=now,
                )
            elif command == (0x00, 0x03) and len(payload) in (24, 32):
                # 0x0003 兼容 24 字节和 32 字节血量表，蓝方前哨站偏移随表长变化。
                blue_offset = 28
                if len(payload) == 24:
                    blue_offset = 16
                red_hp      = int.from_bytes(payload[12:14], 'little')
                blue_hp     = int.from_bytes(payload[blue_offset:blue_offset + 2], 'little')
                hp          = {'R': red_hp, 'B': blue_hp}
                self._state = replace(state, tower_hp=MappingProxyType(hp), tower_hp_at=now)
            elif command == (0x00, 0x01) and len(payload) >= 3:
                # 0x0001 首字节高四位表示比赛阶段，后两个字节是剩余秒数。
                phase  = payload[0] >> 4
                remain = int.from_bytes(payload[1:3], 'little')
                # 阶段变化给决策提供小局边界，同时丢弃上一阶段待发请求。
                phase_at = state.phase_at
                if phase != state.phase:
                    phase_at = now
                    self._pending.clear()
                    self._positions = {}
                self._state = replace(state, phase=phase, remain_time=remain,
                                      phase_at=phase_at, phase_seen_at=now)

    def _send_loop(self):
        # ===== 固定周期发送 =====
        seq = 0
        try:
            while not self._stop.is_set():
                # ===== 1. 取最新坐标和本轮待发指令 =====
                with self._lock:
                    now = time.monotonic()
                    # 主循环超过 2 s 未发布快照时，把对应位置槽填零。
                    positions = {}
                    if now - self._positions_at <= 2:
                        positions = self._positions
                    outgoing = {}
                    for robot_id in ROBOT_IDS:
                        outgoing[robot_id] = positions.get(robot_id, (0, 0))
                    feedback = self._state
                    command  = None

                    # ===== 1.1 取出一条本局待发指令 =====
                    # 最近一次阶段反馈未过期时，每轮最多取一条赛事指令。
                    if self._pending and now - feedback.phase_seen_at <= 3:
                        command = self._pending.popleft()

                # ===== 2. 发送坐标与可选赛事指令 =====
                # 0x0305 发送 48 字节场地坐标，阵营槽位由 ser_api 排列。
                positions_payload = build_data_radar_all(outgoing, self.team)
                seq               = self._send_frame(positions_payload, seq, (0x03, 0x05))

                # ===== 2.1 有待发赛事指令时再封包 =====
                if command is not None:
                    key = command.verification_key
                    # 0x0121 作为 0x0301 的交互内容发送。密钥类型 2 表示提交服务器验证。
                    key_command = 0
                    key_bytes   = None
                    if key:
                        key_command = 2
                        key_bytes   = key.encode('ascii')
                    payload = build_data_decision(
                        self.team, command.vulnerability_count, key_command, key_bytes,
                        command.fortify_count, command.fortify_center,
                    )
                    seq = self._send_frame(payload, seq, (0x03, 0x01))
                # 坐标上报协议上限为 5 Hz，发送完成后至少等待 200 ms。
                self._stop.wait(0.2)
        except (serial.SerialException, OSError):
            LOG.exception('裁判串口写入中断')
            self._stop.set()

    def _send_frame(self, payload, seq, command):
        packet, next_seq = build_send_packet(payload, seq, command)
        if self._serial is None:
            LOG.debug('模拟裁判发包 0x%02X%02X，载荷 %d 字节', *command, len(payload))
        else:
            self._serial.write(packet)
        return next_seq
