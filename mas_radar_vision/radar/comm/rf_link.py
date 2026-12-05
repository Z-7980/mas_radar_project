"""接通 A 机视觉端与 B 机无线端之间的有线 UDP 通道。

B 机的 udp_bridge.py 送来已经解码的业务包、心跳和诊断事件。这里按到达时刻缓存最新内容。
A 机也会定期把目标阵营和接收等级发给 B 机。main.py 和无线监控工具用 snapshot() 读取 RadioSnapshot。

链路和报文是否过期都用 A 机本地接收时间判断。无线位置能否补入地图，由 world_state.py 判断。
"""

import json
import logging
import socket
import time
from collections import deque
from threading import Event, Lock, Thread
from types import MappingProxyType

from radar.core.constants import opponent_team
from radar.core.types import RadioSnapshot


# ===== A/B 机 UDP 接口 =====
# A 端监听 53200，配置消息发往 B 端 53201，两端沿用 v1 JSON。
PROTOCOL_VERSION = 1
DEFAULT_PEER_HOST = '192.168.3.20'
DEFAULT_PEER_PORT = 53201
DEFAULT_LISTEN_PORT = 53200
_LINK_TIMEOUT = 3.0
_PACKET_IDS = {'0x0A01', '0x0A02', '0x0A03', '0x0A04', '0x0A05', '0x0A06'}
LOG = logging.getLogger(__name__)


class RfLinkClient:
    def __init__(self, *, own_team, peer_host=DEFAULT_PEER_HOST, peer_port=DEFAULT_PEER_PORT,
                 listen_host='0.0.0.0', listen_port=DEFAULT_LISTEN_PORT, config_interval=1.0):
        # ===== 1. 保存对端与初始链路状态 =====
        self.peer_addr       = (peer_host, peer_port)
        self.config_interval = config_interval
        self._team           = own_team
        self._target         = 1
        self._status_at      = None
        self._rx_level       = None
        self._packet_count   = 0
        self._hit_count      = 0
        self._status_count   = 0

        # ===== 1.1 初始化报文缓存和线程状态 =====
        # 缓存每类命令最新解码结果和本地接收时间，命中事件只保留最近八条。
        self._packets = {}
        self._times   = {}
        self._hits    = deque(maxlen=8)
        self._lock    = Lock()
        self._stop    = Event()
        self._threads = []

        # ===== 2. 打开 UDP 收发套接字 =====
        # 两端端口约定固定；B 机的上行源端口可由系统分配。
        self._recv_sock = self._send_sock = None
        self.ok = False
        try:
            self._peer_ip   = socket.gethostbyname(peer_host)
            self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._recv_sock.bind((listen_host, listen_port))
            self._recv_sock.settimeout(0.25)
            self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.ok         = True
        # 网络初始化失败时关闭已建 socket，视觉端可以继续取帧和定位。
        except OSError as exc:
            self.stop()
            LOG.warning('无线 UDP 初始化失败：%s', exc)

    def start(self):
        if self.ok:
            for target in (self._receive, self._send_config):
                thread = Thread(target=target, daemon=True)
                thread.start()
                self._threads.append(thread)

    def stop(self):
        self._stop.set()
        for thread in self._threads:
            thread.join()
        for sock in (self._recv_sock, self._send_sock):
            if sock is not None:
                sock.close()

    def set_team(self, team):
        with self._lock:
            if team != self._team:
                # 切阵营先清掉旧报文、命中和心跳，等待新链路状态。
                self._team = team
                self._packets.clear()
                self._times.clear()
                self._hits.clear()
                self._status_at = None
                self._rx_level  = None

    def set_target_level(self, level):
        with self._lock:
            self._target = max(1, min(3, level))

    def snapshot(self):
        """返回一次锁内读取的 RadioSnapshot。主线程可以同时取得报文、接收时刻和链路状态。
        link_alive 是心跳是否仍新鲜，业务数据是否过期还需用 received_at 单独判断。
        """
        with self._lock:
            # ===== 1. 判断心跳与解调等级 =====
            # 心跳超过 3 s 标记链路失活，界面仍能看到旧报文的时效。
            alive = False
            if self._status_at is not None:
                heartbeat_age = time.monotonic() - self._status_at
                alive         = heartbeat_age <= _LINK_TIMEOUT

            rx_level = None
            if alive:
                rx_level = self._rx_level

            # ===== 2. 读取最近的赛事字段 =====
            opponent_key = None
            verification = self._packets.get('0x0A06', {})
            if verification.get('length_valid') is True:
                key = verification.get('key')
                if isinstance(key, str):
                    opponent_key = key

            # ===== 3. 生成只读通信快照 =====
            return RadioSnapshot(
                ok=self.ok,
                link_alive=alive,
                team=self._team,
                peer=self.peer_addr,
                target_level=self._target,
                rx_level=rx_level,
                last_status_at=self._status_at,
                packet_count=self._packet_count,
                hit_count=self._hit_count,
                status_count=self._status_count,
                packets=MappingProxyType(self._packets.copy()),
                received_at=MappingProxyType(self._times.copy()),
                recent_hits=tuple(self._hits),
                opponent_key=opponent_key,
            )

    # ===== 下行配置 =====
    def _send_config(self):
        seq = 0
        while not self._stop.is_set():
            # ===== 1. 读取要发送的阵营与等级 =====
            with self._lock:
                # B 机要解调的是对方阵营，无线端用 red 或 blue 字符串。
                team   = 'red' if opponent_team(self._team) == 'R' else 'blue'
                target = self._target

            # ===== 2. 组装配置并发给 B 机 =====
            seq = (seq + 1) & 0xFFFFFFFF
            message = {'v': PROTOCOL_VERSION, 'type': 'config', 'seq': seq, 'ts': time.time(),
                       'team': team, 'interference_level': target}
            try:
                self._send_sock.sendto(json.dumps(message).encode('utf-8'), (self._peer_ip, self.peer_addr[1]))
            except OSError as exc:
                LOG.debug('无线 UDP 配置发送失败：%s', exc)
            self._stop.wait(self.config_interval)

    # ===== 上行接收 =====
    def _receive(self):
        while not self._stop.is_set():
            # ===== 1. 等待对端数据报 =====
            try:
                raw, source = self._recv_sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break

            # ===== 2. 核对来源与协议版本 =====
            # 对端应来自配置的 IP，上行源端口由 B 机自行分配。
            if source[0] != self._peer_ip:
                continue
            try:
                message = json.loads(raw)
            except (ValueError, RecursionError):
                continue
            if isinstance(message, dict) and message.get('v') == PROTOCOL_VERSION:
                self._handle_uplink(message)

    def _handle_uplink(self, message):
        now = time.monotonic()
        with self._lock:
            msg_type = message.get('type')
            # packet 是 0x0A01~0x0A06 业务包，status 则负责更新链路心跳。
            if msg_type == 'packet':
                cmd  = message.get('cmd')
                data = message.get('data')
                if isinstance(cmd, str) and cmd in _PACKET_IDS and isinstance(data, dict):
                    self._packets[cmd] = data
                    self._times[cmd] = now
                    self._packet_count += 1

            # status 记录 B 机回报的等级和本机收到心跳的时刻。
            elif msg_type == 'status':
                level = message.get('rx_level')
                if type(level) is int and 1 <= level <= 3:
                    self._rx_level = level
                else:
                    self._rx_level = None
                self._status_at = now
                self._status_count += 1
            # hit 只进入诊断窗口缓存。加固算法使用单独核实过的受击统计。
            elif msg_type == 'hit':
                x      = message.get('x')
                y      = message.get('y')
                region = message.get('region', message.get('zone', 0))
                if type(x) is int and type(y) is int and type(region) is int:
                    self._hits.append((x, y, region, now))
                    self._hit_count += 1
