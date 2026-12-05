"""把“这一帧看到的车”和“无线送来的车位置”汇成一份可供各模块共用的场地坐标。

main.py 先调用 observe_phase() 处理比赛阶段变化，再用 update_vision() 交入这一帧的观测。
同一帧若有多个框识别成同一个车号，保留置信度最高的那个，再对最近三次有效位置取平均。

snapshot() 用视觉结果作主来源。某辆对方车没有有效视觉点时，再尝试用最近 500 ms 的有效无线位置补齐。
返回 WorldSnapshot，其中 positions 保存厘米坐标，sources 标记该点来自 vision 还是 radio。
地图、串口和赛事决策据此读取同一轮的坐标。
"""

import time
from collections import deque
from types import MappingProxyType

from .constants import FIELD_HEIGHT_CM, FIELD_WIDTH_CM, MATCH_ACTIVE, RADIO_POSITION_IDS, ROBOT_IDS, opponent_team
from .types import WorldSnapshot


class WorldState:
    def __init__(self, team, hold_vision=False):
        self.team = team
        # 静态样例保留一张图的定位结果，连续输入由观测时效控制。
        self.hold_vision       = hold_vision
        self._tracks           = {}
        self._phase            = None
        self._match_started_at = None

    def observe_phase(self, referee):
        # 进入或退出比赛中阶段时清空视觉历史，避免下一局继承上一局位置。
        new_match = referee.phase == MATCH_ACTIVE and referee.phase_at != self._match_started_at
        if referee.phase != self._phase or new_match:
            if referee.phase == MATCH_ACTIVE or self._phase == MATCH_ACTIVE:
                self._tracks.clear()
            self._match_started_at = referee.phase_at
        self._phase = referee.phase

    def update_vision(self, observations, now=None):
        """处理同一帧的 CarObs 序列。按车号保留最高置信度观测，写入各车的短窗口。
        now 可供回放测试注入，正常运行用本地单调时钟。
        """
        if now is None:
            now = time.monotonic()
        # ===== 1. 筛选同帧观测 =====
        # 同一帧内，一个车号保留置信度最高的候选。
        best = {}
        for obs in observations:
            if obs.robot_id not in ROBOT_IDS:
                continue
            current = best.get(obs.robot_id)
            if current is None or obs.confidence > current.confidence:
                best[obs.robot_id] = obs

        # ===== 2. 写入各车滑窗 =====
        # 每辆车最多保留最近三次有效观测。超过 2 s 后重新开始平滑。
        for name, obs in best.items():
            # deque(maxlen=3) 会在写入第四个点时自动丢掉最旧的点。
            if name not in self._tracks:
                self._tracks[name] = deque(maxlen=3)
            window = self._tracks[name]
            if window and now - window[-1][0] > 2.0:
                window.clear()
            window.append((now, obs.x_cm, obs.y_cm))

    def snapshot(self, radio, referee, now=None):
        """返回本轮可供业务消费的 WorldSnapshot。
        radio.packets['0x0A01'] 示例为 {'length_valid': True, 'positions': {'hero': {'x': 120, 'y': 340}}}。
        无线车号由本机阵营的对方决定，x、y 是该链路传来的场地厘米坐标。只有符合报文时效、
        链路状态和场地边界要求的点才用于补位。
        """
        if now is None:
            now = time.monotonic()
        # ===== 1. 汇总有效视觉位置 =====
        positions = {}
        sources   = {}
        for name, window in self._tracks.items():
            if not self.hold_vision:
                last_seen_at    = window[-1][0]
                observation_age = now - last_seen_at
                is_fresh        = observation_age <= 2.0
                if not is_fresh:
                    continue

            # 有一帧即可出点。x 和 y 分别对滑窗内的样本求平均。
            x_samples = []
            y_samples = []
            for _, x, y in window:
                x_samples.append(x)
                y_samples.append(y)
            sample_count = len(window)
            x_average    = sum(x_samples) / sample_count
            y_average    = sum(y_samples) / sample_count
            positions[name] = (x_average, y_average)
            sources[name] = 'vision'

        # ===== 2. 用无线位置补齐缺失目标 =====
        self._add_radio_positions(radio, now, positions, sources)

        # ===== 3. 生成本轮快照 =====
        # MappingProxyType 把字典交给下游只读，避免有人改掉本轮的位置或来源。
        return WorldSnapshot(
            team=self.team,
            positions=MappingProxyType(positions),
            sources=MappingProxyType(sources),
            radio=radio,
            referee=referee,
            timestamp=now,
        )

    def _add_radio_positions(self, radio, now, positions, sources):
        # ===== 1. 检查链路和位置载荷 =====
        if not radio.link_alive:
            return

        packet = radio.packets.get('0x0A01')
        if not packet or packet.get('length_valid') is not True:
            return
        radio_positions = packet.get('positions')
        if not isinstance(radio_positions, dict):
            return

        # ===== 1.1 检查接收时间和小局归属 =====
        position_stamp = radio.received_at.get('0x0A01')
        if position_stamp is None:
            return
        packet_age = now - position_stamp
        if not 0 <= packet_age <= 0.5:
            return
        if self._match_started_at is not None:
            belongs_to_match = position_stamp >= self._match_started_at
            if not belongs_to_match:
                return

        # ===== 2. 逐车补齐缺失位置 =====
        opponent = opponent_team(self.team)
        for field, number in RADIO_POSITION_IDS.items():
            name = f'{opponent}{number}'
            if name in positions:
                continue

            point = radio_positions.get(field)
            if not isinstance(point, dict):
                continue
            x = point.get('x')
            y = point.get('y')
            if type(x) is not int or type(y) is not int:
                continue

            # ===== 2.1 过滤空坐标和越界坐标 =====
            # (0, 0) 代表未上报，越界点也不进入场地快照。
            if (x, y) == (0, 0):
                continue
            if x < 0 or x > FIELD_WIDTH_CM or y < 0 or y > FIELD_HEIGHT_CM:
                continue
            positions[name] = (x, y)
            sources[name] = 'radio'
