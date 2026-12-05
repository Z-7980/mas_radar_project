"""每轮根据裁判状态决定有没有新的赛事请求。

main.py 把一份 WorldSnapshot 交给 step()。本文件先确认比赛阶段和裁判状态是否有效，
切换小局时重置本局计数。状态有效时检查易伤和密钥验证请求。

没有新动作时返回空列表。有新动作时返回只含一条 DecisionCmd 的列表。加固字段使用协议默认值。
主程序把它交给 referee_link.py，串口线程负责发送。
"""

from radar.core.constants import MATCH_ACTIVE
from radar.core.types import DecisionCmd

from .secret_key import SecretKey
from .vulnerability import Vulnerability


class DecisionManager:
    def __init__(self):
        self._match = None

    def step(self, world):
        """用最新场地快照计算本轮动作。无新动作返回空列表。
        密钥验证请求也携带当前易伤计数，保持本局计数连续。
        """
        # ===== 1. 根据裁判阶段划分小局 =====
        rx  = world.referee
        now = world.timestamp
        if rx.phase != MATCH_ACTIVE or rx.phase_at is None:
            self._match = None
            return []
        if rx.phase_seen_at is None or now - rx.phase_seen_at > 3:
            return []

        # ===== 1.1 切换小局时重置计数与策略状态 =====
        # 同一阶段的心跳只刷新 phase_seen_at，phase_at 变化才重置策略。
        if self._match != rx.phase_at:
            self._match         = rx.phase_at
            self._vulnerability = Vulnerability()
            self._key           = SecretKey()
            # 0x0121 靠计数器从上一值加 1 来触发，两个计数各自递增，本局起点为 0。
            # 先提交一帧全零指令，使下一次动作从 0 到 1。上一小局的计数不带到下一小局。
            return [DecisionCmd()]

        # ===== 2. 等待本局有效的 0x020E =====
        # 裁判状态超过 2 s 时暂停生成新的请求。
        if rx.radar_status_at is None or not self._match <= rx.radar_status_at <= now:
            return []
        if now - rx.radar_status_at > 2:
            return []

        # ===== 3. 将易伤和密钥验证的本轮变化合并成一条 0x0121 =====
        vulnerable = self._vulnerability.step(world)
        key        = self._key.step(world, self._match)
        if not vulnerable and not key:
            return []

        # ===== 3.1 生成请求，带上本局当前的易伤计数 =====
        command = DecisionCmd(
            vulnerability_count=self._vulnerability.count,
            verification_key=key,
        )
        return [command]
