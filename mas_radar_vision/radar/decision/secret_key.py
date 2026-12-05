"""检查从 B 机收到的赛事字段是否可以提交裁判。

manager.py 把本轮快照和小局开始时间交给 step()。本文件核对接收时间、格式、重复提交和冷却。
通过时返回待提交的字符串，其余情况返回 None。后续封包和实际发送由裁判链路完成。
"""


class SecretKey:
    def __init__(self):
        # 本局已经提交过的值由集合去重，小局切换时由管理器重建。
        self._reported    = set()
        self._last_report = float('-inf')

    def step(self, world, match_started_at):
        # ===== 1. 检查链路与接收时效 =====
        radio = world.radio
        stamp = radio.received_at.get('0x0A06')
        key   = radio.opponent_key
        now   = world.timestamp
        # 核对来源状态和本局时间窗，超过 2 s 的接收值不提交。
        if not radio.link_alive or stamp is None or not match_started_at <= stamp <= now or now - stamp > 2:
            return None

        # ===== 2. 检查赛事载荷格式 =====
        # 核对赛事载荷格式，编码前确认是 6 位 ASCII 字母数字。
        if not key or len(key) != 6 or not key.isascii() or not key.isalnum():
            return None

        # ===== 3. 去重与冷却 =====
        # 遵守 10 s 冷却，通过后才写入本局记录。
        if key in self._reported or now - self._last_report < 10:
            return None

        # ===== 3.1 记录已选定的待发值与时间 =====
        self._reported.add(key)
        self._last_report = now
        return key
