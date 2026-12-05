"""定义不同模块交接时使用的数据对象。看到陌生的字段名，可以来这里查。

- CarObs 和 VisionResult 由视觉流水线生成，保存观察到的车号、场地坐标、预览及处理耗时。
- RadioSnapshot 和 RefereeRx 保存通信模块最近读到的无线与裁判状态。时效用本机单调时钟计算。
- WorldSnapshot 由状态融合生成，给地图、赛事决策和串口发送使用。
- DecisionCmd 由决策模块生成，交给裁判串口。场地位置用厘米，加固圆心用装甲板局部毫米坐标。
"""

from __future__ import annotations

# dataclass 自动生成构造函数。frozen=True 表示创建后不能重新给字段赋值。
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Mapping

if TYPE_CHECKING:
    import numpy as np


# 场地坐标 (x_cm, y_cm)，y 随场地短边正向增大。
Position = tuple[float, float]


@dataclass(frozen=True)
class CarObs:
    # 单车单帧观测。置信度用于同帧同编号的候选比较。
    robot_id: str
    x_cm: float
    y_cm: float
    confidence: float


@dataclass(frozen=True)
class VisionResult:
    # 单帧预览、原始观测列表和处理耗时（秒）。
    preview: np.ndarray
    observations: tuple[CarObs, ...]
    elapsed: float


@dataclass(frozen=True)
class RadioSnapshot:
    # ===== 链路身份与心跳 =====
    ok: bool              = False
    link_alive: bool      = False
    team: str             = 'B'
    peer: tuple[str, int] = ('', 0)
    # 下发给 B 机的目标等级与 B 机回报的实际接收等级。
    target_level: int            = 1
    rx_level: int | None         = None
    last_status_at: float | None = None

    # ===== 收包计数与最新报文 =====
    packet_count: int           = 0
    hit_count: int              = 0
    status_count: int           = 0
    packets: Mapping[str, dict] = field(default_factory=dict)
    # 按命令码记录本地单调时钟时间，与发端 JSON 的 ts 分开。
    received_at: Mapping[str, float] = field(default_factory=dict)
    recent_hits: tuple[tuple[int, int, int, float], ...] = ()
    opponent_key: str | None = None


@dataclass(frozen=True)
class RefereeRx:
    # ===== 标记、血量和比赛阶段 =====
    # 标记和前哨站血量在首次收到对应裁判报文后填入。
    marks: Mapping[str, int]    = field(default_factory=dict)
    tower_hp: Mapping[str, int] = field(default_factory=dict)
    phase: int | None           = None
    remain_time: int            = 420                         # 剩余时间，单位 s

    # ===== 裁判反馈的机会与等级 =====
    # 未取得机会数时使用 -1，等级未同步时使用 None。
    vulnerability_chances: int   = -1
    vulnerability_active: bool   = False
    encryption_level: int | None = None           # 己方加密等级，对应对方干扰波难度
    fortify_chances: int         = -1

    # ===== 各类裁判报文的接收时间 =====
    # phase_at 标识阶段开始，phase_seen_at 随阶段心跳刷新。
    phase_at: float | None        = None
    phase_seen_at: float | None   = None
    radar_status_at: float | None = None           # 0x020E 最近一次接收时刻
    tower_hp_at: float | None     = None               # 0x0003 最近一次接收时刻


@dataclass(frozen=True)
class WorldSnapshot:
    team: str
    # 同一快照内的坐标和来源分别供标点、显示和联调追溯使用。
    positions: Mapping[str, Position]
    sources: Mapping[str, str]
    radio: RadioSnapshot
    referee: RefereeRx
    timestamp: float


@dataclass(frozen=True)
class DecisionCmd:
    # 0x0121 的两个计数器按小局累计，圆心使用板面毫米坐标。
    vulnerability_count: int        = 0
    fortify_count: int              = 0
    fortify_center: tuple[int, int] = (0, 0)
    verification_key: str | None    = None
