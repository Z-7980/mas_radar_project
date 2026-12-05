# -*- coding: utf-8 -*-
"""把 RadioSnapshot 画成一张无线状态图。

主程序的 OpenCV 信息窗口和独立无线监控工具都调用 draw_rf_panel()。
报文、心跳和事件来自 rf_link.py，绘制结果是一张可直接显示或拼接的 BGR 图片。
"""

import time

import cv2
import numpy as np

from radar.core.constants import opponent_team

# ===== 面板尺寸和报文标题 =====
W = 1080
H = 300

_CELLS = (
    ("0x0A01", "对方位置"),
    ("0x0A02", "对方血量"),
    ("0x0A03", "对方弹量"),
    ("0x0A04", "场地经济"),
    ("0x0A05", "增益状态"),
    ("0x0A06", "干扰密钥"),
)
# 命令码已有专门的标题，密钥只在顶部显示是否收到。
_META_KEYS = {"cmd", "payload_len", "length_valid", "key"}

# OpenCV 颜色的三个分量按蓝、绿、红排列。
_GREEN  = (0, 200, 0)
_YELLOW = (0, 200, 230)
_RED    = (0, 0, 255)
_GRAY   = (120, 120, 120)
_CYAN   = (255, 220, 0)
_WHITE  = (255, 255, 255)

_FONT = cv2.FONT_HERSHEY_SIMPLEX


def _age_color(age_seconds):
    if age_seconds is None:
        return _RED
    if age_seconds <= 1.5:
        return _GREEN
    if age_seconds <= 4.0:
        return _YELLOW
    return _RED


def _age_text(received_at):
    """返回（显示文字，距收到数据的秒数）。"""
    if received_at is None:
        return "never", None

    age_seconds = time.monotonic() - received_at
    if age_seconds < 1.0:
        age_ms = int(age_seconds * 1000)
        return f"{age_ms}ms", age_seconds
    # .1f 表示保留一位小数，例如 2.3s。
    return f"{age_seconds:.1f}s", age_seconds


def _format_packet_fields(packet, max_items=6):
    """把一条报文拆成几段短文字，例如 hp(100,180)。"""
    items = []
    if not isinstance(packet, dict):
        if packet:
            text = str(packet)
            items.append(text[:40])
        return items

    for field_name, field_value in packet.items():
        if field_name in _META_KEYS:
            continue

        if isinstance(field_value, dict):
            # 逐个把嵌套字典的值变成文字，再用逗号连起来。
            value_texts = []
            for value in field_value.values():
                value_texts.append(str(value))
            joined_values = ",".join(value_texts)
            field_text    = f"{field_name}({joined_values})"
            items.append(field_text)
        elif isinstance(field_value, (list, tuple)):
            values = list(field_value)
            items.append(f"{field_name}{values}")
        elif field_value is not None:
            items.append(f"{field_name}={field_value}")

        if len(items) >= max_items:
            break
    return items


def _wrap_lines(items, width_chars=40, max_lines=4):
    """把报文短文字按格子的宽度排列，过长的单项只保留前半段。"""
    lines        = []
    current_line = ""
    for item in items:
        next_line = f"{current_line} {item}".strip()
        if len(next_line) <= width_chars:
            current_line = next_line
            continue

        # 当前行放不下这一项。先保存当前行，再从这一项开始换行。
        if current_line:
            lines.append(current_line)
        current_line = item[:width_chars]

    if current_line:
        lines.append(current_line)

    visible_lines = lines[:max_lines]
    if not visible_lines:
        return ["-"]
    return visible_lines


def draw_rf_panel(radio):
    """用无线快照画面板，返回一张可直接显示的 OpenCV 图片。"""
    # 图像形状依次是高、宽、颜色通道数。用同一个灰色填满背景。
    img    = np.zeros((H, W, 3), dtype=np.uint8)
    img[:] = (24, 24, 24)

    if not radio.ok:
        message = "RF LINK  DISABLED (socket init failed, main radar unaffected)"
        cv2.putText(img, message, (10, 30), _FONT, 0.6, _RED, 1)
        return img

    now = time.monotonic()

    # ===== 1. 显示链路、等级与心跳 =====
    if radio.link_alive:
        link_color = _GREEN
        link_text  = "LINK OK"
    else:
        link_color = _RED
        link_text  = "LINK LOST"

    cv2.rectangle(img, (8, 8), (150, 34), link_color, -1)
    cv2.putText(img, link_text, (14, 28), _FONT, 0.6, (0, 0, 0), 2)

    # ===== 1.1 显示对方队伍、对方主机、信号等级 =====
    peer_host, peer_port = radio.peer
    peer_text  = f"peer {peer_host}:{peer_port}"
    other_team = opponent_team(radio.team)
    team_text  = f"own {radio.team} -> demod opp {other_team}"
    level_text = f"lvl {radio.rx_level}(tgt {radio.target_level})"

    cv2.putText(img, peer_text, (164, 28), _FONT, 0.5, _WHITE, 1)
    cv2.putText(img, team_text, (380, 28), _FONT, 0.5, _WHITE, 1)
    cv2.putText(img, level_text, (600, 28), _FONT, 0.5, _CYAN, 1)

    # ===== 1.2 显示赛事密钥接收状态 =====
    # 链路在线且收到密钥时显示 READY。
    key_text  = "PW ----"
    key_color = _GRAY
    if radio.link_alive and radio.opponent_key:
        key_text  = "PW READY"
        key_color = _GREEN

    cv2.putText(img, key_text, (760, 28), _FONT, 0.5, key_color, 1)

    # ===== 1.3 显示最近一次心跳距现在多久 =====
    heartbeat_text, heartbeat_age = _age_text(radio.last_status_at)
    heartbeat_color = _age_color(heartbeat_age)

    cv2.putText(img, f"hb {heartbeat_text}", (940, 28), _FONT, 0.5, heartbeat_color, 1)

    # ===== 1.4 显示报文、受击和心跳计数 =====
    counts_text = f"pkt {radio.packet_count}  hit {radio.hit_count}  st {radio.status_count}"
    cv2.putText(img, counts_text, (10, 54), _FONT, 0.45, _GRAY, 1)

    # ===== 2. 显示各命令的最新报文 =====
    cell_width  = 356
    cell_height = 112
    columns     = 3
    gap         = 4
    first_row_y = 64

    for index, (command, title) in enumerate(_CELLS):
        # ===== 2.1 算出格子位置并画边框 =====
        # 每行三格。比如第 4 号格（从 0 数）在第 1 行、第 1 列。
        row    = index // columns
        column = index % columns
        left   = gap + column * (cell_width + gap)
        top    = first_row_y + row * (cell_height + gap)
        right  = left + cell_width
        bottom = top + cell_height

        cv2.rectangle(img, (left, top), (right, bottom), (60, 60, 60), 1)

        # ===== 2.2 显示命令码、标题与报文时效 =====
        # 用同一个命令码查报文内容和接收时间。
        packet      = radio.packets.get(command)
        received_at = radio.received_at.get(command)
        age_seconds = None
        if received_at is not None:
            age_seconds = now - received_at
        age_text, _ = _age_text(received_at)
        age_color = _age_color(age_seconds)

        cv2.putText(img, f"{command} {title}", (left + 6, top + 20), _FONT, 0.5, _CYAN, 1)
        cv2.putText(img, age_text, (right - 70, top + 20), _FONT, 0.45, age_color, 1)

        # ===== 2.3 写入报文内容 =====
        text_x = left + 6
        text_y = top + 44
        if not packet:
            cv2.putText(img, "(waiting)", (text_x, text_y), _FONT, 0.42, _GRAY, 1)
            continue

        # 先准备内容，再分行，最后逐行画字。每行往下移动 18 个像素。
        field_items = _format_packet_fields(packet)
        text_lines  = _wrap_lines(field_items)
        for line in text_lines:
            cv2.putText(img, line, (text_x, text_y), _FONT, 0.42, _WHITE, 1)
            text_y += 18

    # ===== 3. 显示最近受击事件 =====
    # 列表按接收顺序保存，[-4:] 取最后四条。
    hits       = radio.recent_hits[-4:]
    hits_text  = "hits: none"
    hits_color = _GRAY
    if hits:
        hit_items = []
        for x, y, zone, received_at in hits:
            age_seconds = now - received_at
            hit_text    = f"({x},{y},z{zone},{age_seconds:.1f}s)"
            hit_items.append(hit_text)
        hits_text  = "hits: " + " ".join(hit_items)
        hits_color = _YELLOW

    cv2.putText(img, hits_text, (8, H - 10), _FONT, 0.42, hits_color, 1)
    return img
