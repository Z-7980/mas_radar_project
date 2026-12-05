# -*- coding: utf-8 -*-
"""从裁判串口记录装甲受击位置，为加固策略提供可回放的实验数据。

在 mas_radar_vision 中运行：
    python3 -m tools.armor.record_armor_hits --port /dev/ttyUSB0 --trial spin_01 --batch burst_01
默认使用 115200、8N1。按 2027 通信协议 V1.0.0 表 1-16 解析 0x0206。
该消息由受击机器人的裁判链路提供，当前解析支持电控透传完整 0xA5 帧。
若电控重新封包，需按最终约定适配解析。原始字节表会保留实际收到的所有内容。

每次运行创建独立目录，Ctrl+C 结束。一次运行对应一个人工标注的实验批次，
改变实验条件或开始下一批时重新启动。连续采集多梭时，batch 应标成 continuous，
并用同步录像补充每梭的边界。接收时间是电脑读到数据的时间，不能代替弹丸命中时刻。

输出文件：
    session.json   保存试验编号、双方设备、运动状态、串口设置及备注。
    raw_chunks.csv 保存每次读取的原始字节和接收时间，可还原坏帧、其他消息和残帧。
    hits.csv       保存通过 CRC 的 0x0206，包括非弹丸伤害和重复候选标记。
采集完成后，由同目录的 replay_armor_hits.py 加载 CSV 进行本地规则收益回放。

坐标按有符号 int16 解码，单位 mm，原点为检测面左下角，x 向右、y 向上。
不根据坐标相同删除记录。hit_sequence 用于后续核对同一发命中和序号回绕。
0x0206 是本地受伤判定，实际扣血仍以服务器判定为准。
"""

import argparse
import csv
import json
import math
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

# 兼容直接运行脚本和在视觉端目录用 python3 -m 启动。
PROJECT_DIR = Path(__file__).resolve().parents[2]
if __package__ in (None, ""):
    sys.path.insert(0, str(PROJECT_DIR))

from radar.comm.ser_api import Get_CRC8_Check_Sum, receive_packet


def take_frames(buffer):
    """从接收缓冲取出已校验的完整帧，未收齐的尾部留待下次读取。"""
    frames = []
    while buffer:
        # ===== 1. 找到帧首，检查 5 字节帧头 =====
        start = buffer.find(b"\xA5")
        if start < 0:
            buffer.clear()
            break
        del buffer[:start]
        if len(buffer) < 5:
            break
        if Get_CRC8_Check_Sum(buffer[:4], 4) != buffer[4]:
            del buffer[0]
            continue

        # ===== 2. 按长度等齐帧，再复用现有 CRC16 校验 =====
        # 长度字段为 uint16，最多暂存 65535 + 9 字节的一帧。
        # 载荷内部也可能出现 0xA5，不能直接用下一个 0xA5 截断。
        length = int.from_bytes(buffer[1:3], "little") + 9
        if len(buffer) < length:
            break
        frame   = bytes(buffer[:length])
        command = (frame[6], frame[5])
        if receive_packet(frame, command, info=False) is None:
            del buffer[0]
            continue
        del buffer[:length]
        frames.append(frame)
    return frames


def decode_hurt(frame):
    """提取 0x0206 的字段，旧版或异常长度只保留状态，防止误读坐标。"""
    payload = frame[7:-2]
    result  = {"frame_seq": frame[3], "status": "unsupported_length"}
    if len(payload) != 7:
        return result

    # ===== 1. 解析伤害原因、命中序号与板面坐标 =====
    # B=uint8，H=uint16，h=int16，< 指定小端。坐标保留协议中的符号。
    flags, hit_sequence, x, y = struct.unpack("<BHhh", payload)
    reason = flags >> 4
    result.update(armor_id=flags & 0x0F, reason=reason,
                  hit_sequence=hit_sequence, x_mm=x, y_mm=y)
    if reason == 0:
        result["status"] = "projectile_hit"
    else:
        result["status"] = "other_damage"
    return result


def read_args():
    """读取一次实验的固定条件。未知条件保留 unknown，之后可依据录像补充。"""
    ap = argparse.ArgumentParser(description="记录裁判 0x0206 装甲受击数据")
    ap.add_argument("--port", required=True, help="受击端串口，例如 COM19 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--trial", required=True, help="实验编号，例如 spin_01")
    ap.add_argument("--batch", default="unknown", help="人工标注批次，例如 burst_01")
    ap.add_argument("--target", default="unknown", help="受击机器人或台架编号")
    ap.add_argument("--shooter", default="unknown", help="发射方设备及算法版本标识")
    ap.add_argument("--motion", default="unknown", help="受击目标状态，例如 rotating / static")
    ap.add_argument("--fire-mode", default="unknown", help="例如 burst / single / mixed")
    ap.add_argument("--distance-m", type=float, help="本批实验距离，单位 m")
    ap.add_argument("--shots", type=int, help="本批实际发射总数，未知时留空")
    ap.add_argument("--notes", default="", help="板面尺寸、转速、弹丸类型、录像名等备注")
    ap.add_argument("--output", type=Path, default=PROJECT_DIR / "logs" / "armor_hits",
                    help="输出根目录，每次运行自动创建独立子目录")
    args = ap.parse_args()
    if args.baud <= 0:
        ap.error("波特率必须大于 0")
    if args.shots is not None and args.shots < 0:
        ap.error("发射总数不能小于 0")
    if args.distance_m is not None:
        if not math.isfinite(args.distance_m) or args.distance_m <= 0:
            ap.error("实验距离必须是大于 0 的有限数值")
    return args


def record(args, port, folder):
    """持续记录一个串口。每次收包先落盘原始数据，再解析命中字段。"""
    started = time.monotonic()
    buffer  = bytearray()
    counts  = {"chunks": 0, "frames": 0, "hurt_records": 0, "projectile_records": 0}
    previous_payload = None

    # ===== 1. 保存实验条件，创建原始数据和受击表 =====
    metadata = vars(args).copy()
    metadata["output"] = str(folder)
    metadata.update(schema_version=1, protocol="2027 V1.0.0 (20261029)",
                    started_at_utc=datetime.now(timezone.utc).isoformat(),
                    serial_format="8N1", coordinate_unit="mm",
                    coordinate_origin="bottom-left; x right; y up",
                    timestamp_source="host serial read completion")
    metadata_path = folder / "session.json"
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    fields = ["chunk_id", "received_at_utc", "elapsed_s", "trial", "batch",
              "frame_seq", "status", "armor_id", "reason", "hit_sequence",
              "x_mm", "y_mm", "repeat_previous", "frame_hex"]
    with (folder / "raw_chunks.csv").open("x", newline="", encoding="utf-8-sig") as raw_file, \
         (folder / "hits.csv").open("x", newline="", encoding="utf-8-sig") as hits_file:
        raw_writer = csv.writer(raw_file)
        hit_writer = csv.DictWriter(hits_file, fieldnames=fields)
        raw_writer.writerow(["chunk_id", "received_at_utc", "elapsed_s", "raw_hex"])
        hit_writer.writeheader()
        raw_file.flush()
        hits_file.flush()
        try:
            # ===== 2. 阻塞等待输入，空闲时每 0.2 秒返回一次 =====
            while True:
                size = max(1, min(port.in_waiting, 4096))
                data = port.read(size)
                if not data:
                    continue
                received_at = datetime.now(timezone.utc).isoformat()
                elapsed     = round(time.monotonic() - started, 6)
                counts["chunks"] += 1
                chunk_id = counts["chunks"]
                raw_writer.writerow([chunk_id, received_at, elapsed, data.hex()])
                raw_file.flush()

                # ===== 2.1 拼帧并记录所有 0x0206 =====
                buffer.extend(data)
                for frame in take_frames(buffer):
                    counts["frames"] += 1
                    if frame[5:7] != b"\x06\x02":
                        continue
                    row = decode_hurt(frame)
                    row.update(chunk_id=chunk_id, received_at_utc=received_at,
                               elapsed_s=elapsed, trial=args.trial, batch=args.batch,
                               repeat_previous=False, frame_hex=frame.hex())
                    # 连续相同的 7 字节载荷只标记为重复候选，原始记录仍完整保留。
                    # 设备重启、序号回绕与多设备转发需要后续结合实验记录核对。
                    if len(frame[7:-2]) == 7:
                        row["repeat_previous"] = frame[7:-2] == previous_payload
                        previous_payload = frame[7:-2]
                    hit_writer.writerow(row)
                    counts["hurt_records"] += 1
                    if row["status"] == "projectile_hit":
                        counts["projectile_records"] += 1
                        print(f"[命中报文] 板 {row['armor_id']} 序号 {row['hit_sequence']} "
                              f"x={row['x_mm']} y={row['y_mm']} mm "
                              f"重复候选={row['repeat_previous']}")
                    else:
                        print(f"[受伤报文] {row['status']}，已保留供核对")
                hits_file.flush()
        except KeyboardInterrupt:
            print("\n已停止记录。")
        finally:
            # ===== 3. 保存结束统计，残留字节已包含在原始数据表中 =====
            metadata.update(ended_at_utc=datetime.now(timezone.utc).isoformat(),
                            counts=counts, pending_bytes=len(buffer))
            metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"已保存 {counts['hurt_records']} 条受伤报文，其中 "
                  f"{counts['projectile_records']} 条为弹丸命中报文（含重复候选）。")


def main():
    # ===== 1. 打开受击端串口，按微秒时间戳建立独立记录目录 =====
    args = read_args()
    try:
        with serial.Serial(args.port, args.baud, timeout=0.2) as port:
            name   = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            folder = args.output.resolve() / name
            folder.mkdir(parents=True, exist_ok=False)
            print(f"串口 {args.port}，波特率 {args.baud}，按 Ctrl+C 结束。")
            print(f"数据目录 {folder}")
            record(args, port, folder)
    except (serial.SerialException, OSError) as exc:
        print(f"记录中断，请检查串口或保存目录。{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
