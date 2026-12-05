# -*- coding: utf-8 -*-
"""在终端里检查 A 机能否收到 B 机发来的 UDP 心跳和报文。

从 mas_radar_vision 运行 python -m tools.wireless.link_selftest --peer 192.168.3.20 --duration 10。
同机测试把 --peer 改为 127.0.0.1。A 机默认监听 53200，期间请释放主程序或监视窗口占用的端口。

B 机需运行配套自检或软件节点。脚本向 B 机的 53201 发测试配置，并按类型统计收到的报文。
退出时以是否收到 status 心跳给出链路提示。终端会显示包数、命令码和等级等诊断信息。
"""

import argparse
import json
import socket
import sys
import time


def main():
    # ===== 1. 读取对端地址和自检时长 =====
    ap = argparse.ArgumentParser(description="A机<->B机 UDP 链路自检 (A 端)")
    ap.add_argument("--peer", default="192.168.3.20", help="B 机 IP")
    ap.add_argument("--peer-port", type=int, default=53201)
    ap.add_argument("--listen-port", type=int, default=53200)
    ap.add_argument("--duration", type=float, default=0, help="秒，0=一直运行")
    args = ap.parse_args()

    # ===== 2. 打开 A 机 UDP 收发端口 =====
    try:
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("0.0.0.0", args.listen_port))
        rx.settimeout(0.5)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    except OSError as exc:
        print("[A自测] 端口占用或创建失败（请先关闭 main.py）：%s" % exc)
        sys.exit(2)

    peer           = (args.peer, args.peer_port)
    seq            = 0
    recv_by_type   = {}
    last_status_ts = None
    t_end          = time.time() + args.duration if args.duration > 0 else None
    print("[A自测] 监听 0.0.0.0:%d，向 %s:%d 发 config(red-1)，Ctrl+C 退出"
          % (args.listen_port, args.peer, args.peer_port))

    # ===== 3. 收集报文并周期发测试配置 =====
    try:
        while True:
            # ===== 3.1 读取报文并统计类型 =====
            # 接收超时后继续检查发送时机和结束时间。
            try:
                raw, addr = rx.recvfrom(65535)
                msg   = json.loads(raw.decode("utf-8"))
                mtype = msg.get("type", "?")
                recv_by_type[mtype] = recv_by_type.get(mtype, 0) + 1
                detail = ""
                if mtype == "packet":
                    detail = " cmd=%s" % msg.get("cmd")
                elif mtype == "status":
                    detail         = " team=%s level=%s" % (msg.get("rx_team"), msg.get("rx_level"))
                    last_status_ts = time.time()
                elif mtype == "hit":
                    detail = " x=%s y=%s region=%s" % (msg.get("x"), msg.get("y"), msg.get("region"))
                print("[A自测] <== 来自 %s type=%s seq=%s%s" % (addr[0], mtype, msg.get("seq"), detail))
            except socket.timeout:
                pass
            except (ValueError, UnicodeDecodeError):
                print("[A自测] <!! 坏包（非 JSON），已忽略")

            # ===== 3.2 按秒发送测试配置 =====
            # 用整数秒去重，约每秒发送一次配置。
            now = time.time()
            if int(now) != getattr(main, "_last_send", -1):
                seq += 1
                payload = {"v": 1, "type": "config", "seq": seq, "ts": now,
                           "team": "red", "interference_level": 1}
                try:
                    tx.sendto(json.dumps(payload).encode("utf-8"), peer)
                    main._last_send = int(now)
                except OSError as exc:
                    print("[A自测] 发送失败（对端不可达？）：%s" % exc)

            if t_end is not None and time.time() >= t_end:
                break
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()
        tx.close()

    # ===== 4. 汇总报文并检查 B 机心跳 =====
    total = sum(recv_by_type.values())
    print("\n[A自测] 统计：收到共 %d 条 %s" % (total, recv_by_type))
    if recv_by_type.get("status"):
        gap = time.time() - last_status_ts if last_status_ts else 0
        print("[A自测] 结论：链路 OK（最近 status 距今 %.1fs，B 端 1Hz 心跳）" % gap)
    else:
        print("[A自测] 结论：未收到 B 端任何消息 —— 请检查 B 端自检是否在跑、网线、IP/网段、防火墙")


if __name__ == "__main__":
    main()
