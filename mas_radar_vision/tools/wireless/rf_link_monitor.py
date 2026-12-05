# -*- coding: utf-8 -*-
"""单独打开 A 机的无线状态窗口，方便联调时直接看 B 机发来的数据。

从 mas_radar_vision 运行 python -m tools.wireless.rf_link_monitor --peer 127.0.0.1。
双机时把 --peer 换成 B 机有线网口地址。窗口默认用 A 机的 53200 监听端口，和主程序共用该端口配置。

脚本复用 radar/comm/rf_link.py 收发数据，再用无线面板画出心跳、等级和最新报文。
按 1/2/3 改 B 机接收等级，按 r/b 改 A 机阵营，按 q 或 Esc 退出。
"""

import argparse

import cv2

from radar.comm.rf_link import RfLinkClient
from radar.core.constants import opponent_team
from radar.display.rf_ui_panel import draw_rf_panel


def main():
    # ===== 1. 读取本机阵营、对端地址和等级 =====
    ap = argparse.ArgumentParser(description="A机侧 rf_link 独立监控壳")
    ap.add_argument("--peer", default="192.168.3.20", help="B 机 IP（同机联调填 127.0.0.1）")
    ap.add_argument("--peer-port", type=int, default=53201)
    ap.add_argument("--listen-port", type=int, default=53200)
    ap.add_argument("--own", default="B", choices=("R", "B", "r", "b"), help="本机阵营")
    ap.add_argument("--level", type=int, default=1, choices=(1, 2, 3), help="目标干扰等级")
    ap.add_argument("--interval", type=float, default=1.0, help="config 下发周期(s)")
    args = ap.parse_args()

    # ===== 2. 启动与主程序共用的 UDP 客户端 =====
    client = RfLinkClient(
        own_team=args.own.upper(),
        peer_host=args.peer,
        peer_port=args.peer_port,
        listen_host="0.0.0.0",
        listen_port=args.listen_port,
        config_interval=args.interval,
    )
    # ===== 2.1 应用目标等级，启动收发并检查监听结果 =====
    client.set_target_level(args.level)
    client.start()
    radio = client.snapshot()
    print("[monitor] rf_link 启动：listen 0.0.0.0:%d -> peer %s:%d, own=%s, opp=%s, level=%d"
          % (args.listen_port, args.peer, args.peer_port, radio.team,
             opponent_team(radio.team), radio.target_level))
    if not client.ok:
        print("[monitor] 注意：监听端口初始化失败，面板将显示 DISABLED（端口 53200 被 main.py 占用？）")

    # ===== 3. 绘制无线快照并处理按键 =====
    cv2.namedWindow("rf_link_monitor", cv2.WINDOW_NORMAL)
    try:
        while True:
            # ===== 3.1 用最新无线快照绘制窗口 =====
            cv2.imshow("rf_link_monitor", draw_rf_panel(client.snapshot()))

            # ===== 3.2 根据按键更新配置或退出 =====
            key = cv2.waitKey(50) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key in (ord("1"), ord("2"), ord("3")):
                client.set_target_level(key - ord("0"))
                print("[monitor] target_level -> %d" % client.snapshot().target_level)
            elif key in (ord("r"), ord("b")):
                team = chr(key).upper()
                client.set_team(team)
                print("[monitor] own -> %s, opp -> %s" % (team, opponent_team(team)))
    finally:
        # 先停收发线程并释放端口，再关闭窗口。
        client.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
