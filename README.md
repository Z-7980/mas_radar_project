# MAS Radar — RoboMaster 雷达站视觉与无线电双机协同系统

[![Season](https://img.shields.io/badge/RoboMaster-2026%20%2F%202027-red.svg)](#)
[![Platform](https://img.shields.io/badge/OS-Ubuntu%2022.04%20Native%20Linux%20(S60)-blue.svg)](#)
[![Vision](https://img.shields.io/badge/Vision-YOLOv5%2FTensorRT%20%2B%20Hikvision-green.svg)](#)
[![Wireless](https://img.shields.io/badge/SDR-GNU%20Radio%20%2B%20NanoSDR%20(AD9363%20SIC)-orange.svg)](#)

本仓库面向 RoboMaster 2027 超级对抗赛（RMUC）雷达站。架构包括 A 机视觉和裁判接口、B 机 NanoSDR 节点，两端通过有线 UDP 交换数据。

当前已验证蓝方静态图和本机 UDP 回环，`0x0305` 红蓝载荷封装已用样例核对。红方标定文件需重建，裁判实机收发及 NanoSDR 实机接收待联调。下面的正式部署章节描述验收目标。

---

## 一、 系统架构与双机拓扑

系统由两个独立子工程组成，通过 **Cat6 千兆有线以太网（UDP JSON 协议 `v=1`）** 互联，并具备**双向失效隔离机制**（任一端未启动、网线拔出或端口异常时自动无感降级为空操作，绝不阻塞主流程）：

- **`mas_radar_vision`（A 机 · 运算平台端）** 负责采集、双层识别、四层坐标投影、无线状态显示和裁判串口接口。默认使用模拟串口，启用实机串口后进入 5 Hz 收发链路。裁判实机发送待联调。
- **`mas_radar_wireless`（B 机 · 传感器/SDR 解调端）**：基于 GNU Radio + NanoSDR（ZYNQ7010 + AD9363）实现 `433MHz` 频段 GFSK 串行干扰抵消（SIC），实时解调官方无线链路信息波（`0x0A01~0x0A05`）与干扰波密钥（`0x0A06`），支持自动 IQ 切片内录、Web 实时调试台、ROS 2 话题发布及跨机 UDP 上行推送（`udp_bridge.py`）。

```mermaid
flowchart LR
    subgraph Field["赛场传感器与官方链路"]
        CAM["海康工业相机<br/>(MV-CS060-10UC / USB3)"]
        ANT["433MHz 定向天线<br/>→ NanoSDR (192.168.2.1)"]
        PMM["裁判电源管理模块 User 串口<br/>(115200 8N1, 官方有线航空口 S110)"]
    end

    subgraph HostB["B 机：mas_radar_wireless (192.168.3.20)"]
        GRC["GNU Radio GFSK + SIC 流图<br/>(ZMQ:53101~53104 / XMLRPC:53106)"]
        NODE["rmuc_node.py 协议解调总控<br/>(Web 面板 :53100 | IQ 分段内录)"]
        UDPB["RadarUdpBridge (:53201)"]
        GRC <--> NODE <--> UDPB
    end

    subgraph HostA["A 机：mas_radar_vision (192.168.3.10)"]
        RFL["RfLinkClient (:53200)<br/>无线电位置与链路快照"]
        VIS["双层 YOLO TensorRT 推理<br/>+ 多高度层透视定位滤波"]
        DEC["自主决策与串口收发总控<br/>(0x0305 5Hz | 0x0121 双倍易伤/密钥/加固)"]
        WORLD["统一坐标与状态快照"]
        RFL --> WORLD
        VIS --> WORLD
        WORLD --> DEC
    end

    ANT --> GRC
    CAM --> VIS
    UDPB <== "Cat6 有线网口 UDP JSON (禁 Wi-Fi S99)" ==> RFL
    DEC <== "USB-TTL 常规链路" ==> PMM
```

---

## 二、 仓库目录结构

```text
mas_radar/
├── mas_radar_vision/                 # A 机视觉定位与裁判接口
│   ├── main.py                       # 视觉运行入口
│   ├── calibrate.py                  # 四层透视标定
│   ├── configs/radar.yaml            # 运行与标定参数
│   ├── models/                       # ONNX 与 TensorRT 权重
│   ├── assets/                       # 场地图、标定矩阵、样例
│   ├── radar/                        # config、core、driver、vision、decision、comm、display
│   ├── third_party/                  # YOLOv5、海康 SDK
│   └── tools/                        # 装甲采集回放、标定、模型、无线、串口和笔记
│
└── mas_radar_wireless/               # 【B 机】NanoSDR 无线链路解调工程 (兼 ROS 2 包 radar_parse_em_wave)
    ├── grc/
    │   ├── RMUC2026_NanoSDR_TRX_SIC.grc  # GNU Radio GFSK 收发与 SIC 串行干扰抵消主流图
    │   └── block_rotating_file_sink.py   # 1 分钟自动切片基带 IQ 录制块 (records/)
    ├── rmuc/
    │   ├── coder.py                  # 空口帧、裁判串口帧及 0x0A01~0x0A06 编解码器
    │   ├── constants.py              # 频点、带宽、CRC 表与默认端口常量
    │   ├── node.py & state.py        # 协议软件节点核心与运行时状态快照
    │   ├── tx.py & rx.py             # 无线发送与自同步接收工作线程
    │   ├── sdr_link.py & sdr_control.py # 虚拟回环/ZMQ 数据面与 XMLRPC 增益自适应控制
    │   ├── udp_bridge.py             # B 机侧跨机有线 UDP 桥接模块
    │   ├── ros2_bridge.py            # ROS 2 话题桥接器 (/rmuc/rx/packet_0x0a01~0a06)
    │   └── web_gui.py & web/         # 浏览器实时监控与控制后台 (默认 :53100)
    ├── scripts/
    │   ├── rmuc_node.py              # 纯 Python 独立启动入口（自带流图进程守护）
    │   └── rmuc_ros2_node.py         # ROS 2 节点入口
    ├── msg/                          # ROS 2 自定义消息定义 (.msg)
    └── link_selftest.py              # B 机侧跨机物理链路连通性自检探针
```

---

## 三、 网络规划与端口速查表

> **⚠️ 物理分网铁律**：A↔B 跨机业务网（`192.168.3.0/24`）必须与 B 机连接 NanoSDR 的 USB 虚拟网卡管理网（`192.168.2.0/24`）**分属不同物理网卡与网段**，并彻底关闭两台主机的 Wi-Fi 与蓝牙（规范 `S99`）。

| 设备 / 链路 | 默认 IP / 接口 | 端口 / 波特率 | 方向与用途说明 |
| :--- | :---: | :---: | :--- |
| **A 机（视觉决策端）业务网口** | `192.168.3.10` | UDP `53200` | 监听 B 机发来的 `packet (0x0A01~0A06)`、`hit`、`status` |
| **B 机（无线电解调端）业务网口** | `192.168.3.20` | UDP `53201` | 监听 A 机下发的 `config`（目标阵营与解调干扰等级 `1~3`） |
| **NanoSDR 主设备（RNDIS 网卡）** | `192.168.2.1` | IIO (B机设 `192.168.2.10`) | B 机 GNU Radio 通过 `ip:192.168.2.1` 高速收发 IQ 流 |
| **B 机 Web 监控台** | `127.0.0.1` | HTTP `53100` | 查看解调统计、切换阵营/波形/功率与运行日志 |
| **B 机内部 GRC ↔ Python 通信** | `127.0.0.1` | ZMQ `53101~53104`<br>XMLRPC `53106` | 流图数据流传输与动态硬件参数同步 |
| **A 机 ↔ 裁判电源管理模块** | `/dev/ttyUSB0` *(Linux)* | `115200, 8N1` | 接电源管理模块 3-pin `User` 串口（无流控、无奇偶校验） |

---

## 四、 环境配置指南

### 4.1 A 机（`mas_radar_vision`）环境准备
正式部署拟使用原生 Ubuntu 和 NVIDIA 独显，版本以相机驱动及推理环境验收为准。`S60` 要求运算平台使用开源操作系统。Windows 用于本地静态图与回环调试。

1. **安装海康 MVS 客户端与驱动**，确认工业相机取流正常；并在 Linux 下调大 USB 内核缓冲防止高分相机掉帧：
   ```bash
   sudo sh -c 'echo 1000 > /sys/module/usbcore/parameters/usbfs_memory_mb'
   ```
2. **安装 Python 依赖并编译 TensorRT 引擎**：
   ```bash
   cd mas_radar_vision
   pip install -r requirements.txt
   # 在 models/ 中生成与本机 TensorRT 环境匹配的 .engine
   python -m tools.models.onnx2engine
   ```

### 4.2 B 机（`mas_radar_wireless`）环境准备
推荐使用 **Radioconda** 独立管理 GNU Radio 环境（避免与系统 Python / ROS 2 冲突）：

1. **验证 GNU Radio 环境并执行 CPU SIMD 指令集寻优（首次装机必做，可提速 2~4 倍）**：
   ```bash
   source "$HOME/radioconda/bin/activate"
   python -c "from gnuradio import gr, iio, zeromq, qtgui; import numpy; print('OK')"
   volk_profile
   ```
2. **首次打开流图生成 Python 脚本**（必须挂载 `grc/` 至 `PYTHONPATH`）：
   ```bash
   cd mas_radar_wireless
   export PYTHONPATH="$PWD/grc:${PYTHONPATH}"
   gnuradio-companion grc/RMUC2026_NanoSDR_TRX_SIC.grc
   # 在 GRC 界面检查 sdr_uri1="ip:192.168.2.1"，点击保存并运行(F6)一次以在 grc/ 下生成对应 .py 脚本
   ```
3. **验证 NanoSDR 连通性**：
   ```bash
   ping -c 3 192.168.2.1
   iio_info -u ip:192.168.2.1 | grep -E "ad9361-phy|cf-ad9361"
   ```

---

## 五、 快速启动与四级联调手册

### 场景 1：无相机、无 SDR 的单机纯软件全链路回环验证（新队员首选）
无需任何硬件，在一台电脑上开两个终端即可跑通“B 机虚拟空口生成 → 解调 → UDP 跨机协议 → A 机监控面板”：
```bash
# 终端 1：启动 B 端纯软件回环，将 UDP 目标指向本机 127.0.0.1
cd mas_radar_wireless
python3 scripts/rmuc_node.py --mode debug --udp-peer-host 127.0.0.1

# 终端 2：启动 A 端轻量监控壳（按 1/2/3 切干扰等级，按 r/b 切红蓝阵营，按 q 退出）
cd mas_radar_vision
python3 -m tools.wireless.rf_link_monitor --peer 127.0.0.1 --own B --level 1
```

B 机 debug 默认生成干扰波。验证位置消息时，在 A 机监控按 3 使 B 机启用信息波接收，再在 B 机网页切换发送类型为信息波，检查 A 机收到 0x0A01。

### 场景 2：赛前 A↔B 双机网线连通性自检（上场前 10 秒验通）
先关闭 `main.py` 与 `rmuc_node.py` 释放 `53200/53201` 端口，在两台主机分别执行探针：
```bash
# B 机 (192.168.3.20) 执行：
cd mas_radar_wireless && python3 link_selftest.py --peer 192.168.3.10 --duration 10

# A 机 (192.168.3.10) 执行：
cd mas_radar_vision   && python3 -m tools.wireless.link_selftest --peer 192.168.3.20 --duration 10
# 退出时显示“结论：链路 OK”即代表网线、静态 IP、防火墙全部正常！
```

### 场景 3：赛前 3 分钟准备阶段相机标定
1. 在 `mas_radar_vision/configs/radar.yaml` 设置 `team` 和 `calibration.camera_mode`。
2. 运行 `python3 calibrate.py`，调节镜头视野覆盖全场后点击“开始标定”；
3. 依次在相机画面与右侧俯视地图上点选对应高度层的 4 组特征角点，点击保存更新 `assets/calibration/` 下对应阵营的四层矩阵。当前红方矩阵需重新标定。

### 场景 4 正式比赛双机部署目标（待实机联调）
1. **启动 B 机（无线电接收模式，自动拉起并守护 GNU Radio 流图）**：
   ```bash
   cd mas_radar_wireless
   python3 scripts/rmuc_node.py --mode rx --udp-peer-host 192.168.3.10
   # 可选：浏览器打开 http://127.0.0.1:53100 观察频谱功率与 0x0A01~0x0A06 实时解包率
   ```
2. **启动 A 机（视觉定位 + 裁判串口 + 跨机协同）**：
   在 `mas_radar_vision/configs/radar.yaml` 中按实机调整这些项，保留其他配置。
   ```yaml
   team: R
   camera:
     mode: hik
   serial:
     mode: serial
     port: /dev/ttyUSB0
   wireless:
     peer_host: 192.168.3.20
   ```
   随后启动主程序：
   ```bash
   cd mas_radar_vision
   python3 main.py
   ```

---

## 六、 2027 赛季通信协议对齐与检录必查红线

### 6.1 已对接 / 涉及的核心裁判协议帧
| 链路 | 命令码 | 长度 | 频率限制 | 本工程对应实现与说明 |
| :---: | :---: | :---: | :---: | :--- |
| 常规上行 | `0x0305` | 48 B | **≤ 5 Hz** | `ser_api.build_data_radar_all`：适配 2027 双方 `1/3/4/7` 号 8 车阵容（原 2/5 槽位填 `0` 保留） |
| 常规上行 | `0x0301` (`0x0121`) | 6+13 B | 合并 ≤ 30 Hz | `ser_api.build_data_decision`：发往 `0x8080` 服务器，含双倍易伤计数、6位密钥指令、装甲加固计数与圆心 `(x,y)` mm |
| 常规下行 | `0x020E` / `0x020C` | 8 B / 2 B | 1 Hz | 同步双倍易伤机会、加密等级、当前生效装甲加固圆 `(cx, cy, r)` 及各车易伤标记进度 |
| 常规下行 | `0x0001` / `0x0003` | 11 B / 24 B | 1 Hz / 3 Hz | 比赛阶段剩余时间、双方地面车与前哨站/基地实时血量 |
| 无线下行 | `0x0A01` ~ `0x0A06` | 6 ~ 47 B | 10 Hz | B 机解调对方机器人位置、血量、发弹量、18位隧道/增益点状态、增益与加固圆、干扰波密钥 |

### 6.2 赛前检录与上场五条铁律（必检！）
- [ ] **`S60` 开源操作系统**。检查正式运算平台的操作系统，并记录本队验收通过的 Ubuntu 版本。
- [ ] **`S99` 彻底断无线**：上场前确认两台电脑均已关闭 Wi-Fi 与蓝牙（建议 `rfkill block all` 或物理拔除无线网卡）。
- [ ] **`S96` 线缆连接**：运算平台端与传感器端通过有线电缆可靠连接（长度留足冗余）。
- [ ] **`S110` 拆卸调试主控**：**进检录区前必须拆掉雷达自备的无线主控模块**！将雷达电源管理模块外露，把黑色金属圈主控航空线理顺，上场直插雷达基座官方提供的有线单端母头航空线。
- [ ] **`S23` 射频静默**：B 机正式比赛务必运行 `--mode rx`（确保 TX 通道完全关闭且发射衰减拉满），严禁向赛场辐射 `428~438 MHz` 干扰信号。

---

## 七、 配套技术方案文档与致谢

工作区上级目录已配备完整的 **2027 赛季升级蓝图与算法专题文档**：
- `../00_2027雷达全套技术图谱与总纲目录.md` —— 七层架构总览、现有代码 9 项排雷清单与 `P0~P3` 排期
- `../2027自适应装甲加固全套算法与工程逻辑.md` —— 哨兵 `0x0206->0x0210` 上报、雷达五态加固决策核与车载自瞄偏置规范
- `../百家之长_雷达算法开源与论文精粹.md` & `../百家之长续篇_2026新锐开源与六大进阶论文实战.md`

### 开源致谢
本工程在研发演进过程中汲取了 RoboMaster 开源社区众多优秀团队的智慧成果，特此致谢：
- 厦门理工学院 **PFA 战队**（单目雷达视觉基础框架）
- 同济大学 **SuperPower 战队**（`sp_rf_2026` NanoSDR 无线链路与 SIC 流图基础）
- 香港科技大学 **ENTERPRIZE 战队**、江南大学 **SHARK 战队**、复旦大学 **EGA 战队**、东北大学 **T-DT 战队** 等全国高校开源先锋。
