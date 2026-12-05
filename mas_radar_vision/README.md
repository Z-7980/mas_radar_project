# 厦门理工学院PFA战队单目相机雷达站算法开源（含机器人、装甲板识别模型）



【全场透视！979.6s有效标记定位！｜厦门理工学院雷达机器人研发方案分享】 https://www.bilibili.com/video/BV1jD421g7ab/


【RoboMaster2024青年工程师大会｜厦门理工学院雷达视觉算法设计思路分享】 https://www.bilibili.com/video/BV1uJ4m137uh/

#### 功能介绍

基于此算法，使用 **任意单目相机** 和 **任意运算端** ，即可实现 **雷达站的所有功能** ，主要功能如下：
1. 机器人精确定位
2. 视野盲区预测（辽科雷达方案优化）
3. 标记进度显示
4. 自主发动双倍易伤
5. 裁判系统双向通信
6. 支持USB相机和海康相机


#### 效果展示
1. 场均标点**全国一等奖**
![全国雷达排名第一](images/%E5%85%A8%E5%9B%BD%E7%AC%AC%E4%B8%80.JPG)
2. 南部赛区累计标点数第三
![南部雷达](images/image1.jpg)
3. 比赛大部分时间全场高亮、主动发动双倍易伤
![双倍易伤](images/image2.png)
![全场高亮](images/image4.jpg)


#### 软件依赖
1. Python3.9
2. Windows10、Linux（Ubuntu支持，其他Linux系统可能需要适配）


#### 硬件要求
1. 海康工业相机/USB直驱相机
2. USB串口（另一头需接裁判系统user串口）
3. 有GPU的运算端，推荐RTX3060以上
4. 推荐配置：相机MV-CS060-10UC-PRO（USB款），镜头5-12ｍｍ（6ｍｍ最佳）
![硬件推荐](images/image6.JPG)


#### 本地运行

从视觉端目录运行以下命令。默认播放蓝方实拍录像并使用模拟串口。

```bash
python main.py
python main.py --team B --camera-mode test --headless
python calibrate.py --camera-mode test --team B
python -m tools.wireless.rf_link_monitor --peer 127.0.0.1
python -m tools.wireless.link_selftest --help
```

在 `configs/radar.yaml` 设置阵营、相机参数、串口、B 机地址和检测阈值。`--team`、`--camera-mode`、`--serial-mode`、`--serial-port` 和 `--peer-host` 可在本次启动时覆盖配置。测试图只推理一次，主循环继续处理无线状态。窗口打开时按 Esc 结束程序，关闭窗口后用 Ctrl+C 结束后台程序。

样例在 assets/samples/。录像模式和标定默认读取实拍 `Mas_Radar_Test_2609.avi`，`Mas_Radar_Test_2604.avi` 为 RViz 演示。切换机位或画面尺寸时需要重新标定。海康模式需要 MVS SDK。录像和静态图优先使用 ONNX Runtime CUDA，CUDA 不可用时使用 CPU。海康模式有本机可用的 TensorRT 引擎时优先使用该引擎。类别信息来自 `models/` 中的 ONNX 元数据，TensorRT 使用同名 ONNX 文件。

标定工具对每层采集四对图像与地图对应点，分别写入 `assets/calibration/calib_red.npy` 或 `calib_blue.npy`。红方旧文件内容为空，需要按实际机位重新标定。

#### Linux 安装与联调

目标环境为 Ubuntu 24.04、Python 3.12。使用虚拟环境安装，视频预览和标定需要图形桌面。

```bash
sudo apt update
sudo apt install python3-venv python3-dev libgl1 libglib2.0-0 libxcb-xinerama0 libxkbcommon-x11-0
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
```

先按 [PyTorch 官方安装页面](https://pytorch.org/get-started/locally/) 选择 Linux 和目标 GPU 的 CUDA 版本，安装匹配的 torch、torchvision，再执行：

```bash
python -m pip install -r requirements.txt
python -m pip check
python main.py --team B --camera-mode video --serial-mode test
```

ONNX Runtime 使用 GPU 包，其 CUDA、cuDNN 版本需匹配目标环境，见 [官方安装说明](https://onnxruntime.ai/docs/install/)。CPU 回退由同一 GPU 包提供。实际串口在配置中填写 `/dev/ttyACM0` 或 `/dev/ttyUSB0`，设备访问权限按本机串口组设置。海康实机另需安装 Linux MVS SDK 并加载其环境变量。

生成的模型统一放在 `models/`，转换脚本位于 `tools/models/`。已有 ONNX 时，在 Linux 目标机安装适配的 TensorRT 后执行：

```bash
python -m tools.models.onnx2engine
```

该命令读取 `models/car.onnx`、`models/armor.onnx`，写出同目录的 `.engine`。引擎需要在目标 GPU 和 TensorRT 环境生成。训练 `.pt` 转 ONNX 时可执行 `python -m tools.models.export --weights /path/to/car.pt --include onnx --device cpu`，输出为 `models/car.onnx`。权重类别名称来自 ONNX 的元数据。

红方现有标定文件内容为 `None`。在红方实际机位运行 `python calibrate.py --team R --camera-mode hik`，对四个高度层分别选择四组点并保存，再启动红方主程序。PFA 示例包含另一机位的两层矩阵，本工程保留四层标定结构。

#### 目录结构

```text
mas_radar_vision/
├── main.py                 # 主控入口
├── calibrate.py            # 四层透视标定入口
├── configs/radar.yaml      # 运行与标定参数
├── models/                 # ONNX 和 TensorRT 权重
├── assets/
│   ├── field/              # 场地图与分层掩码
│   ├── calibration/        # 红、蓝标定矩阵
│   └── samples/            # 测试图和录像
├── radar/
│   ├── config.py           # YAML 加载、命令行覆盖和路径解析
│   ├── core/               # 常量、数据契约与统一状态快照
│   ├── driver/             # 最新帧采集与海康驱动
│   ├── vision/             # 检测、四层透视投影与识别流水线
│   ├── decision/           # 小局决策、易伤、加固、赛事密钥上报
│   ├── comm/               # 裁判串口、协议编解码与跨机 UDP
│   └── display/            # OpenCV 主显示、无线面板与标定窗口
├── third_party/            # YOLOv5 和海康 SDK 绑定
└── tools/
    ├── armor/              # 受击数据采集和加固收益回放
    ├── calibration/        # 旧版标定工具
    ├── models/             # YOLOv5 导出与 TensorRT 转换
    ├── wireless/           # 跨机 UDP 自检和独立无线监控
    ├── serial/             # 裁判串口收发示例
    └── notes/              # 旧版定位笔记
```

装甲受击数据采集与本地回放命令见 [装甲工具说明](tools/armor/README_armor_hits.md)。

视觉定位以厘米输出，`WorldState` 优先采用有效视觉点，缺失的对方车位置由新鲜的 `0x0A01` 补充。显示与裁判封装共用同一份坐标快照。`serial.mode=test` 使用模拟收发，`serial.mode=serial` 启用物理串口。加固决策依赖经确认的受击统计，采集接口待联调。

#### 原理介绍与理论支持
1. 目标检测基于计算机视觉业内成熟的网络YOLOv5优化而来，添加了小目标检测降采样层，提升小目标检测能力；采用双层神经网络，先检测机器人目标，再把机器人目标ROI出来，进行装甲板识别，实现超大范围的机器人目标及其装甲板的精确检测。
2. 机器人坐标定位基于OpenCV仿射变换，将鸟瞰图视角图像通过赛前标定的透视矩阵，转换为赛场地图视角图片，就能实现画面坐标与地图坐标的转换。无需其他设备，仅需一个单目相机即可实现。
3. 更多算法原理详情见文件（厦门理工学院-张凯瑜-雷达算法详解.pdf）

#### 系统框架
![系统框架](images/system1.png)


#### 软件框架
![软件框架](images/system.png)


#### 未来优化方向
1. 优化神经网络，改用最新的YOLOv10或其他更强大的网络。
2. 融合deepsort目标跟踪算法，提升算法的轨迹预测、跟踪的能力。
3. 优化标定流程，加快标定速度，提升效率。
4. 适配更多型号的相机，提升代码的普适性。


#### 注意事项
1. 不仅可以tensorrt加速，理论上openvino也可以
2. 可以修改多个机器人都进行盲区预测
3. 遇到问题联系我，QQ：2728615481
4. 如果对你有帮助的话帮忙点个star

#### 已知问题及解决方法
1. 使用MV-CA016-10UC相机，Gain值设置失败，可以降低`configs/radar.yaml` 中的 `camera.gain`的数值，或者直接注释掉该行


