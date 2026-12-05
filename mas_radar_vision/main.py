"""视觉端主入口。运行参数来自 configs/radar.yaml，调用顺序如下。

  Capture.read → VisionPipeline.process_frame → WorldState.snapshot
                                              ├→ DecisionManager.step → RefereeLink.publish
                                              └→ OpenCVView.refresh
  RfLinkClient.snapshot 和 RefereeLink.snapshot 在汇合阶段提供本地通信状态。

本文件跑在主线程。海康和录像在采集线程读帧，串口和 UDP 各有收发线程。
进程只处理最新图像，跟踪与比赛状态按主循环更新，串口按自己的 5 Hz 上限封包。
从这里阅读完整流程，定位细节看 radar/vision/projection.py，坐标来源看 radar/core/world_state.py。
"""

import logging
import time
from contextlib import ExitStack

from radar.comm.referee_link import RefereeLink
from radar.comm.rf_link import RfLinkClient
from radar.config import PROJECT_DIR, load_config, source_path
from radar.core.world_state import WorldState
from radar.decision.manager import DecisionManager
from radar.display.opencv_view import OpenCVView
from radar.driver.capture import Capture
from radar.vision.pipeline import VisionPipeline


def main(argv=None):
    # ===== 1. 配置与采集源 =====
    # 命令行参数只覆盖本次启动配置，阵营同时决定地图和标定矩阵。
    config    = load_config(argv)
    log_level = logging.INFO
    if config['debug']:
        log_level = logging.DEBUG
    logging.basicConfig(level=log_level)

    # ===== 1.1 取出各模块的运行参数 =====
    team            = config['team']
    camera_config   = config['camera']
    serial_config   = config['serial']
    wireless_config = config['wireless']

    # ===== 1.2 按采集模式选图像源 =====
    mode         = camera_config['mode']
    static_image = mode == 'test'
    exposure     = camera_config['exposure_us'][team]

    if static_image:
        source = camera_config['test_image']
    else:
        source = camera_config['video_source']

    # ===== 2. 组装业务模块 =====
    # 先加载两级模型，再启动取帧线程，避免录像在模型预热时提前走掉。
    pipeline = VisionPipeline.load(PROJECT_DIR, team, mode, config['detection'])
    capture  = Capture(mode, source_path(source), team, exposure, camera_config['gain'])

    # ===== 2.1 创建裁判与无线链路 =====
    referee  = RefereeLink(team, serial_config['mode'], serial_config['port'])
    # RfLinkClient 自己管理收发线程。主循环通过 snapshot() 读取状态。
    radio = RfLinkClient(own_team=team, **wireless_config)

    # ===== 2.2 创建状态、决策和显示模块 =====
    # 状态和策略由主循环驱动，串口与 UDP 工作线程只负责数据收发。
    state     = WorldState(team, hold_vision=static_image)
    decisions = DecisionManager()
    view      = None
    if not config['headless']:
        view = OpenCVView(team, PROJECT_DIR / 'assets/field/map.jpg')

    # ===== 2.3 启动服务并登记退出清理 =====
    # callback 登记退出时要调用的函数。即使启动中途报错，也会逆序执行清理。
    with ExitStack() as resources:
        if view is not None:
            resources.callback(view.close)
        resources.callback(radio.stop)
        radio.start()

        resources.callback(referee.stop)
        referee.start()

        resources.callback(capture.stop)
        capture.start()

        # ===== 3. 取最新帧，更新视觉和裁判状态 =====
        # sequence 是上一张已处理帧的序号，静态图只发布一张。
        sequence     = 0
        timing       = 'Waiting for camera'
        read_timeout = 0.1
        if static_image:
            read_timeout = 0

        while True:
            # ===== 3.1 取最新图像与裁判状态 =====
            frame = capture.read(after=sequence, timeout=read_timeout)
            # 获取裁判系统数据
            feedback = referee.snapshot()
            # 将裁判数据写入状态，供决策和视觉使用
            state.observe_phase(feedback)

            # ===== 3.2 识别车辆并更新本帧观测 =====
            if frame is not None:
                sequence, image = frame
                # 将原始图像交给视觉流水线
                result = pipeline.process_frame(image)
                # 将视觉观测写入状态，供决策和裁判使用
                state.update_vision(result.observations)
                timing = f'Frame processing: {result.elapsed * 1000:.0f} ms'
                if view is not None:
                    view.show_preview(result)
            elif capture.finished and not sequence:
                raise RuntimeError('采集结束，未收到画面')

            # ===== 4. 汇合坐标，提交指令，刷新界面 =====
            radio_state = radio.snapshot()
            # world 为这一轮循环生成的状态快照
            world       = state.snapshot(radio_state, feedback)
            # 将状态快照交给决策模块，生成本轮指令并提交给裁判系统
            commands    = decisions.step(world)
            referee.publish(world, commands)

            # ===== 4.1 根据裁判状态设置无线接收等级 =====
            # 无线解调等级跟随裁判反馈，未收到等级时按 1 级运行。
            target_level = feedback.encryption_level
            if not target_level:
                target_level = 1
            radio.set_target_level(target_level)

            # ===== 4.2 刷新窗口或等待下一轮 =====
            # 静态图和录像结束后保留最后画面，以 200 ms 间隔继续刷新状态。
            delay = 1
            if static_image or capture.finished:
                delay = 200
            if view is None:
                time.sleep(delay / 1000)
            elif not view.refresh(world, timing, delay):
                break


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
