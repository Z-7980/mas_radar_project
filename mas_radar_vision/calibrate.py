"""四层透视标定入口。用 Capture 打开 YAML 中的标定源，首帧交给 Qt 主线程的 MyUI。
界面在 radar/display/calibration_view.py，矩阵计算在 radar/vision/projection.py。
每层按相同顺序点相机原图和竖版地图的四组对应点，保存的是运行端直接读取的 .npy 矩阵。
标定与实际运行需使用同一机位、镜头和分辨率。换相机或改分辨率后，旧像素点的变换关系可能失效。
"""

import sys

from PyQt5.QtWidgets import QApplication

from radar.config import PROJECT_DIR, load_config, source_path
from radar.display.calibration_view import MyUI
from radar.driver.capture import Capture
from radar.vision.projection import save_calibration


ASSETS = PROJECT_DIR / 'assets'


def main(argv=None):
    # ===== 1. 配置与标定源 =====
    # 标定有独立的采集模式和曝光参数，静态模式复用视觉端样例图。
    config      = load_config(argv, calibration=True)
    team        = config['team']
    calibration = config['calibration']
    camera      = config['camera']
    mode        = calibration['camera_mode']
    # ===== 1.1 选择静态图、录像或相机 =====
    if mode == 'test':
        source = camera['test_image']
    else:
        source = calibration['video_source']

    # ===== 2. 启动采集并等待首帧 =====
    capture = Capture(mode, source_path(source), team,
                      exposure=calibration['exposure_us'], gain=camera['gain'])
    try:
        capture.start()
        # 相机启动与取流在采集线程完成，拿到首帧后再创建选点窗口。
        frame = capture.read(timeout=0.5)
        while frame is None:
            if capture.finished:
                raise RuntimeError('采集结束，未收到标定画面')
            print('等待图像。。。')
            frame = capture.read(timeout=0.5)

        # ===== 3. 打开标定窗口 =====
        app = QApplication(sys.argv)
        # 窗口接收原始尺寸首帧，保存函数在四层点对齐全后计算透视矩阵。
        _, image = frame
        window = MyUI(team, capture, image, ASSETS, save_calibration)
        window.show()

        # ===== 3.1 进入 Qt 事件循环，等待选点与保存 =====
        return app.exec_()
    finally:
        capture.stop()


if __name__ == '__main__':
    sys.exit(main())
