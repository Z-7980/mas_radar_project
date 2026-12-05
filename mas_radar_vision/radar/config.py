"""读入启动参数，让视觉主程序和标定工具拿到各自要用的配置。

main.py 用 load_config() 读取 configs/radar.yaml，拿到阵营、图像源、串口、无线和检测参数。
calibrate.py 也读取同一文件，使用 calibration 段设置标定输入。显式传入的命令行选项只覆盖本次启动。

source_path() 把相对文件名拼到视觉端项目目录下。传入整数时，它仍作为 OpenCV 的摄像头编号。
"""

import argparse
from pathlib import Path

import yaml


# 配置文件和素材均从视觉端目录解析，允许从其他工作目录调用入口。
PROJECT_DIR = Path(__file__).resolve().parents[1]


def load_config(argv=None, *, calibration = False):
    """返回解析后的配置字典。argv 为命令行参数列表，None 时读取当前进程参数。
    calibration=True 只开放标定所需参数，标定和主程序可共用同一份 YAML。
    """
    # ===== 1. 定义入口参数 =====
    # 主程序和标定共用阵营和采集模式，串口与无线地址只对主程序开放。
    description = '雷达视觉端'
    if calibration:
        description = '雷达标定工具'

    # ===== 1.1 定义视觉与标定共用参数 =====
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--team', type=str.upper, choices=('R', 'B'), help='覆盖 YAML 阵营')
    parser.add_argument('--camera-mode', choices=('test', 'video', 'hik'), help='覆盖 YAML 采集模式')

    # ===== 1.2 添加主程序专用参数 =====
    if not calibration:
        parser.add_argument('--serial-mode', choices=('test', 'serial'), help='覆盖 YAML 串口模式')
        parser.add_argument('--serial-port', help='覆盖 YAML 串口设备')
        parser.add_argument('--peer-host', help='覆盖 YAML 无线端地址')
        parser.add_argument('--headless', action='store_true', help='只运行处理与通信')
        parser.add_argument('--debug', action='store_true', help='显示诊断日志和模拟发包')

    # ===== 2. 读取 YAML 默认值 =====
    args = parser.parse_args(argv)
    path = PROJECT_DIR / 'configs/radar.yaml'
    with path.open(encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    if not isinstance(config, dict):
        raise ValueError(f'配置应为 YAML 映射 {path}')
    # ===== 3. 应用本次启动的覆盖值 =====
    # YAML 提供默认值。只有本次启动显式传入的值才会覆盖。
    if args.team:
        config['team'] = args.team
    if config.get('team') not in ('R', 'B'):
        raise ValueError('configs/radar.yaml 的 team 必须为 R 或 B')

    if calibration:
        # 标定覆盖 calibration.camera_mode，保留主程序的 camera.mode。
        if args.camera_mode:
            config['calibration']['camera_mode'] = args.camera_mode
    else:
        if args.camera_mode is not None:
            config['camera']['mode'] = args.camera_mode
        if args.serial_mode is not None:
            config['serial']['mode'] = args.serial_mode
        if args.serial_port is not None:
            config['serial']['port'] = args.serial_port
        if args.peer_host is not None:
            config['wireless']['peer_host'] = args.peer_host
        config['headless'] = args.headless
        config['debug'] = args.debug
    return config


def source_path(source):
    # 文件路径相对于视觉工程目录。摄像头编号直接交给采集模块。
    if isinstance(source, str):
        return str(PROJECT_DIR / source)
    return source
