"""YOLOv5 原有顶层导入路径的入口。"""

import sys
from pathlib import Path


def add_import_path():
    # 保留旧源码和 PyTorch 权重中的 models.*、utils.* 模块名。
    vendor_dir = str(Path(__file__).resolve().parent)
    if vendor_dir not in sys.path:
        sys.path.insert(0, vendor_dir)
