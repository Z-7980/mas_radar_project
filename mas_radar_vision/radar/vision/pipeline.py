"""把一张完整画面变成“有哪些车、它们在场地哪里”，同时生成带框预览。

main.py 每拿到一张新图，就调用 process_frame(frame)。frame 是相机或录像读出的 BGR 原图。
本帧按以下顺序处理。

1. 把整张图交给车体检测器，拿到每辆车的框。
2. 按车框从原图裁出小图，逐辆交给装甲检测器，根据装甲类别得到车号。
3. 把装甲小图里的像素还原到整图，取定位点，再由 projection.py 换成场地厘米坐标。

返回 VisionResult。preview 是带框预览图，observations 是零个或多个 CarObs，
每个保存车号、场地 x/y 和置信度。elapsed 是本帧处理秒数。主程序把观测交给 world_state.py 做去重和跨帧处理。
"""

import logging
import time
from importlib.util import find_spec

from radar.core.types import CarObs, VisionResult

from .projection import FieldProjection


class VisionPipeline:
    def __init__(self, car_detector, armor_detector, projection):
        self.car_detector   = car_detector
        self.armor_detector = armor_detector
        self.projection     = projection

    @classmethod
    def load(cls, project_dir, team, mode, detection):
        # ===== 1. 载入对应阵营的标定矩阵和分层掩码 =====
        side = 'blue'
        if team == 'R':
            side = 'red'
        assets = project_dir / 'assets'
        projection = FieldProjection(assets / 'calibration' / f'calib_{side}.npy',
                                     assets / 'field' / f'map_mask_{side}.jpg', team)

        import torch
        from .detector import YOLOv5Detector

        # ===== 2. 选择推理后端并加载两份权重 =====
        # ===== 2.1 按设备和依赖列出可用后端 =====
        # 海康实机可先尝试 TensorRT，其余模式优先选 ONNX Runtime CUDA。
        weights  = project_dir / 'models'
        backends = []
        if torch.cuda.is_available():
            if mode == 'hik' and find_spec('tensorrt'):
                car_engine   = weights / 'car.engine'
                armor_engine = weights / 'armor.engine'
                if car_engine.is_file() and armor_engine.is_file():
                    backends.append(('engine', '', 'TensorRT'))
            if find_spec('onnxruntime'):
                import onnxruntime

                if 'CUDAExecutionProvider' in onnxruntime.get_available_providers():
                    backends.append(('onnx', '', 'ONNX Runtime CUDA'))
        backends.append(('onnx', 'cpu', 'ONNX Runtime CPU'))
        # 限制 PyTorch 的 CPU 线程数，避免预处理和 CPU 后备推理占满处理器。
        torch.set_num_threads(2)

        # ===== 2.2 按优先级加载车体和装甲模型 =====
        # 两个模型一起切换后端，记录实际启用的推理后端。
        for suffix, device, backend_name in backends:
            car_weights        = weights / f'car.{suffix}'
            armor_weights      = weights / f'armor.{suffix}'
            use_half_precision = suffix == 'engine'
            try:
                car = YOLOv5Detector(str(car_weights), device=device, half=use_half_precision,
                                     conf_thres=detection['car_confidence'], iou_thres=0.5, max_det=14, ui=True)
                armor = YOLOv5Detector(str(armor_weights), device=device, half=use_half_precision,
                                       conf_thres=detection['armor_confidence'], iou_thres=0.2, max_det=1, ui=True)
            except Exception as exc:
                if device == 'cpu':
                    raise
                logging.warning('%s 初始化失败，将尝试其他后端：%s', backend_name, exc)
                continue
            logging.info('推理后端 %s', backend_name)
            return cls(car, armor, projection)

    def process_frame(self, frame):
        """处理一张 H×W×3 的 BGR 图像。上游可复用原图，绘制只发生在预览副本。
        每个检测结果为 CarObs(robot_id, x_cm, y_cm, confidence)，耗时以 perf_counter 的差值计秒。
        """
        start = time.perf_counter()
        # ===== 1. 整图检测车辆 =====
        # 预览副本用于画框，原始帧保留给第 2 级模型裁剪。
        image = frame.copy()
        height, width = frame.shape[:2]
        observations = []
        for label, box, _ in self.car_detector.predict(image):
            if label != 'car':
                continue

            # ===== 1.1 按车框从原图裁剪 =====
            # 模型返回左上角坐标和框宽高，单位是原图像素。
            left, top, box_width, box_height = box
            left   = int(left)
            top    = int(top)
            right  = left + int(box_width)
            bottom = top + int(box_height)
            # 装甲检测使用原图裁剪，避免车框影响分类。数组先行（y），后列（x）。
            crop = frame[top:bottom, left:right].copy()
            if not crop.size:
                continue

            # ===== 2. 在单车 ROI 内检测装甲 =====
            # ROI 内的检测结果给出车辆编号、局部框和分类置信度。
            armors = self.armor_detector.predict(crop)
            if armors:
                image[top:bottom, left:right] = crop

            # ===== 2.1 换回原图像素，然后投影到场地 =====
            for robot_id, armor_box, confidence in armors:
                if not robot_id:
                    continue

                armor_x, armor_y, armor_width, armor_height = armor_box
                # 左上角先从车框 ROI 换回全图，随后左移一倍装甲框宽、下移一倍框高。
                # 装甲板高于轮地接触面。偏移量来自旧版机位实测，换机位时应复核。
                camera_x = min(left + armor_x - armor_width, width)
                camera_y = min(top + armor_y + armor_height, height)
                field_x, field_y = self.projection.project_world(camera_x, camera_y)
                observations.append(CarObs(robot_id, field_x, field_y, confidence))

        # ===== 3. 输出本帧观测 =====
        # 输出坐标统一为 cm，同车多框、无线补点和历史滤波交给 WorldState。
        elapsed = time.perf_counter() - start
        return VisionResult(image, tuple(observations), elapsed)
