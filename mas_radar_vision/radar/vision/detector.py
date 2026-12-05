"""用一份 YOLOv5 权重，在一张图片里找目标。

pipeline.py 会创建两个 YOLOv5Detector。车体模型接收整张画面，装甲模型接收裁出来的一辆车。
它们用的是同一个类，能找出什么由各自加载的权重决定。类别名从同名 ONNX 文件读取。

predict(img) 接收一张 BGR 图片，返回若干条结果。每条是（类别名，[左，上，宽，高]，置信度）。
框的单位是输入图片的像素。从一辆车的小图里识别出的框，就以那张小图的左上角为原点。
本文件负责缩放、运行模型和去掉重复框。启用 ui 时会直接在传入的图上画框。
整图裁剪、小图坐标还原和场地定位由 pipeline.py 串起来。
"""

# 导入需要的库
import ast
import time
from pathlib import Path

import cv2

from third_party.yolov5 import add_import_path

add_import_path()

from utils.general import (LOGGER, check_img_size, scale_boxes)

# 导入letterbox

import random
import torch
import numpy as np
from utils.general import non_max_suppression, xyxy2xywh
from utils.torch_utils import select_device
from utils.plots import Annotator
from models.common import DetectMultiBackend
from utils.augmentations import letterbox


def model_labels(weights):
    """从 ONNX 元数据读取类别。TensorRT 使用同名 ONNX 的类别顺序。"""
    import onnx

    # 引擎与同名 ONNX 成对部署，类别顺序以 ONNX 的 names 元数据为准。
    path     = Path(weights).with_suffix('.onnx')
    model    = onnx.load(path, load_external_data=False)
    metadata = {}
    for item in model.metadata_props:
        metadata[item.key] = item.value
    if 'names' not in metadata:
        raise ValueError(f'模型缺少类别元数据 {path}')
    return {'names': ast.literal_eval(metadata['names'])}


class YOLOv5Detector:
    def __init__(self, weights_path, img_size=(640, 640), conf_thres=0.70, iou_thres=0.2, max_det=10,
                 device='', classes=None, agnostic_nms=False, augment=False, visualize=False, half=True, dnn=False,
                 data=None, ui=False):
        # ===== 1. 加载模型与类别 =====
        self.ui     = ui
        self.device = select_device(device)

        labels = data
        if labels is None:
            labels = model_labels(weights_path)
        self.model = DetectMultiBackend(weights_path, device=self.device, dnn=dnn, fp16=half, data=labels)

        # ===== 1.1 准备类别名称、输入尺寸和绘图颜色 =====
        self.names    = self.model.names
        self.img_size = check_img_size(img_size, s=self.model.stride)
        self.colors   = []
        for _ in self.names:
            color = [random.randint(0, 255), random.randint(0, 255), random.randint(0, 255)]
            self.colors.append(color)

        # ===== 2. 确定推理参数并预热 =====
        # 推理精度由模型输入决定。CPU 预处理保留 FP32，模型封装按输入类型转换。
        self.half = self.model.fp16 and self.device.type != 'cpu'
        if self.model.pt or self.model.jit:
            if self.half:
                self.model.model.half()
            else:
                self.model.model.float()

        # ===== 2.1 保存置信度、NMS 和检测数量限制 =====
        self.save_time    = 0
        self.conf_thres   = conf_thres
        self.iou_thres    = iou_thres
        self.max_det      = max_det
        self.classes      = classes
        self.agnostic_nms = agnostic_nms
        self.augment      = augment
        self.visualize    = visualize

        # ===== 2.2 构造样例输入并预热 =====
        # 模型预热用 1 张三通道图。img_size 保存模型输入的高和宽。
        warmup_shape = (1, 3) + tuple(self.img_size)
        self.model.warmup(imgsz=warmup_shape)

    def predict(self, img):
        """对 BGR 图像或单车 ROI 推理，返回 (类别名, [左, 上, 宽, 高], 置信度) 列表。
        框坐标相对本次输入。启用 ui 时在该输入图上绘制框，所以上游用专门的预览图或裁剪副本。
        """
        # ===== 1. 准备模型输入 =====
        im0 = img.copy()
        # 等比例缩放并补边。检测结束后用 scale_boxes 把框还原到输入图。
        im = letterbox(im0, self.img_size, self.model.stride, auto=self.model.pt)[0]

        im = im.transpose((2, 0, 1))[::-1]  # HWC to CHW, BGR to RGB
        im = np.ascontiguousarray(im)       # 连续内存排列

        # ===== 1.1 将 NumPy 图像转为模型设备上的张量 =====
        im = torch.from_numpy(im).to(self.device)
        if self.half:
            im = im.half()
        else:
            im = im.float()
        # 模型输入使用 [0, 1] 像素值，单张图补成 NCHW 批次。
        im /= 255
        if len(im.shape) == 3:
            im = im[None]  # expand for batch dim

        # ===== 2. 执行推理和 NMS =====
        pred = self.model(im, augment=self.augment, visualize=self.visualize)

        # NMS，过滤重复检测框
        pred = non_max_suppression(pred, self.conf_thres, self.iou_thres, self.classes, self.agnostic_nms,
                                   max_det=self.max_det)

        # ===== 3. 还原像素坐标并绘制检测框 =====
        detections = []

        # 处理预测结果
        for det in pred:
            # gn = torch.tensor(im0.shape)[[1, 0, 1, 0]]  # normalization gain whwh
            if len(det):

                det[:, :4] = scale_boxes(im.shape[2:], det[:, :4], im0.shape).round()
                # print(det)
                for row in reversed(det):
                    # 每行前四项是框坐标，最后两项是置信度和类别编号。
                    xyxy = list(row[:-2])
                    conf = row[-2]
                    cls  = row[-1]
                    # 先取中心和宽高，再把中心点换算为左上角，便于上层直接裁剪。
                    xywh       = (xyxy2xywh(torch.tensor(xyxy).view(1, 4))).view(-1).tolist()
                    center_x   = round(xywh[0])
                    center_y   = round(xywh[1])
                    box_width  = round(xywh[2])
                    box_height = round(xywh[3])
                    left       = center_x - box_width // 2
                    top        = center_y - box_height // 2
                    xywh       = [left, top, box_width, box_height]

                    # ===== 3.1 按需在传入图像上画框 =====
                    if self.ui:
                        annotator = Annotator(np.ascontiguousarray(img), line_width=3, example=str(self.names))
                        # print(int(cls))
                        label = f'{self.names[int(cls)]} {conf:.2f}'
                        annotator.box_label(xyxy, label, color=self.colors[int(cls)])

                    # ===== 3.2 整理本个检测框的返回值 =====
                    cls  = self.names[int(cls)]
                    conf = float(conf)
                    line = (cls, xywh, conf)
                    detections.append(line)
        # if self.save_data:
        #     if time.time() - self.save_time >= 1:
        #         self.save_time = time.time()
        #         save_path = "save_data/img/" + str(round(time.time())) + ".jpg"
        #         cv2.imwrite(save_path, img)
        #         # save_path = "save_data/img_ui/img_ui_" + str(round(time.time())) + ".jpg"
        #         # cv2.imwrite(save_path, im0)
                # print(1)

        # LOGGER.info(f'({t3 - t2:.3f}s)')

        return detections
