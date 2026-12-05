"""把相机图上的一个像素点，换成裁判系统使用的场地位置。

pipeline.py 提供原图上的 (camera_x, camera_y)。project() 用地面和各高地的透视矩阵分别试算，
根据地图掩码选出该点所属的高度层。相同的相机像素落到不同高度，算出的场地点会不同。
project_world() 再按红蓝阵营换轴和翻转，返回 (x_cm, y_cm)。具体方向和算例在该函数开头。

标定时，calibrate.py 调用 save_calibration()，把每层的四组相机与地图对应点转成矩阵写入 .npy。
比赛或录像回放时，pipeline.py 加载这组矩阵和同阵营掩码。
"""

import cv2
import numpy as np

from radar.core.constants import FIELD_HEIGHT_CM, FIELD_WIDTH_CM


class FieldProjection:
    def __init__(self, matrices_path, mask_path, team):
        # 读取四层数值矩阵。旧版对象数组需要经标定工具重新生成。
        try:
            matrices = np.load(matrices_path, allow_pickle=False)
        except ValueError as exc:
            raise ValueError(
                f'标定矩阵格式无效：{matrices_path}。请运行 '
                f'python calibrate.py --team {team}，按实际机位完成四层标定并保存'
            ) from exc
        if matrices.shape != (4, 3, 3) or not np.isfinite(matrices).all():
            raise ValueError(f'标定文件应包含四张数值矩阵：{matrices_path}')
        # 矩阵顺序和标定工具一致，依次为地面（黑）、中央高地（绿）、侧面高地（蓝）、制高点（红）。
        self.ground, self.center, self.side, self.point = matrices
        self.team = team
        self.mask = cv2.imread(str(mask_path))
        if self.mask is None:
            raise RuntimeError(f'无法读取地图掩码 {mask_path}')

    def _project(self, point, matrix):
        x, y = cv2.perspectiveTransform(point, matrix)[0, 0]
        # 透视点可能落到画面外，读取掩码前先限制在图像边界内。
        height, width = self.mask.shape[:2]
        return min(max(int(x), 0), width - 1), min(max(int(y), 0), height - 1)

    def project(self, camera_x, camera_y):
        """由相机原图像素求竖版标定图的整数像素 (x, y)。
        先按地面高度试算，若掩码判定不是地面，则依次用高地图层各自的矩阵重新投影。
        """
        point = np.array([[[camera_x, camera_y]]], dtype=np.float32)
        # ===== 1. 尝试地面层 =====
        # 先用地面层，按掩码颜色依次检查侧面高地、中央高地、制高点。
        ground = self._project(point, self.ground)
        x, y = ground
        # 掩码是有损 JPEG。黑色边缘可能读到 1~4，三个 BGR 通道均小于 5 时按地面处理。
        blue, green, red = self.mask[y, x]
        if blue < 5 and green < 5 and red < 5:
            return ground

        # ===== 2. 检查各高地层 =====
        # OpenCV 的 BGR 通道依次为蓝、绿、红，对应侧面高地、中央高地、制高点。
        # 判定要在本层矩阵投出的坐标处读掩码，因此每换一个高度都重新算一遍点。
        # ===== 2.1 侧面高地对应蓝色 =====
        x, y = self._project(point, self.side)
        blue, green, red = self.mask[y, x]
        if blue > green and blue > red:
            return x, y

        # ===== 2.2 中央高地对应绿色 =====
        x, y = self._project(point, self.center)
        blue, green, red = self.mask[y, x]
        if green > blue and green > red:
            return x, y

        # ===== 2.3 制高点对应红色 =====
        x, y = self._project(point, self.point)
        blue, green, red = self.mask[y, x]
        if red > blue and red > green:
            return x, y
        return ground


    def project_world(self, camera_x, camera_y):
        """将相机原图像素 (camera_x, camera_y) 转成统一的场地厘米坐标 (X, Y)。

        裁判场地系的原点在红方补给站附近的围挡交点。X 沿长边向蓝方，Y 沿短边向红方停机坪。
        标定图是宽 1500、高 2800 的竖图，原图像素以左上为 (0, 0)，向右为 +x，向下为 +y。

                          左上角对应场地点    图向右 +x    图向下 +y    输出 (X, Y)
          蓝方竖版标定图        (0, 0)           +Y           +X          (y, x)
          红方竖版标定图     (2800, 1500)        -Y           -X          (2800-y, 1500-x)

        例如竖图上的 (x=300, y=1000)，蓝方得到 (1000, 300)，红方得到 (1800, 1200)。
        表中的 2800、1500 是场地尺寸。图像取样边界为 2799、1499，沿用已有边界约定。
        OpenCV 小地图再把世界 Y 换算为从上往下的行号，串口直接发送这里的厘米坐标。
        """
        # 标定图为竖版。投影出口统一换成裁判场地坐标，单位 cm，y 向上。
        x, y = self.project(camera_x, camera_y)
        # 竖版标定图先交换坐标轴。红方视角再翻转两轴，和蓝方统一到同一个场地原点。
        if self.team == 'R':
            return FIELD_WIDTH_CM - y, FIELD_HEIGHT_CM - x
        return y, x


def save_calibration(path, image_points, map_points):
    """把图像像素与对应地图像素保存为四层透视矩阵，数组形状为 (4, 3, 3)。
    两个点集形状都是 (4, 4, 2)。第一维为高度层，第二维的两侧点号必须一一对应。
    点组无效时抛出 ValueError，供标定窗口提示重选。
    """
    # ===== 1. 整理并检查标定点 =====
    image_points = np.asarray(image_points, dtype=np.float32)
    map_points   = np.asarray(map_points, dtype=np.float32)
    # 数据形状为 4 层 × 4 对点 × 2 维坐标，同一编号的两点必须对应场地同一点。
    if image_points.shape != (4, 4, 2) or map_points.shape != (4, 4, 2):
        raise ValueError('每个标定层需要四组图像与地图对应点')

    # ===== 2. 计算并保存四层矩阵 =====
    layer_matrices = []
    for layer in range(4):
        matrix = cv2.getPerspectiveTransform(image_points[layer], map_points[layer])
        layer_matrices.append(matrix)
    matrices = np.array(layer_matrices)

    # ===== 2.1 检查矩阵后写入文件 =====
    # 重合或共线等退化点组可能生成奇异矩阵，校验通过才覆盖标定文件。
    if not np.isfinite(matrices).all() or np.any(np.linalg.matrix_rank(matrices) < 3):
        raise ValueError('标定点尚未选全，或对应点无法建立透视变换')
    np.save(path, matrices, allow_pickle=False)
