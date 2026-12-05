"""把主程序已经算好的结果画到三个 OpenCV 窗口。

show_preview() 接收 VisionResult，显示相机画面的识别框。
refresh() 接收 WorldSnapshot，画地图和裁判状态，并把无线面板拼到状态窗口。
地图用场地厘米坐标换算画图像素，串口仍从 WorldSnapshot 读取原始坐标。
每轮也处理窗口按键，Esc 由主程序解释为退出。
"""

import time

import cv2
import numpy as np

from radar.core.constants import FIELD_HEIGHT_CM, FIELD_WIDTH_CM, ROBOT_NUMBERS, opponent_team

from .rf_ui_panel import draw_rf_panel


class OpenCVView:
    def __init__(self, team, map_path):
        self.team      = team
        self.map_image = cv2.imread(str(map_path))
        if self.map_image is None:
            raise RuntimeError(f'无法读取地图 {map_path}')
        self._shown = set()

    # 判断窗口是否允许显示，未创建则放行，已关闭或异常返回不可见
    def _visible(self, window):
        # 未创建的窗口允许首次显示。关闭过的窗口在后台运行时保持关闭。
        if window not in self._shown:
            return True
        try:
            return cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) >= 1
        except cv2.error:
            return False
    # 底层图像显示，送入窗口并登记该窗口已创建
    def _show(self, window, frame):
        cv2.imshow(window, frame)
        self._shown.add(window)

    # 按比例缩放视觉结果图，展示相机识别预览画面
    def show_preview(self, result):
        # ===== 相机画面按原比例缩放 =====
        if self._visible('img'):
            height, width = result.preview.shape[:2]
            # 按原图比例缩小到最大显示范围，避免视频被拉伸。
            scale = min(1, 1300 / width, 900 / height)
            size  = (max(1, int(width * scale)), max(1, int(height * scale)))
            self._show('img', cv2.resize(result.preview, size, interpolation=cv2.INTER_AREA))

    # 在场地底图上绘制各机器人坐标点位，生成俯视地图
    def _show_map(self, positions):
        # 每次从底图开始叠加本轮坐标，过期目标不会留在上一张画面上。
        field = self.map_image.copy()
        height, width = field.shape[:2]

        # ===== 把每辆车的场地坐标换成底图像素 =====
        for name, (x_cm, y_cm) in positions.items():
            # 显示层只做像素缩放，场地坐标 y 向上，图像行号向下。
            x     = min(width - 1, int(x_cm * width / FIELD_WIDTH_CM))
            y     = min(height - 1, int((FIELD_HEIGHT_CM - y_cm) * height / FIELD_HEIGHT_CM))
            color = (0, 0, 255) if name.startswith('R') else (255, 0, 0)
            cv2.circle(field, (x, y), 15, color, -1)
            cv2.putText(field, name, (x - 5, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 2.5, (255, 255, 255), 5)
            cv2.putText(field, f'({x_cm:.0f},{y_cm:.0f})', (x - 100, y + 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 4)
        self._show('map', cv2.resize(field, (600, 320)))

    # 绘制裁判信息、机器人坐标、血量、通信状态的调试面板
    def _show_status(self, world, timing_text):
        # ===== 1. 建立背景并准备阵营颜色 =====
        panel = np.zeros((480, 1080, 3), dtype=np.uint8)
        # 面板绘制裁判标记、前哨血量和无线接收状态，坐标旁显示观测来源。
        referee     = world.referee
        enemy       = opponent_team(self.team)
        team_color  = (0xFF, 0xDF, 0) if self.team == 'B' else (0, 0, 0xFF)
        enemy_color = (0, 0, 0xFF) if enemy == 'R' else (0xFF, 0xDF, 0)
        font        = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(panel, f'TEAM [{self.team}]', (10, 50), font, 1.2, team_color, 3)
        cv2.putText(panel, 'Coord Information (cm):', (10, 100), font, 0.8, team_color, 2)
        cv2.putText(panel, 'Mark Status:', (10, 180), font, 0.8, enemy_color, 2)

        # ===== 2. 绘制各车坐标、数据来源与标记 =====
        for index, number in enumerate(ROBOT_NUMBERS):
            name     = f'{enemy}{number}'
            position = world.positions.get(name)
            label    = f'{position[0]:.0f},{position[1]:.0f} [{world.sources[name]}]' if position else '--'
            cv2.putText(panel, f'{name}: {label}', (10 + 260 * index, 140), font, 0.6, enemy_color, 2)
            cv2.putText(panel, f'{name}: {referee.marks.get(name, "--")}', (10 + 105 * index, 220),
                        font, 0.6, enemy_color, 2)

        # ===== 3. 显示前哨血量与比赛状态 =====
        cv2.putText(panel, f'Our Tower HP: {referee.tower_hp.get(self.team, "--")}',
                    (10, 270), font, 0.7, team_color, 2)
        cv2.putText(panel, f'Enemy Tower HP: {referee.tower_hp.get(enemy, "--")}',
                    (310, 270), font, 0.7, enemy_color, 2)
        status_lines = (
            f'Remain time: {referee.remain_time}',
            f'Vulnerability chances: {referee.vulnerability_chances}',
            f'Vulnerability active: {referee.vulnerability_active}',
            timing_text,
        )
        for row, label in enumerate(status_lines):
            cv2.putText(panel, label, (10, 320 + row * 40), font, 0.8, (255, 255, 255), 2)

        # ===== 4. 将无线面板拼到裁判信息下方 =====
        self._show('information_ui', np.vstack((panel, draw_rf_panel(world.radio))))

    # 统一刷新地图与状态窗口，监听Esc按键，全部窗口关闭时做节流休眠
    def refresh(self, world, timing_text, delay_ms):
        """刷新地图和信息窗口。delay_ms 为本轮 GUI 事件等待时长，返回 False 表示收到 Esc。
        """
        # ===== 1. 绘制地图和信息面板 =====
        if self._visible('map'):
            self._show_map(world.positions)
        if self._visible('information_ui'):
            self._show_status(world, timing_text)

        # ===== 2. 处理按键与窗口关闭 =====
        for window in self._shown:
            if self._visible(window):
                return cv2.waitKey(delay_ms) != 27
        # 窗口全部关闭后 waitKey 会立即返回，沿用原节流周期。
        time.sleep(delay_ms / 1000)
        return True

    # 关闭全部OpenCV窗口，程序退出时清理
    @staticmethod
    def close():
        cv2.destroyAllWindows()
