"""给标定操作员提供相机与地图的对应点选取界面。

calibrate.py 把采集对象、当前阵营和第一张图交给窗口。按“开始标定”后冻结画面。
在左侧相机图和右侧地图上按同一顺序选择对应点，每层四对，切换高度后继续选择下一层。
保存时，窗口将还原到原图尺寸的点交给 projection.py 的保存函数计算矩阵。
"""

import cv2
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QPixmap, QImage, QTextCursor
from PyQt5.QtWidgets import QWidget, QLabel, QPushButton, QVBoxLayout, QHBoxLayout, QTextEdit, QGridLayout

color       = [(255, 255, 255), (0, 255, 0), (0, 0, 255),(255, 0, 0)]                 #平面图标定颜色
mask_color  = [(255,255,255), (255, 0, 255), (255, 255, 0),(0, 255, 255)]        # mask 图显示颜色（相反色）
ROBO_HEIGHT = 4                                                                 #标定层数

class MyUI(QWidget):
    def __init__(self, team, capture, image, assets, save_calibration):
        super().__init__()
        self.state            = team
        self.capture          = capture
        self.initial_image    = image
        self.assets           = assets
        self.save_calibration = save_calibration
        self.capturing        = True
        self.initUI()

    def initUI(self):
        from PyQt5.QtWidgets import QSizePolicy  # 若文件顶部已导入可删掉这行

        # ===== 1. 创建相机和地图区域 =====
        # 左上角部分（视频，位置和大小不变）
        self.left_top_label = QLabel(self)
        self.left_top_label.setFixedSize(1350, 1000)
        self.left_top_label.setStyleSheet("border: 2px solid black;")
        self.left_top_label.mousePressEvent = self.left_top_clicked
        self.image_points = [[(0, 0)] * 4 for _ in range(ROBO_HEIGHT)]
        self.map_points   = [[(0, 0)] * 4 for _ in range(ROBO_HEIGHT)]
        self.image_count  = 0
        self.map_count    = 0

        # ===== 1.1 创建地图和掩码区域 =====
        # 右上角第一张图片（地图）
        self.right_top_label = QLabel(self)
        self.right_top_label.setFixedSize(550, 900)
        self.right_top_label.setStyleSheet("border: 2px solid black;")
        self.right_top_label.mousePressEvent = self.right_top_clicked

        # 右上角第二张图片（mask）
        self.mask_label = QLabel(self)
        self.mask_label.setFixedSize(550, 900)
        self.mask_label.setStyleSheet("border: 2px solid black;")

        # 第二张图片下方的文本框（日志）
        self.left_bottom_text = QTextEdit(self)
        self.left_bottom_text.setStyleSheet("font-size: 18px; border: 2px solid black;")

        # ===== 1.2 连接选点、切换高度与保存按钮 =====
        self.button1 = QPushButton('开始标定', self)
        self.button1.clicked.connect(self.button1_clicked)
        self.button2 = QPushButton('切换高度', self)
        self.button2.clicked.connect(self.button2_clicked)
        self.button3 = QPushButton('加载坐标', self)
        self.button3.clicked.connect(self.button3_clicked)
        self.button4 = QPushButton('保存计算', self)
        self.button4.clicked.connect(self.button4_clicked)

        # ===== 2. 加载当前阵营的标定素材 =====
        self.height = 0
        if self.state == 'R':
            self.save_path   = self.assets / 'calibration/calib_red.npy'
            right_image_path = "field/map_red.jpg"
            mask_image_path  = "field/map_mask_adv_red.jpg"
        else:
            self.save_path   = self.assets / 'calibration/calib_blue.npy'
            right_image_path = "field/map_blue.jpg"
            mask_image_path  = "field/map_mask_adv_blue.jpg"


        # ===== 2.1 读取相机首帧与地图 =====
        left_image  = self.initial_image
        right_image = cv2.imread(str(self.assets / right_image_path))
        mask_image  = cv2.imread(str(self.assets / mask_image_path))

        self.left_scale_x  = left_image.shape[1] / 1350.0
        self.left_scale_y  = left_image.shape[0] / 1000.0
        self.right_scale_x = right_image.shape[1] / 550.0
        self.right_scale_y = right_image.shape[0] / 900.0

        left_image       = cv2.cvtColor(left_image, cv2.COLOR_BGR2RGB)
        self.left_image  = cv2.resize(left_image, (1350, 1000))
        right_image      = cv2.cvtColor(right_image, cv2.COLOR_BGR2RGB)
        self.right_image = cv2.resize(right_image, (550, 900))
        self.mask_image  = cv2.cvtColor(mask_image, cv2.COLOR_BGR2RGB)
        self.mask_image  = cv2.resize(self.mask_image, (550, 900))
        self.mask_color  = mask_color
        self.update_images()

        self.camera_timer = QTimer(self)
        self.camera_timer.timeout.connect(self.update_camera)
        self.camera_timer.start(50)

        # 按钮样式 + 可拉伸
        for b in (self.button1, self.button2, self.button3, self.button4):
            self.set_button_style(b)

        # 2×2 按钮，占满第一张图下方
        grid_layout = QGridLayout()
        grid_layout.addWidget(self.button1, 0, 0)
        grid_layout.addWidget(self.button2, 0, 1)
        grid_layout.addWidget(self.button3, 1, 0)
        grid_layout.addWidget(self.button4, 1, 1)
        grid_layout.setSpacing(10)
        grid_layout.setContentsMargins(0, 0, 0, 0)
        grid_layout.setRowStretch(0, 1)
        grid_layout.setRowStretch(1, 1)
        grid_layout.setColumnStretch(0, 1)
        grid_layout.setColumnStretch(1, 1)

        buttons_widget = QWidget()
        buttons_widget.setLayout(grid_layout)
        buttons_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        # 右列1：第一张图 + 按钮区
        vbox_right_first = QVBoxLayout()
        vbox_right_first.setSpacing(10)
        vbox_right_first.setContentsMargins(0, 0, 0, 0)
        vbox_right_first.addWidget(self.right_top_label)
        vbox_right_first.addWidget(buttons_widget, 1)

        # 右列2：第二张图 + 文本框
        vbox_right_second = QVBoxLayout()
        vbox_right_second.setSpacing(10)
        vbox_right_second.setContentsMargins(0, 0, 0, 0)
        vbox_right_second.addWidget(self.mask_label)
        vbox_right_second.addWidget(self.left_bottom_text, 1)

        right_images_widget = QWidget()
        hbox_right_images   = QHBoxLayout(right_images_widget)
        hbox_right_images.setSpacing(10)
        hbox_right_images.setContentsMargins(0, 0, 0, 0)
        hbox_right_images.addLayout(vbox_right_first, 1)
        hbox_right_images.addLayout(vbox_right_second, 1)

        # 左侧：视频 + "标定区域"大字
        self.left_bottom_text_big = QLabel('标定时应按照mask颜色标定对应区域', self)
        self.left_bottom_text_big.setAlignment(Qt.AlignCenter)
        self.left_bottom_text_big.setStyleSheet(
            "font-size: 50px; font-weight: bold; border: 2px solid black;")

        vbox_left = QVBoxLayout()
        vbox_left.setSpacing(10)
        vbox_left.setContentsMargins(0, 0, 0, 0)
        vbox_left.addWidget(self.left_top_label)
        vbox_left.addWidget(self.left_bottom_text_big, 1)

        hbox = QHBoxLayout()
        hbox.setSpacing(10)
        hbox.addLayout(vbox_left, 0)
        hbox.addWidget(right_images_widget, 0)

        self.setLayout(hbox)
        self.setGeometry(0, 0, 2500, 1000)   # 高度只延伸到 1250
        self.setWindowTitle('Calibration UI')
        self.setWindowFlags(Qt.FramelessWindowHint)

    def keyPressEvent(self, event):
        # 按下键盘事件
        if event.key() == Qt.Key_Escape:
            self.close()

    def update_images(self):
        left_pixmap = self.convert_cvimage_to_pixmap(self.left_image)
        self.left_top_label.setPixmap(left_pixmap)

        right_pixmap = self.convert_cvimage_to_pixmap(self.right_image)
        self.right_top_label.setPixmap(right_pixmap)

        mask_pixmap = self.convert_cvimage_to_pixmap(self.mask_image)
        self.mask_label.setPixmap(mask_pixmap)

    def update_camera(self):
        if self.capturing:
            captured = self.capture.read()
            if captured is None:
                return
            _, img0 = captured
            left_image      = cv2.cvtColor(img0, cv2.COLOR_BGR2RGB)
            self.left_image = cv2.resize(left_image, (1350, 1000))
            self.update_images()

    # ===== 图像与地图选点 =====
    def left_top_clicked(self, event):
        # 图像点击事件
        if not self.capturing:
            # 窗口内点击位置要还原成相机原图像素，供透视变换使用。
            x = int(event.pos().x() * self.left_scale_x)
            y = int(event.pos().y() * self.left_scale_y)

            self.image_points[self.height][self.image_count % 4] = (x, y)

            cv2.circle(self.left_image, (int(x / self.left_scale_x), int(y / self.left_scale_y)), 4, color[self.height],
                       -1)
            cv2.putText(self.left_image, str(self.image_count % 4),
                        (int(x / self.left_scale_x), int(y / self.left_scale_y)), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        color[self.height], 3)

            self.image_count += 1
            self.update_images()
            self.append_text(f'图像真实点击坐标：({x}, {y})')

    def right_top_clicked(self, event):
        # 地图点击事件
        if not self.capturing:
            # 地图点也还原到原始地图像素，同层与左图按选点编号对应。
            x = int(event.pos().x() * self.right_scale_x)
            y = int(event.pos().y() * self.right_scale_y)
            self.map_points[self.height][self.map_count % 4] = (x, y)

            cv2.circle(self.right_image, (int(x / self.right_scale_x), int(y / self.right_scale_y)), 4,
                       color[self.height],
                       -1)
            cv2.putText(self.right_image, str(self.map_count % 4),
                        (int(x / self.right_scale_x), int(y / self.right_scale_y)), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        color[self.height], 2)
            # mask 图同步画点，用当前高度的相反色
            mc = self.mask_color[self.height]
            cv2.circle(self.mask_image, (int(x / self.right_scale_x), int(y / self.right_scale_y)), 4, mc, -1)
            cv2.putText(self.mask_image, str(self.map_count % 4),
                        (int(x / self.right_scale_x), int(y / self.right_scale_y)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, mc, 2)

            self.map_count += 1
            self.update_images()
            self.append_text(f'地图真实点击坐标：({x}, {y})')

    # ===== 开始标定、切换高度与保存 =====
    def button1_clicked(self):
        # 按钮1点击事件
        self.append_text('开始标定')
        # 冻结当前左图，防止标定期间因视频变化造成点对不一致。
        self.capturing = False

        print('开始标定')

    def button2_clicked(self):
        # 按钮2点击事件
        self.append_text('切换高度')
        self.image_count = 0
        self.map_count   = 0
        self.height      = (self.height + 1) % ROBO_HEIGHT
        print('切换高度')

    def button3_clicked(self):                      ##开发撤销按键
        # 按钮3点击事件
        self.append_text('N/A')  # 该功能还未制作

        print('N/A')

    def button4_clicked(self):
        # 按钮4点击事件
        print(self.image_points)
        print(self.map_points)
        # ===== 验证点对并保存四层透视矩阵 =====
        try:
            self.save_calibration(self.save_path, self.image_points, self.map_points)
        except ValueError as exc:
            self.append_text(str(exc))
            return

        self.append_text('保存计算')
        print('保存计算', self.save_path)
        self.close()

    def convert_cvimage_to_pixmap(self, cvimage):
        height, width, channel = cvimage.shape
        bytes_per_line = 3 * width
        qimage         = QImage(cvimage.data, width, height, bytes_per_line, QImage.Format_RGB888)
        pixmap         = QPixmap.fromImage(qimage)
        return pixmap

    def set_button_style(self, button):
        button.setStyleSheet("QPushButton { font-size: 20px; }")

    def append_text(self, text):
        # 在文本组件中追加文本
        current_text = self.left_bottom_text.toPlainText()
        self.left_bottom_text.setPlainText(current_text + '\n' + text)
        # 自动向下滚动文本组件
        cursor = self.left_bottom_text.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.left_bottom_text.setTextCursor(cursor)
