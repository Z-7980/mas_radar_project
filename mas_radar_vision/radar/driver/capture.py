"""送出最新一张图，供 main.py 做识别，也供 calibrate.py 选点。

test 读取一张样例图，video 读录像或普通摄像头，hik 用海康 SDK 取流。
连续输入由采集线程读帧。缓冲只留最新一张，处理慢时允许跳过中间帧，避免预览一直落后。

read(after=上一帧序号, timeout=等待秒数) 返回 (新帧序号, 图像)。
等不到新帧时返回 None。录像结束由 finished 表示，采集失败会抛出错误。
"""

import sys
import time
from ctypes import POINTER, cast, c_ubyte
from threading import Condition, Event, Thread

import cv2
import numpy as np


class Capture:
    def __init__(self, mode, source, team, exposure=None, gain=17.9):
        # ===== 1. 采集源与相机参数 =====
        self.mode     = mode
        self.source   = source
        self.team     = team
        self.exposure = exposure
        self.gain     = gain

        # ===== 2. 线程状态与最新帧 =====
        self._ready  = Condition()
        self._stop   = Event()
        self._thread = None

        # ===== 2.1 设置帧缓存、序号和结束状态 =====
        # 缓冲只留最新图像，推理较慢时会跨帧，避免显示积压。
        self._frame    = None
        self._sequence = 0
        self._finished = False
        self._error    = None

    def start(self):
        # ===== 1. 静态图直接读取 =====
        # 文件只解码一次，采集线程只用于连续输入。
        if self.mode == 'test':
            image = cv2.imread(str(self.source))
            if image is None:
                raise RuntimeError(f'无法读取测试图片 {self.source}')
            self._publish(image)
            return

        # ===== 2. 连续输入启动采集线程 =====
        if self.mode not in ('video', 'hik'):
            raise ValueError(f'未知采集模式 {self.mode}')
        self._thread = Thread(target=self._run, daemon=True)
        self._thread.start()

    def read(self, after=0, timeout=0):
        """等待序号大于 after 的最新帧，timeout 使用秒。
        调用方把上次序号传回即可避免重复推理。同一帧数据可给标定窗口反复显示。
        """
        # ===== 1. 定义什么时候结束等待 =====
        # after 是调用方最后消费的帧序号，超时返回 None，采集异常沿用原错误链。
        def frame_ready():
            if self._sequence > after:
                return True
            return self._finished or self._stop.is_set()

        # ===== 2. 等待通知，返回新帧或报错 =====
        with self._ready:
            self._ready.wait_for(frame_ready, timeout)
            if self._error is not None:
                raise RuntimeError(f'采集失败：{self._error}') from self._error
            if self._sequence > after:
                return self._sequence, self._frame
            return None

    # 让调用方像读变量一样写 capture.finished，无需加括号。
    # 后台采集线程退出后，该值为 True。录像读完和采集异常都会结束线程。
    # 要区分正常结束与采集失败，可通过 read() 取得异常。
    def finished(self):
        with self._ready:
            return self._finished

    def stop(self):
        self._stop.set()
        with self._ready:
            self._ready.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2)

    # 在同一个条件锁内更新图像和序号，唤醒等待新帧的调用方。
    def _publish(self, frame):
        with self._ready:
            self._frame = frame
            self._sequence += 1
            self._ready.notify_all()

    def _run(self):
        try:
            if self.mode == 'hik':
                self._read_hik()
            else:
                self._read_video()
        except (Exception, SystemExit) as exc:
            with self._ready:
                self._error = exc
        # 文件结束和采集异常都会唤醒等待方。异常详情保留在 _error。
        finally:
            with self._ready:
                self._finished = True
                self._ready.notify_all()

    # ===== OpenCV 录像／普通相机 =====
    def _read_video(self):
        video = cv2.VideoCapture(self.source)
        try:
            if not video.isOpened():
                raise RuntimeError(f'无法打开视频或相机 {self.source}')

            # ===== 1. 根据录像帧率安排读取间隔 =====
            period = 0
            if isinstance(self.source, str):
                fps = video.get(cv2.CAP_PROP_FPS)
                if fps > 0:
                    period = 1 / fps

            # ===== 2. 读取并发布最新图像 =====
            next_frame_at = time.monotonic()
            while not self._stop.is_set():
                ok, frame = video.read()
                if not ok:
                    # 如果是摄像头（source 是数字）：短暂等待重试，有些 USB 相机偶尔会短暂丢帧，不要直接退出。
                    if isinstance(self.source, int):
                        self._stop.wait(0.05)
                        continue
                    # 录像读完后结束线程。此前一直没有读到帧时报告输入错误。
                    if self._sequence == 0:
                        raise RuntimeError(f'视频或相机没有返回画面 {self.source}')
                    break
                self._publish(frame)
                if period:
                    # 录像按原始帧率播放，采集端仍只保留最新一帧。
                    next_frame_at += period
                    self._stop.wait(max(0, next_frame_at - time.monotonic()))
        finally:
            video.release()

    # ===== 海康工业相机 =====
    def _read_hik(self):
        from .hik_camera import image_control, set_Value

        if sys.platform.startswith('win'):
            from third_party.hik_sdk.MvImport import MvCameraControl_class as sdk
        else:
            from third_party.hik_sdk.MvImport_Linux import MvCameraControl_class as sdk

        # ===== 1. 枚举 USB 与网口相机 =====
        # 枚举 USB 与网口设备，找不到相机时每 0.5 s 重试。
        devices = sdk.MV_CC_DEVICE_INFO_LIST()
        while not self._stop.is_set():
            result = sdk.MvCamera.MV_CC_EnumDevices(sdk.MV_GIGE_DEVICE | sdk.MV_USB_DEVICE, devices)
            if result == 0 and devices.nDeviceNum:
                break
            self._stop.wait(0.5)
        else:
            return

        # ===== 2. 建立独占连接并启动海康取流 =====
        # 设备句柄、独占连接和取流按顺序开启，在 finally 中逐级释放。
        camera = sdk.MvCamera()
        info   = cast(devices.pDeviceInfo[0], POINTER(sdk.MV_CC_DEVICE_INFO)).contents
        result = camera.MV_CC_CreateHandle(info)
        if result != 0:
            raise RuntimeError(f'海康创建句柄失败 {result:#x}')
        try:
            result = camera.MV_CC_OpenDevice(sdk.MV_ACCESS_Exclusive, 0)
            if result != 0:
                raise RuntimeError(f'海康打开设备失败 {result:#x}')
            try:
                # ===== 2.1 写入曝光与增益 =====
                # 曝光使用微秒，增益由 YAML 配置。写完参数再启动取流。
                exposure = self.exposure
                if exposure is None:
                    exposure = 17500
                    if self.team == 'R':
                        exposure = 17000
                set_Value(camera, param_type='float_value', node_name='ExposureTime', node_value=exposure)
                set_Value(camera, param_type='float_value', node_name='Gain', node_value=self.gain)
                result = camera.MV_CC_StartGrabbing()
                if result != 0:
                    raise RuntimeError(f'海康启动取流失败 {result:#x}')
                try:
                    # ===== 2.2 读取缓冲大小并循环取帧 =====
                    # 缓冲大小从 SDK 的 PayloadSize 读取，适配实际分辨率和像素格式。
                    payload = sdk.MVCC_INTVALUE_EX()
                    result  = camera.MV_CC_GetIntValueEx('PayloadSize', payload)
                    if result != 0:
                        raise RuntimeError(f'海康读取 PayloadSize 失败 {result:#x}')
                    buffer     = (c_ubyte * payload.nCurValue)()
                    frame_info = sdk.MV_FRAME_OUT_INFO_EX()
                    while not self._stop.is_set():
                        result = camera.MV_CC_GetOneFrameTimeout(buffer, payload.nCurValue, frame_info, 1000)
                        if result == 0:
                            frame = image_control(data=np.asarray(buffer), stFrameInfo=frame_info)
                            if frame is not None:
                                # SDK 会循环复用取流缓冲，发布给推理线程时拷贝一份。
                                self._publish(frame.copy())
                finally:
                    camera.MV_CC_StopGrabbing()
            finally:
                camera.MV_CC_CloseDevice()
        finally:
            camera.MV_CC_DestroyHandle()
