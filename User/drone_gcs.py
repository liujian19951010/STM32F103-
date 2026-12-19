#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无人机地面站（PyQt5 上位机）

通过 TCP 连接板载端（默认 192.168.31.182:9000），实现：
  - 连接 / 断开
  - 俯仰 / 横滚 / 偏航 / 油门 四通道控制（滑块 + 按键 + 输入框 + 归零）
  - 实时接收板载回传的 8 个 float32 状态帧，曲线显示期望值 vs 实际值
  - 键盘方向键控制

协议（与板载 tcp_server.py 一致）：
  发送（上位机 → 板载，4 × float32）：pitch_set, roll_set, yaw_set, throttle
    帧头 0xAA 0x55 + 16 字节 + 1 字节校验 + 帧尾 0x55 0xAA（21 字节）
  接收（板载 → 上位机，8 × float32）：
    pitch_set, pitch_angle, roll_set, roll_angle, yaw_set, yaw_angle, throttle, reserved
    帧头 0xAA 0x55 + 32 字节 + 1 字节校验 + 帧尾 0x55 0xAA（37 字节）

依赖：pip install PyQt5
"""

import socket
import struct
import sys
import threading
import time
from collections import deque
from typing import Optional, Tuple

from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QPainter, QColor, QPen
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QLineEdit,
    QSlider, QGridLayout, QHBoxLayout, QVBoxLayout, QGroupBox, QMessageBox,
    QCheckBox, QScrollArea,
)

# ===== 帧协议常量 =====
FRAME_HEAD = b"\xAA\x55"
FRAME_TAIL = b"\x55\xAA"

# ===== 控制角量程（单位：度）=====
# 俯仰、横滚和偏航三个角度最大均为 ±30°。
PITCH_CMD_MAX = 30.0
ROLL_CMD_MAX = 30.0
YAW_CMD_MAX = 30.0

# 命令类型（与板载 tcp_server.py 一致）
CMD_CONTROL = 0x01   # 控制帧（4 float32）
CMD_STATUS = 0x02    # 状态帧（14 float32）
CMD_PID_SET = 0x03   # PID 参数下发（36 float32）
CMD_PID_GET = 0x04   # PID 参数回读（36 float32）
CMD_PID_REQ = 0x05   # PID 参数读取请求（0 负载）
CMD_INNER_DEBUG = 0x06  # 内环调试模式（3 字节标志：pitch/roll/yaw 各 1 字节，1=关闭外环）

# 状态帧负载长度（字节）：14 × float32
STATUS_PAYLOAD_LEN = 14 * 4

# PID 环顺序
PID_RING_ORDER = (
    "pitch_outer", "pitch_inner",
    "roll_outer", "roll_inner",
    "yaw_outer", "yaw_inner",
)
# 每个环的字段：kp, ki, kd, err_low, err_high, integral_limit
PID_FIELD_ORDER = ("kp", "ki", "kd", "err_low", "err_high", "integral_limit")
PID_FIELD_COUNT = len(PID_FIELD_ORDER)
PID_PARAM_COUNT = len(PID_RING_ORDER) * PID_FIELD_COUNT


def checksum8(payload: bytes) -> int:
    return sum(payload) & 0xFF


def build_frame(cmd: int, payload: bytes) -> bytes:
    chk = checksum8(bytes([cmd]) + payload)
    return FRAME_HEAD + bytes([cmd]) + payload + bytes([chk]) + FRAME_TAIL


def build_control_frame(v0: float, v1: float, v2: float, v3: float) -> bytes:
    payload = struct.pack("<4f", float(v0), float(v1), float(v2), float(v3))
    return build_frame(CMD_CONTROL, payload)


def build_pid_set_frame(params: list) -> bytes:
    """params: 按 PID_RING_ORDER × PID_FIELD_ORDER 顺序的 float"""
    payload = struct.pack(f"<{PID_PARAM_COUNT}f", *[float(v) for v in params])
    return build_frame(CMD_PID_SET, payload)


def parse_frame(data: bytes):
    """解析带类型帧，返回 (cmd, payload_bytes) 或 None"""
    if len(data) < 4:
        return None
    if data[0:2] != FRAME_HEAD:
        return None
    cmd = data[2]
    if cmd == CMD_STATUS:
        payload_len = STATUS_PAYLOAD_LEN
    elif cmd == CMD_PID_GET:
        payload_len = PID_PARAM_COUNT * 4
    else:
        return None
    frame_len = 2 + 1 + payload_len + 1 + 2
    if len(data) < frame_len:
        return None
    if data[-2:] != FRAME_TAIL:
        return None
    payload = data[3:3 + payload_len]
    if data[3 + payload_len] != checksum8(bytes([cmd]) + payload):
        return None
    return cmd, payload


class TcpClient(QObject):
    """TCP 客户端，后台线程收发，信号转发到 UI 线程"""

    status_changed = pyqtSignal(str)
    data_received = pyqtSignal(tuple)      # 状态帧 8 float
    pid_received = pyqtSignal(dict)        # PID 参数 {环名: {kp,ki,kd,integral_limit}}
    connected_changed = pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.sock: Optional[socket.socket] = None
        self._running = False
        self._recv_thread: Optional[threading.Thread] = None
        self._send_lock = threading.Lock()
        self._rx_buf = bytearray()

    def is_open(self) -> bool:
        return self.sock is not None

    def connect(self, host: str, port: int):
        self.disconnect()
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            s.connect((host, int(port)))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(0.1)
            self.sock = s
            self._running = True
            self._rx_buf = bytearray()
            self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
            self._recv_thread.start()
            self.connected_changed.emit(True)
            self.status_changed.emit(f"已连接: {host}:{port}")
        except Exception as e:
            self.sock = None
            self.connected_changed.emit(False)
            self.status_changed.emit(f"连接失败: {e}")

    def _recv_loop(self):
        while self._running and self.sock:
            try:
                data = self.sock.recv(1024)
                if not data:
                    break
                self._rx_buf.extend(data)
                while True:
                    parsed = parse_frame(bytes(self._rx_buf))
                    if not parsed:
                        # 尝试对齐帧头
                        idx = self._rx_buf.find(FRAME_HEAD)
                        if idx > 0:
                            del self._rx_buf[:idx]
                            continue
                        break
                    cmd, payload = parsed
                    frame_len = 2 + 1 + len(payload) + 1 + 2
                    del self._rx_buf[:frame_len]
                    if cmd == CMD_STATUS:
                        self.data_received.emit(struct.unpack("<14f", payload))
                    elif cmd == CMD_PID_GET:
                        self.pid_received.emit(unpack_pid_params(payload))
            except socket.timeout:
                continue
            except Exception:
                break
        # 连接断开
        if self._running:
            self.disconnect()

    def send_4f(self, v0: float, v1: float, v2: float, v3: float):
        if not self.sock:
            return
        try:
            frame = build_control_frame(v0, v1, v2, v3)
            with self._send_lock:
                self.sock.sendall(frame)
        except Exception as e:
            self.status_changed.emit(f"发送失败: {e}")
            self.disconnect()

    def send_pid_params(self, params: list):
        """发送 24 个 PID 参数"""
        if not self.sock:
            return
        try:
            frame = build_pid_set_frame(params)
            with self._send_lock:
                self.sock.sendall(frame)
        except Exception as e:
            self.status_changed.emit(f"PID 发送失败: {e}")

    def request_pid_params(self):
        """请求板载回读当前 PID 参数"""
        if not self.sock:
            return
        try:
            with self._send_lock:
                self.sock.sendall(build_frame(CMD_PID_REQ, b""))
        except Exception as e:
            self.status_changed.emit(f"PID 请求失败: {e}")

    def send_inner_debug(self, pitch: bool, roll: bool, yaw: bool):
        """发送三轴内环调试标志（每轴独立：True=关闭外环内环直驱，False=正常）"""
        if not self.sock:
            return
        try:
            flags = bytes([
                1 if pitch else 0,
                1 if roll else 0,
                1 if yaw else 0,
            ])
            with self._send_lock:
                self.sock.sendall(build_frame(CMD_INNER_DEBUG, flags))
        except Exception as e:
            self.status_changed.emit(f"内环模式发送失败: {e}")

    def disconnect(self):
        was_open = self._running or self.sock is not None
        self._running = False
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
        if was_open:
            self.connected_changed.emit(False)
            self.status_changed.emit("已断开")


def unpack_pid_params(payload: bytes) -> dict:
    """将 float 负载解析为 {环名: {kp, ki, kd, err_low, err_high, integral_limit}}"""
    vals = struct.unpack(f"<{PID_PARAM_COUNT}f", payload)
    result = {}
    for i, ring in enumerate(PID_RING_ORDER):
        base = i * PID_FIELD_COUNT
        result[ring] = {field: vals[base + j] for j, field in enumerate(PID_FIELD_ORDER)}
    return result


class CurveWidget(QWidget):
    """实时曲线控件：绘制期望值（蓝）与实际值（红）"""

    def __init__(self, title: str, max_points: int = 200, y_min: float = None, y_max: float = None, parent=None):
        super().__init__(parent)
        self.title = title
        self.max_points = max_points
        self.y_min = y_min   # 固定 Y 轴范围（None 表示自适应）
        self.y_max = y_max
        self.expect = deque(maxlen=max_points)
        self.actual = deque(maxlen=max_points)
        self.setMinimumHeight(160)

    def add_points(self, expect: float, actual: float):
        self.expect.append(expect)
        self.actual.append(actual)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()

        # 背景
        painter.fillRect(self.rect(), QColor("#1e1e1e"))

        # 网格
        painter.setPen(QPen(QColor("#333333"), 1))
        for i in range(1, 5):
            y = int(h * i / 5)
            painter.drawLine(0, y, w, y)
        for i in range(1, 6):
            x = int(w * i / 6)
            painter.drawLine(x, 0, x, h)

        # 标题
        painter.setPen(QColor("#dddddd"))
        painter.setFont(QFont("Sans", 9, QFont.Bold))
        painter.drawText(8, 16, self.title)

        # 曲线范围（固定刻度，不随数据缩放）
        if self.y_min is not None and self.y_max is not None:
            mn, mx = self.y_min, self.y_max
        else:
            all_vals = list(self.expect) + list(self.actual)
            if all_vals:
                mn, mx = min(all_vals), max(all_vals)
                if mx - mn < 0.1:
                    mx, mn = mn + 0.1, mx - 0.1
                margin = (mx - mn) * 0.1
                mn, mx = mn - margin, mx + margin
            else:
                mn, mx = -1.0, 1.0

        # 数字刻度标注（右侧 Y 轴 + 底部 X 轴）
        painter.setFont(QFont("Sans", 8))
        painter.setPen(QPen(QColor("#9e9e9e"), 1))
        for i in range(6):
            y = int(h * i / 5)
            val = mx - (mx - mn) * i / 5
            text = f"{val:.1f}"
            painter.drawText(w - painter.fontMetrics().width(text) - 4, y - 2, text)
        x_text = f"最近 {self.max_points} 点 →"
        painter.drawText((w - painter.fontMetrics().width(x_text)) // 2, h - 4, x_text)

        n = self.max_points

        def to_pts(vals, color):
            pts = []
            for i, v in enumerate(vals):
                x = int(w * i / (n - 1)) if n > 1 else 0
                norm = (v - mn) / (mx - mn) if mx > mn else 0.5
                y = int(h - norm * h)
                pts.append((x, y))
            painter.setPen(QPen(color, 1.5))
            for i in range(1, len(pts)):
                painter.drawLine(pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1])

        to_pts(list(self.expect), QColor("#4da6ff"))
        to_pts(list(self.actual), QColor("#ff5c5c"))

        # 图例
        painter.setPen(QColor("#4da6ff"))
        painter.drawText(8, h - 30, f"期望: {self.expect[-1]:.2f}" if self.expect else "期望: --")
        painter.setPen(QColor("#ff5c5c"))
        painter.drawText(8, h - 12, f"实际: {self.actual[-1]:.2f}" if self.actual else "实际: --")


class ChannelPanel(QGroupBox):
    """单通道控制面板：滑块 + 数值输入 + 归零"""

    valueChanged = pyqtSignal(float)

    def __init__(self, name: str, min_v: float, max_v: float, step: float = 0.1, parent=None):
        super().__init__(name, parent)
        self.name = name
        self.step = step
        self.min_v = min_v
        self.max_v = max_v
        self._value = 0.0

        layout = QVBoxLayout(self)

        # 数值显示
        self.value_label = QLabel("0.0")
        self.value_label.setAlignment(Qt.AlignCenter)
        self.value_label.setStyleSheet("font-size:18px; font-weight:bold; color:#eee;")
        layout.addWidget(self.value_label)

        # 滑块
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.setValue(500)
        self.slider.valueChanged.connect(self._on_slider)
        layout.addWidget(self.slider)

        # 输入框 + 按钮
        row = QHBoxLayout()
        self.minus_btn = QPushButton("-")
        self.plus_btn = QPushButton("+")
        self.zero_btn = QPushButton("归零")
        self.input = QLineEdit("0.0")
        self.input.setFixedWidth(70)
        self.input.returnPressed.connect(self._on_input)
        self.minus_btn.clicked.connect(lambda: self._bump(-1))
        self.plus_btn.clicked.connect(lambda: self._bump(1))
        self.zero_btn.clicked.connect(lambda: self.set_value(0.0))
        row.addWidget(self.minus_btn)
        row.addWidget(self.input)
        row.addWidget(self.plus_btn)
        row.addWidget(self.zero_btn)
        layout.addLayout(row)

        # 步进值设置（输入框 + 应用按钮，点击生效）
        step_row = QHBoxLayout()
        step_row.addWidget(QLabel("步进:"))
        self.step_input = QLineEdit(f"{step:g}")
        self.step_input.setFixedWidth(60)
        self.step_input.returnPressed.connect(self._on_step_input)
        step_row.addWidget(self.step_input)
        self.step_btn = QPushButton("应用")
        self.step_btn.setFixedWidth(50)
        self.step_btn.clicked.connect(self._on_step_input)
        step_row.addWidget(self.step_btn)
        step_row.addStretch(1)
        layout.addLayout(step_row)

        # 范围提示
        self.hint = QLabel(f"范围 {min_v} ~ {max_v}")
        self.hint.setStyleSheet("color:#888; font-size:10px;")
        layout.addWidget(self.hint)

    def _on_slider(self, val: int):
        v = self.min_v + (self.max_v - self.min_v) * val / 1000.0
        self._set_internal(v, update_slider=False)

    def _on_input(self):
        try:
            self.set_value(float(self.input.text()))
        except ValueError:
            self.input.setText(f"{self.value():.1f}")

    def _on_step_input(self):
        """解析步进输入框，更新 step 值"""
        try:
            s = float(self.step_input.text())
            if s <= 0:
                raise ValueError
            self.step = s
            self.step_input.setText(f"{s:g}")
        except ValueError:
            self.step_input.setText(f"{self.step:g}")

    def _bump(self, direction: int):
        self.set_value(self.value() + direction * self.step)

    def _set_internal(self, v: float, update_slider: bool = True):
        v = max(self.min_v, min(self.max_v, v))
        self._value = v
        self.value_label.setText(f"{v:.1f}")
        if update_slider:
            ratio = (v - self.min_v) / (self.max_v - self.min_v)
            self.slider.blockSignals(True)
            self.slider.setValue(int(ratio * 1000))
            self.slider.blockSignals(False)
        self.valueChanged.emit(v)

    def value(self) -> float:
        return self._value

    def set_value(self, v: float):
        self._set_internal(v, update_slider=True)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("无人机地面站（TCP）")
        self.resize(1360, 800)

        self.client = TcpClient()
        self.client.status_changed.connect(self._on_status)
        self.client.data_received.connect(self._on_data)
        self.client.pid_received.connect(self._on_pid)
        self.client.connected_changed.connect(self._on_connected)

        # 接收到的实际值
        self.actual = {
            "pitch_set": 0.0, "pitch_angle": 0.0,
            "roll_set": 0.0, "roll_angle": 0.0,
            "yaw_set": 0.0, "yaw_angle": 0.0,
            "throttle": 0.0,
        }

        # 下发参数后的待确认标记（收到板载回读即确认成功）
        self._await_pid_confirm = False

        self._build_ui()

        # 定时发送（50Hz）
        self.send_timer = QTimer(self)
        self.send_timer.timeout.connect(self._send_tick)
        self.send_timer.start(20)

    # ---------- UI ----------
    def _build_ui(self):
        # 外层：滚动区域，保证内容多时可滚动查看
        outer = QWidget()
        outer_layout = QVBoxLayout(outer)
        outer_layout.setContentsMargins(0, 0, 0, 0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)  # 内容可随窗口宽度自适应
        scroll.setFrameShape(QScrollArea.NoFrame)

        central = QWidget()
        scroll.setWidget(central)
        outer_layout.addWidget(scroll)
        self.setCentralWidget(outer)

        root = QVBoxLayout(central)

        # 顶部：连接设置
        conn_box = QHBoxLayout()
        conn_box.addWidget(QLabel("主机 IP:"))
        self.host_input = QLineEdit("192.168.31.215")
        self.host_input.setFixedWidth(130)
        conn_box.addWidget(self.host_input)
        conn_box.addWidget(QLabel("端口:"))
        self.port_input = QLineEdit("9000")
        self.port_input.setFixedWidth(70)
        conn_box.addWidget(self.port_input)
        self.connect_btn = QPushButton("连接")
        self.connect_btn.clicked.connect(self._on_connect)
        conn_box.addWidget(self.connect_btn)
        self.disconnect_btn = QPushButton("断开")
        self.disconnect_btn.clicked.connect(lambda: self.client.disconnect())
        self.disconnect_btn.setEnabled(False)
        conn_box.addWidget(self.disconnect_btn)
        conn_box.addStretch(1)
        self.status_label = QLabel("未连接")
        self.status_label.setStyleSheet("color:#ff5c5c;")
        conn_box.addWidget(self.status_label)
        root.addLayout(conn_box)

        # 中部：通道控制 + 曲线
        middle = QHBoxLayout()

        # 左侧通道控制
        ctrl_box = QGridLayout()
        self.pitch_panel = ChannelPanel("俯仰 Pitch", -PITCH_CMD_MAX, PITCH_CMD_MAX, 0.5)
        self.roll_panel = ChannelPanel("横滚 Roll", -ROLL_CMD_MAX, ROLL_CMD_MAX, 0.5)
        self.yaw_panel = ChannelPanel("偏航 Yaw", -YAW_CMD_MAX, YAW_CMD_MAX, 0.5)
        self.throttle_panel = ChannelPanel("油门 Throttle", 0, 100, 1.0)
        for panel in (self.pitch_panel, self.roll_panel, self.yaw_panel, self.throttle_panel):
            panel.valueChanged.connect(self._on_value_changed)
        ctrl_box.addWidget(self.pitch_panel, 0, 0)
        ctrl_box.addWidget(self.roll_panel, 1, 0)
        ctrl_box.addWidget(self.yaw_panel, 2, 0)
        ctrl_box.addWidget(self.throttle_panel, 3, 0)
        left_widget = QWidget()
        left_widget.setLayout(ctrl_box)
        left_widget.setFixedWidth(360)
        middle.addWidget(left_widget)

        # 右侧曲线
        chart_box = QGridLayout()
        self.charts = {}
        charts_def = [
            ("pitch", "俯仰 Pitch"),
            ("roll", "横滚 Roll"),
            ("yaw", "偏航 Yaw"),
            ("throttle", "油门 Throttle"),
        ]
        for i, (key, title) in enumerate(charts_def):
            # 俯仰/横滚显示范围与面板一致；偏航曲线画的是飞控回传的绝对航向，
            # 面板上的 ±30° 是相对基准航向的偏移，两者单位不同，曲线保持 ±180°。
            fixed_range = {
                "pitch": (-PITCH_CMD_MAX, PITCH_CMD_MAX),
                "roll": (-ROLL_CMD_MAX, ROLL_CMD_MAX),
                "yaw": (-180, 180),
                "throttle": (0, 100),
            }.get(key, (None, None))
            chart = CurveWidget(title, y_min=fixed_range[0], y_max=fixed_range[1])
            self.charts[key] = chart
            chart_box.addWidget(chart, i // 2, i % 2)
        middle.addLayout(chart_box, 1)

        root.addLayout(middle, 1)

        # 控制模式：内环调试（三轴独立关闭外环 + 各自角速度目标，横向排列）
        mode_group = QGroupBox("内环调试（关闭外环，直接设角速度目标）")
        mode_row = QHBoxLayout(mode_group)

        self.inner_debug_chks = {}   # {轴: QCheckBox}
        self.inner_target_inputs = {}  # {轴: QLineEdit}
        axes = [("pitch", "俯仰 Pitch"), ("roll", "横滚 Roll"), ("yaw", "偏航 Yaw")]
        for key, label in axes:
            chk = QCheckBox(label)
            chk.setToolTip(f"勾选后{label}走内环直驱：下方角速度目标直接驱动内环 PID，跳过外环角度环")
            chk.stateChanged.connect(self._on_inner_debug_changed)
            self.inner_debug_chks[key] = chk

            target = QLineEdit("0.0")
            target.setFixedWidth(80)
            target.setEnabled(False)
            target.returnPressed.connect(lambda k=key: self._on_inner_target_input(k))
            self.inner_target_inputs[key] = target

            mode_row.addWidget(chk)
            mode_row.addWidget(target)
        mode_row.addStretch(1)
        root.addWidget(mode_group)

        # 实时输出监控面板
        root.addWidget(self._build_output_panel())

        # PID 参数面板
        root.addWidget(self._build_pid_panel())

        # 底部：操作提示
        tip = QLabel("方向键：↑↓ 油门   ←→ 横滚   W/S 俯仰   A/D 偏航   Q 全部归零")
        tip.setStyleSheet("color:#888; font-size:11px;")
        root.addWidget(tip)

        self.setFocusPolicy(Qt.StrongFocus)

    def _build_output_panel(self):
        """构建实时输出监控面板：舵机/电机/俯仰横滚环输出值"""
        group = QGroupBox("实时输出监控")
        grid = QGridLayout(group)

        # 显示标签：名称 + 值
        self.output_labels = {}
        items = [
            ("left_servo", "左舵机偏移(°)"),
            ("right_servo", "右舵机偏移(°)"),
            ("left_motor", "左电机油门(%)"),
            ("right_motor", "右电机油门(%)"),
            ("pitch_out", "俯仰环输出"),
            ("roll_out", "横滚环输出"),
        ]
        for i, (key, name) in enumerate(items):
            name_lbl = QLabel(name)
            name_lbl.setStyleSheet("color:#888;")
            val_lbl = QLabel("--")
            val_lbl.setStyleSheet("font-size:14px; font-weight:bold; color:#4da6ff;")
            val_lbl.setMinimumWidth(80)
            self.output_labels[key] = val_lbl
            row = i // 3
            col = (i % 3) * 2
            grid.addWidget(name_lbl, row, col)
            grid.addWidget(val_lbl, row, col + 1)

        return group

    def _update_output_labels(self, left_servo, right_servo, left_motor, right_motor, pitch_out, roll_out):
        """更新实时输出监控面板的数值显示"""
        self.output_labels["left_servo"].setText(f"{left_servo:.1f}")
        self.output_labels["right_servo"].setText(f"{right_servo:.1f}")
        self.output_labels["left_motor"].setText(f"{left_motor:.1f}")
        self.output_labels["right_motor"].setText(f"{right_motor:.1f}")
        self.output_labels["pitch_out"].setText(f"{pitch_out:.2f}")
        self.output_labels["roll_out"].setText(f"{roll_out:.2f}")

    def _build_pid_panel(self):
        """构建 PID 参数设置面板（6 环 × 4 字段）"""
        group = QGroupBox("PID 参数（实时下发）")
        grid = QGridLayout(group)

        headers = ["环", "Kp", "Ki", "Kd", "积分下限", "积分上限", "积分限幅"]
        for c, h in enumerate(headers):
            lbl = QLabel(h)
            lbl.setStyleSheet("color:#4da6ff; font-weight:bold;")
            grid.addWidget(lbl, 0, c)

        self.pid_inputs = {}  # {环名: {field: QLineEdit}}
        ring_labels = {
            "pitch_outer": "俯仰外环",
            "pitch_inner": "俯仰内环",
            "roll_outer": "横滚外环",
            "roll_inner": "横滚内环",
            "yaw_outer": "偏航外环",
            "yaw_inner": "偏航内环",
        }
        for r, ring in enumerate(PID_RING_ORDER, start=1):
            grid.addWidget(QLabel(ring_labels[ring]), r, 0)
            self.pid_inputs[ring] = {}
            for c, field in enumerate(PID_FIELD_ORDER, start=1):
                edit = QLineEdit("0.0")
                edit.setFixedWidth(70)
                grid.addWidget(edit, r, c)
                self.pid_inputs[ring][field] = edit

        # 按钮行
        btn_row = QHBoxLayout()
        self.pid_send_btn = QPushButton("下发参数")
        self.pid_send_btn.clicked.connect(self._on_send_pid)
        btn_row.addWidget(self.pid_send_btn)
        self.pid_read_btn = QPushButton("从飞控读取")
        self.pid_read_btn.clicked.connect(self._on_read_pid)
        btn_row.addWidget(self.pid_read_btn)
        self.pid_save_btn = QPushButton("保存到 pid_params.txt")
        self.pid_save_btn.clicked.connect(self._on_save_pid)
        btn_row.addWidget(self.pid_save_btn)
        btn_row.addStretch(1)
        grid.addLayout(btn_row, len(PID_RING_ORDER) + 1, 0, 1, len(headers))

        return group

    # ---------- 槽函数 ----------
    def _on_connect(self):
        host = self.host_input.text().strip()
        try:
            port = int(self.port_input.text().strip())
        except ValueError:
            QMessageBox.warning(self, "错误", "端口必须为整数")
            return
        self.status_label.setText("连接中...")
        self.status_label.setStyleSheet("color:#dddddd;")
        self.client.connect(host, port)

    def _on_status(self, text: str):
        self.status_label.setText(text)

    def _on_connected(self, connected: bool):
        self.connect_btn.setEnabled(not connected)
        self.disconnect_btn.setEnabled(connected)
        if connected:
            self.status_label.setStyleSheet("color:#4da6ff;")
        else:
            self.status_label.setStyleSheet("color:#ff5c5c;")

    def _on_value_changed(self, v: float):
        # 通道值变化时立即发送一帧
        self._send_frame()

    def _send_frame(self):
        if not self.client.is_open():
            return
        # 内环调试模式下：用各自角速度目标值覆盖对应通道（作为内环角速度设定值）
        vals = {
            "pitch": self.pitch_panel.value(),
            "roll": self.roll_panel.value(),
            "yaw": self.yaw_panel.value(),
        }
        for key in ("pitch", "roll", "yaw"):
            if self.inner_debug_chks[key].isChecked():
                try:
                    vals[key] = float(self.inner_target_inputs[key].text())
                except ValueError:
                    pass  # 输入非法时回退到面板角度值
        self.client.send_4f(
            vals["pitch"],
            vals["roll"],
            vals["yaw"],
            self.throttle_panel.value(),
        )

    def _on_inner_debug_changed(self):
        """内环调试勾选状态变化：发送三轴标志并立即生效"""
        for key in ("pitch", "roll", "yaw"):
            self.inner_target_inputs[key].setEnabled(self.inner_debug_chks[key].isChecked())
        self.client.send_inner_debug(
            self.inner_debug_chks["pitch"].isChecked(),
            self.inner_debug_chks["roll"].isChecked(),
            self.inner_debug_chks["yaw"].isChecked(),
        )
        self._send_frame()
        active = [k for k in ("pitch", "roll", "yaw") if self.inner_debug_chks[k].isChecked()]
        if active:
            names = {"pitch": "俯仰", "roll": "横滚", "yaw": "偏航"}
            self.status_label.setText("🔧 内环调试开启: " + "/".join(names[k] for k in active))
        else:
            self.status_label.setText("已恢复正常模式（外环角度环）")

    def _on_inner_target_input(self, key: str):
        """内环角速度目标输入框回车：立即发送一帧"""
        self._send_frame()

    def _send_tick(self):
        # 持续按 50Hz 发送，保证板载持续收到期望值
        self._send_frame()

    def _on_data(self, data: tuple):
        # data: pitch_set, pitch_angle, roll_set, roll_angle, yaw_set, yaw_angle, throttle,
        #       left_servo, right_servo, left_motor, right_motor, pitch_out, roll_out, reserved
        (pitch_set, pitch_angle, roll_set, roll_angle,
         yaw_set, yaw_angle, throttle,
         left_servo, right_servo, left_motor, right_motor,
         pitch_out, roll_out, _reserved) = data
        self.actual = {
            "pitch_set": pitch_set, "pitch_angle": pitch_angle,
            "roll_set": roll_set, "roll_angle": roll_angle,
            "yaw_set": yaw_set, "yaw_angle": yaw_angle,
            "throttle": throttle,
        }
        # 更新曲线
        self.charts["pitch"].add_points(pitch_set, pitch_angle)
        self.charts["roll"].add_points(roll_set, roll_angle)
        self.charts["yaw"].add_points(yaw_set, yaw_angle)
        self.charts["throttle"].add_points(throttle, throttle)
        # 更新中间控制量显示
        self._update_output_labels(
            left_servo, right_servo, left_motor, right_motor, pitch_out, roll_out)

    # ---------- PID 参数 ----------
    def _collect_pid_params(self) -> Optional[list]:
        """从界面收集 PID 参数（按 PID_RING_ORDER × PID_FIELD_ORDER 顺序），非法输入返回 None"""
        vals = []
        for ring in PID_RING_ORDER:
            for field in PID_FIELD_ORDER:
                try:
                    vals.append(float(self.pid_inputs[ring][field].text()))
                except ValueError:
                    QMessageBox.warning(self, "错误", f"{ring}.{field} 不是有效数字")
                    return None
        return vals

    def _on_send_pid(self):
        vals = self._collect_pid_params()
        if vals is None:
            return
        if not self.client.is_open():
            self.status_label.setText("未连接，无法下发 PID")
            return
        self.client.send_pid_params(vals)
        # 置待确认标记，等板载回读成功后弹提示
        self._await_pid_confirm = True
        self.status_label.setText("PID 参数已发送，等待飞控确认...")

    def _on_read_pid(self):
        if not self.client.is_open():
            self.status_label.setText("未连接，无法读取 PID")
            return
        self.client.request_pid_params()
        self.status_label.setText("正在读取 PID 参数...")

    def _on_save_pid(self):
        vals = self._collect_pid_params()
        if vals is None:
            return
        try:
            lines = ["# PID 参数文件：由上位机保存\n"]
            for i, ring in enumerate(PID_RING_ORDER):
                base = i * PID_FIELD_COUNT
                for j, field in enumerate(PID_FIELD_ORDER):
                    lines.append(f"{ring}_{field}={vals[base + j]:g}")
            with open("pid_params.txt", "w", encoding="utf-8") as f:
                f.write("\n".join(lines) + "\n")
            self.status_label.setText("已保存到 pid_params.txt")
        except Exception as e:
            QMessageBox.warning(self, "错误", f"保存失败: {e}")

    def _on_pid(self, params: dict):
        """收到板载回读的 PID 参数，刷新到界面"""
        for ring, fields in params.items():
            if ring not in self.pid_inputs:
                continue
            for field, val in fields.items():
                if field in self.pid_inputs[ring]:
                    self.pid_inputs[ring][field].setText(f"{val:g}")
        # 若是下发后的确认回读，弹成功提示
        if self._await_pid_confirm:
            self._await_pid_confirm = False
            self.status_label.setText("✅ PID 参数下发成功")
            QMessageBox.information(self, "下发成功", "PID 参数已成功下发到飞控")
        else:
            self.status_label.setText("已从飞控读取 PID 参数")

    # ---------- 键盘控制 ----------
    def keyPressEvent(self, event):
        key = event.key()
        panels = {
            Qt.Key_W: self.pitch_panel,
            Qt.Key_S: self.pitch_panel,
            Qt.Key_A: self.yaw_panel,
            Qt.Key_D: self.yaw_panel,
            Qt.Key_Left: self.roll_panel,
            Qt.Key_Right: self.roll_panel,
            Qt.Key_Up: self.throttle_panel,
            Qt.Key_Down: self.throttle_panel,
        }
        if key == Qt.Key_Q:
            for p in (self.pitch_panel, self.roll_panel, self.yaw_panel, self.throttle_panel):
                p.set_value(0.0)
            return
        panel = panels.get(key)
        if panel is None:
            return
        if key in (Qt.Key_W, Qt.Key_A, Qt.Key_Up, Qt.Key_Right):
            panel.set_value(panel.value() + panel.step)
        else:
            panel.set_value(panel.value() - panel.step)
        event.accept()

    def closeEvent(self, event):
        self.client.disconnect()
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    # 深色主题
    app.setStyleSheet("""
        QWidget { background-color: #2b2b2b; color: #dddddd; }
        QGroupBox { border: 1px solid #555; border-radius: 6px; margin-top: 10px; }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: #4da6ff; }
        QLineEdit { background-color: #3c3c3c; border: 1px solid #555; border-radius: 4px; padding: 4px; }
        QPushButton { background-color: #3c3c3c; border: 1px solid #555; border-radius: 4px; padding: 6px 14px; }
        QPushButton:hover { background-color: #4a4a4a; }
        QPushButton:disabled { color: #777; background-color: #2f2f2f; }
        QSlider::groove:horizontal { height: 8px; background: #3c3c3c; border-radius: 4px; }
        QSlider::handle:horizontal { width: 18px; margin: -5px 0; background: #4da6ff; border-radius: 9px; }
        QSlider::sub-page:horizontal { background: #2f6db0; border-radius: 4px; }
    """)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
