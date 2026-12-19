#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无人机地面站（PyQt5 + 串口版）

与 drone_gcs.py 使用完全相同的帧协议，只是把传输层从 TCP 换成了串口，
与飞控硬件模块 Hardware/Comm.c 直接对接（USART1，默认 115200-8-N-1）。

功能：
  - 串口连接 / 断开（自动枚举串口，可选波特率）
  - 俯仰 / 横滚 / 偏航 / 油门 四通道控制（滑块 + 按键 + 输入框 + 归零）
  - 实时接收飞控回传的 14 个 float32 状态帧，曲线显示期望值 vs 实际值
  - 6 环 PID 参数实时下发 / 回读 / 保存
  - 三轴“内环调试”模式（关闭外环，直接给角速度目标）
  - 键盘方向键控制
  - Xbox 手柄控制（可选，需要 pygame）：左杆上下=增量油门(上推加/下拉减/回中保持)、
    左杆左右=偏航，右杆上下=俯仰，右杆左右=横滚，A=全部归零，B=油门归零
  - 调试日志面板：连接过程、收发统计、帧解析异常、无数据看门狗（连接不上时看这里，可导出到 gcs_log.txt）

协议（与飞控 Hardware/Comm.c 一致）：
  发送（上位机 -> 飞控，命令 0x01，4 × float32）：pitch_set, roll_set, yaw_set, throttle
    帧头 0xAA 0x55 + 命令 + 16 字节 + 1 字节校验 + 帧尾 0x55 0xAA = 共 22 字节
  接收（飞控 -> 上位机，命令 0x02，14 × float32）：
    pitch_set, pitch_angle, roll_set, roll_angle, yaw_set, yaw_angle, throttle,
    left_servo, right_servo, left_motor, right_motor, pitch_out, roll_out, reserved
    帧头 0xAA 0x55 + 命令 + 56 字节 + 1 字节校验 + 帧尾 0x55 0xAA = 共 62 字节
  其中每个 float32 均为小端序，校验 = (命令 + 负载所有字节) 之和 & 0xFF。

依赖：pip install PyQt5 pyserial
     可选（Xbox 手柄控制）：pip install pygame
"""

import struct
import sys
import threading
import time
from collections import deque
from datetime import datetime
from typing import Optional


def _require(mod_name: str, pip_name: str):
    """启动前依赖自检：缺失时打印"当前解释器"对应的安装命令并退出。

    注意：必须用 python -m pip 安装，才能装进"正在运行脚本的这个解释器"，
         否则很容易出现"装到了另一个 Python"的情况（ModuleNotFoundError）。
    """
    try:
        __import__(mod_name)
    except Exception:
        print("缺少依赖：%s" % pip_name)
        print("当前解释器：%s" % sys.executable)
        print("请复制下面这行到终端执行（用同一个解释器安装）：")
        print('  "%s" -m pip install %s PyQt5 pyserial pygame' % (sys.executable, pip_name))
        sys.exit(1)


_require("serial", "pyserial")     # 串口
_require("PyQt5", "PyQt5")         # 图形界面

import serial
from serial.tools import list_ports

# Xbox 手柄（可选功能，需要 pip install pygame）
try:
    import pygame
    HAS_PYGAME = True
except Exception:
    pygame = None
    HAS_PYGAME = False

from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QPainter, QColor, QPen
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QLineEdit,
    QSlider, QGridLayout, QHBoxLayout, QVBoxLayout, QGroupBox, QMessageBox,
    QCheckBox, QScrollArea, QComboBox, QPlainTextEdit,
)

# 调试日志级别：verbose=True 的属于逐帧细节，可在界面上关闭
LOG_INFO = False
LOG_VERBOSE = True

# 手柄"增量式油门"的积分速率：左摇杆推满时，每秒变化多少个百分点。
# 100 表示满杆时每个 20ms tick 增加 2.0，约 1 秒从 0% 拉到 100%；
# 轻推按摇杆偏转量成比例变慢。
GAMEPAD_THROTTLE_RATE = 100.0

# 手柄姿态通道（俯仰/横滚/偏航）的杆量量化档位（度）：
# 推杆时目标角只会落在 0、±2、±4…的整档上（阶梯响应），便于调参时观察阶跃；
# 设为 0 表示不量化（模拟量直映射）。仅作用于手柄，不影响手动滑块/步进按钮。
GAMEPAD_ANGLE_STEP = 2.0

# ===== 控制角量程（单位：度）=====
# 俯仰、横滚和偏航三个角度最大均为 ±30°。
PITCH_CMD_MAX = 30.0
ROLL_CMD_MAX = 30.0

# 偏航摇杆量程映射：满杆 -> ±YAW_CMD_MAX_OFFSET 度航向偏移。
# 飞控里的 yaw_set 不是"差动幅度"，而是【相对开机基准航向的偏移角】：PID.c 里
#   PID_YawSet = Wrap180(PID_YawBase + yaw_set)，外环 Kp=2、内环 Kp=4、
#   舵机差动增益 0.12 -> 差动角 ≈ 0.12×4×2×偏移角 = 0.96×偏移角。
# 因此满杆 ±30° 对应约 ±29° 舵面差动，整个摇杆行程保持线性。
# 想改变偏航权限只改这一个数；飞控端 PID.c 也会做同样的 ±30° 硬限幅。
YAW_CMD_MAX_OFFSET = 30.0

# "仅变化时发送"模式下，长时间没有变化时补发心跳的间隔（秒）。
# 取 2 秒：上行控制帧在 LoRa 上偶发整窗丢失时（界面上行丢帧不可见！），
#          最多 2 秒后心跳就把真实值补上，避免飞控目标值卡死在旧指令上。
# 注意：这个值必须【小于】飞控的失控保护时间（PID.c 里的 PID_FAILSAFE_MS），
#       否则飞控会在两次心跳之间误判"指令丢失"而把油门归零。
#       当前飞控 PID_FAILSAFE_MS = 40000ms(40秒)，2 秒心跳留了 20 倍余量，
#       即使连丢几帧心跳也远不会触发失控保护。
SEND_HEARTBEAT_S = 2.0

# 手柄模式下"立即直发"的最小间隔（秒）：通道值变化且距上次发送超过该间隔时，
# 在手柄tick里直接发一帧，不再等 send_timer 的节拍。
# 目的：压缩"手柄tick(20ms) + 发送tick(最多100ms)"两级等待——
#       实测台架：10Hz档阶跃延迟从均值~125ms降到≤~70ms，带宽占用不变。
# 注意：该值必须小于飞控失控保护时间（同 SEND_HEARTBEAT_S 的约束）。
GAMEPAD_SEND_MIN_INTERVAL = 0.05

# PID 请求超时与重试：飞控回包是 150 字节，链路偶发丢帧时自动重试，
# 不再让界面一直停在"等待飞控确认/正在读取"。
PID_ACK_TIMEOUT_S = 1.0
PID_RETRY_MAX = 2

# ===== Xbox 手柄映射（Mode 2 风格，与 xbox_controller.py 的轴定义一致）=====
#   左摇杆 上下 -> 油门 Throttle  0~100%（上=最大）
#   左摇杆 左右 -> 偏航 Yaw      满杆 = ±YAW_CMD_MAX_OFFSET(30°) 航向偏移
#   右摇杆 上下 -> 俯仰 Pitch     -30~30°（上=抬头）
#   右摇杆 左右 -> 横滚 Roll      -30~30°
#   按钮 A      -> 全部归零
#   按钮 B      -> 油门归零
GAMEPAD_BUTTONS = ["a", "b", "x", "y", "lb", "rb", "back", "start", "guide", "ls", "rs"]

# ===== 帧协议常量 =====
FRAME_HEAD = b"\xAA\x55"
FRAME_TAIL = b"\x55\xAA"

# 命令类型（与飞控 Comm.c 一致）
CMD_CONTROL = 0x01   # 控制帧（4 float32）
CMD_STATUS = 0x02    # 状态帧（14 float32）
CMD_PID_SET = 0x03   # PID 参数下发（36 float32）
CMD_PID_GET = 0x04   # PID 参数回读（36 float32）
CMD_PID_REQ = 0x05   # PID 参数读取请求（0 负载）
CMD_INNER_DEBUG = 0x06  # 内环调试模式（3 字节标志：pitch/roll/yaw 各 1 字节，1=关闭外环）
CMD_DIRECT_DEBUG = 0x07  # 地面直控模式（1 字节标志：1=绕过PID，地面调试用）

# 状态帧负载长度（字节）：14 × float32
STATUS_PAYLOAD_LEN = 14 * 4

# PID 环顺序（与飞控 PID.h 的环编号一致）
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


def classify_frame(data: bytes):
    """尝试解析缓冲区开头的一帧，返回 (result, cmd, payload)。

    result 取值：
      'ok'        解析成功，payload 为负载字节
      'need_more' 数据不足，等更多字节
      'resync'    开头不是帧头，需要重新对齐
      'bad_cmd'   命令字不在支持列表
      'bad_tail'  帧尾不对
      'bad_chk'   校验和不对
    说明：帧尾/校验按本帧自身的长度判断，出错时调用方应丢弃 1 字节重新同步，
          避免一帧损坏后把后面所有正常帧都堵死。
    """
    if len(data) < 4:
        return ("need_more", None, None)
    if data[0:2] != FRAME_HEAD:
        return ("resync", None, None)
    cmd = data[2]
    if cmd == CMD_STATUS:
        payload_len = STATUS_PAYLOAD_LEN
    elif cmd == CMD_PID_GET:
        payload_len = PID_PARAM_COUNT * 4
    else:
        return ("bad_cmd", cmd, None)
    frame_len = 2 + 1 + payload_len + 1 + 2
    if len(data) < frame_len:
        return ("need_more", cmd, None)
    if data[frame_len - 2:frame_len] != FRAME_TAIL:
        return ("bad_tail", cmd, None)
    payload = data[3:3 + payload_len]
    if data[3 + payload_len] != checksum8(bytes([cmd]) + payload):
        return ("bad_chk", cmd, None)
    return ("ok", cmd, payload)


def parse_frame(data: bytes):
    """兼容旧接口：解析成功返回 (cmd, payload_bytes)，否则返回 None"""
    result, cmd, payload = classify_frame(data)
    if result == "ok":
        return cmd, payload
    return None


def unpack_pid_params(payload: bytes) -> dict:
    """将 float 负载解析为 {环名: {kp, ki, kd, err_low, err_high, integral_limit}}"""
    vals = struct.unpack(f"<{PID_PARAM_COUNT}f", payload)
    result = {}
    for i, ring in enumerate(PID_RING_ORDER):
        base = i * PID_FIELD_COUNT
        result[ring] = {field: vals[base + j] for j, field in enumerate(PID_FIELD_ORDER)}
    return result


def probe_port(dev: str, baud: int = 115200, seconds: float = 1.5):
    """试探一个串口是不是飞控：打开后监听一段时间，看有没有出现状态帧帧头。
    返回 (是否飞控端口, 描述文本)"""
    try:
        s = serial.Serial(dev, baud, timeout=0.1)
    except Exception as e:
        return False, f"打不开（{type(e).__name__}）"
    try:
        s.reset_input_buffer()
        buf = bytearray()
        t0 = time.time()
        while time.time() - t0 < seconds:
            data = s.read(256)
            if data:
                buf.extend(data)
                # 飞控状态帧以 AA 55 02 开头
                if buf.find(b"\xAA\x55\x02") >= 0:
                    return True, f"✅ 发现飞控状态帧（已收 {len(buf)} 字节）"
        if len(buf) > 0:
            return False, f"有数据但不是飞控帧（{len(buf)} 字节）"
        return False, "无任何数据"
    except Exception as e:
        return False, f"读取异常（{type(e).__name__}）"
    finally:
        try:
            s.close()
        except Exception:
            pass


class SerialClient(QObject):
    """串口客户端，后台线程收发，信号转发到 UI 线程"""

    status_changed = pyqtSignal(str)
    data_received = pyqtSignal(tuple)      # 状态帧 14 float
    pid_received = pyqtSignal(dict)        # PID 参数 {环名: {字段: 值}}
    connected_changed = pyqtSignal(bool)
    log_message = pyqtSignal(str, bool)    # (日志文本, 是否为逐帧细节)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.ser: Optional[serial.Serial] = None
        self._running = False
        self._recv_thread: Optional[threading.Thread] = None
        self._send_lock = threading.Lock()
        self._rx_buf = bytearray()
        self._reset_counters()

    def _reset_counters(self):
        """清空收发统计"""
        self.rx_bytes = 0            # 累计收到的原始字节
        self.rx_frames = 0           # 成功解析的有效帧
        self.rx_bad_chk = 0          # 校验和错误
        self.rx_bad_tail = 0         # 帧尾错误
        self.rx_bad_cmd = 0          # 未知命令
        self.rx_resync = 0           # 重新对齐帧头次数
        self.tx_frames = 0           # 累计发送帧数
        self.last_frame_ts = 0.0     # 最近一次收到有效帧的时间戳
        self.open_ts = time.time()   # 串口打开时刻

        # 帧头间距诊断：相邻两次"识别到帧头"之间消费了多少字节，
        # 正常应等于帧长(62)；若统计出别的数字，就说明实际帧长/数据流不对
        self._consumed = 0           # 已从缓冲消费掉的字节数
        self._last_head_off = None   # 上一次识别到帧头时的消费位置
        self.spacing = {}            # {间距字节数: 出现次数}
        self._raw_preview = bytearray()  # 连接后最先收到的原始字节
        self._raw_preview_done = False

    def _log(self, msg: str, verbose: bool = LOG_INFO):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log_message.emit(f"[{ts}] {msg}", verbose)

    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def connect(self, port: str, baud: int):
        self.disconnect()
        self._log(f"尝试打开串口 {port} @ {baud} ...")
        try:
            s = serial.Serial(
                port=port,
                baudrate=int(baud),
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.05,
                write_timeout=1.0,
            )
            self._finish_open(s, f"已连接: {port} @ {baud}",
                              f"串口打开成功：{port} @ {baud}，等待飞控数据...")
        except Exception as e:
            self._open_fail(e, "串口")

    def connect_tcp(self, host: str, port: int):
        """通过ESP32 WiFi桥连接飞控：PC --TCP--> ESP32 --UART2(GPIO16/17)--> 飞控。

        用 pyserial 的 socket:// 句柄：read/write/is_open 接口与串口完全一致，
        解析、发送、看门狗等其余逻辑零改动。
        """
        self.disconnect()
        self._log(f"尝试连接网络桥 {host}:{port} ...")
        try:
            s = serial.serial_for_url("socket://%s:%d" % (host, int(port)),
                                      timeout=0.05, write_timeout=1.0)
            self._finish_open(s, f"已连接网络桥: {host}:{port}",
                              f"网络桥连接成功：{host}:{port}，等待飞控数据...")
        except Exception as e:
            self._open_fail(e, "网络桥")

    def _finish_open(self, s, status_msg: str, log_msg: str):
        try:
            s.reset_input_buffer()
        except Exception:
            pass                      # socket:// 等句柄可能不支持清缓冲，忽略
        try:
            s.reset_output_buffer()
        except Exception:
            pass
        self.ser = s
        self._running = True
        self._rx_buf = bytearray()
        self._reset_counters()
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._recv_thread.start()
        self.connected_changed.emit(True)
        self.status_changed.emit(status_msg)
        self._log(log_msg)

    def _open_fail(self, e: Exception, kind: str):
        self.ser = None
        self.connected_changed.emit(False)
        self.status_changed.emit(f"连接失败: {e}")
        self._log(f"连接失败：{type(e).__name__}: {e}")
        if kind == "串口":
            self._log("排查建议：① 串口是否被其他程序(串口助手/另开的本程序)占用；"
                      "② 是否选错 COM 口；③ USB 转串口驱动是否安装")
        else:
            self._log("排查建议：① ESP32 是否已上电并连上WiFi（上电时看它的调试打印IP）；"
                      "② IP:端口 是否填对（默认端口 8888）；"
                      "③ 电脑与 ESP32 是否在同一 WiFi/网段")

    def _recv_loop(self):
        while self._running and self.ser:
            try:
                n = self.ser.in_waiting
                data = self.ser.read(n if n > 0 else 1)
                if not data:
                    continue
                self.rx_bytes += len(data)
                self._rx_buf.extend(data)

                # 连接后第一段原始字节打印成HEX，便于和串口助手逐字节对比
                if not self._raw_preview_done:
                    self._raw_preview.extend(data)
                    if len(self._raw_preview) >= 96:
                        preview = bytes(self._raw_preview[:96])
                        self._log("原始数据(前96字节): " + " ".join(f"{b:02X}" for b in preview),
                                  LOG_VERBOSE)
                        self._raw_preview_done = True

                while True:
                    # 记录相邻两次识别到帧头的间距（正常应等于帧长62）
                    if self._rx_buf[:2] == FRAME_HEAD:
                        if self._last_head_off is not None:
                            d = self._consumed - self._last_head_off
                            if 3 <= d <= 1024:
                                self.spacing[d] = self.spacing.get(d, 0) + 1
                        self._last_head_off = self._consumed

                    result, cmd, payload = classify_frame(bytes(self._rx_buf))

                    if result == "ok":
                        frame_len = 2 + 1 + len(payload) + 1 + 2
                        del self._rx_buf[:frame_len]
                        self._consumed += frame_len
                        self.rx_frames += 1
                        self.last_frame_ts = time.time()
                        if cmd == CMD_STATUS:
                            self.data_received.emit(struct.unpack("<14f", payload))
                        elif cmd == CMD_PID_GET:
                            self.pid_received.emit(unpack_pid_params(payload))
                        continue

                    if result == "need_more":
                        break

                    if result == "resync":
                        # 开头不是帧头：找到下一个帧头位置，丢掉前面的杂数据
                        idx = self._rx_buf.find(FRAME_HEAD)
                        self.rx_resync += 1
                        if idx < 0:
                            dropped = len(self._rx_buf)
                            self._rx_buf.clear()
                            self._consumed += dropped
                            self._log(f"未找到帧头，清空 {dropped} 字节杂数据", LOG_VERBOSE)
                        else:
                            del self._rx_buf[:idx]
                            self._consumed += idx
                            self._log(f"帧头对齐：丢弃 {idx} 字节杂数据", LOG_VERBOSE)
                        break

                    # bad_cmd / bad_tail / bad_chk：丢弃 1 字节重新同步，避免卡死
                    if result == "bad_cmd":
                        self.rx_bad_cmd += 1
                        self._log(f"收到未知命令 0x{cmd:02X}，丢弃 1 字节重新同步", LOG_VERBOSE)
                    elif result == "bad_tail":
                        self.rx_bad_tail += 1
                        # 按当前命令的实际帧长取帧尾，不能写死状态帧的 [60]/[61]
                        payload_len = (STATUS_PAYLOAD_LEN if cmd == CMD_STATUS
                                       else PID_PARAM_COUNT * 4)
                        frame_len = 2 + 1 + payload_len + 1 + 2
                        tail = self._rx_buf[frame_len - 2:frame_len]
                        self._log(f"帧尾错误（命令0x{cmd:02X}，期望55 AA，实到 "
                                  f"{tail[0]:02X} {tail[1]:02X}），丢弃 1 字节",
                                  LOG_VERBOSE)
                    else:
                        self.rx_bad_chk += 1
                        self._log("校验和错误，丢弃 1 字节重新同步", LOG_VERBOSE)
                    del self._rx_buf[:1]
                    self._consumed += 1
            except Exception as e:
                self._log(f"串口读取异常：{type(e).__name__}: {e}")
                break
        # 断开
        if self._running:
            self.disconnect()

    def send_4f(self, v0: float, v1: float, v2: float, v3: float):
        if not self.is_open():
            return
        try:
            frame = build_control_frame(v0, v1, v2, v3)
            with self._send_lock:
                self.ser.write(frame)
            self.tx_frames += 1          # 控制帧50Hz，不写日志以免刷屏
        except Exception as e:
            self.status_changed.emit(f"发送失败: {e}")
            self._log(f"发送失败：{type(e).__name__}: {e}")
            self.disconnect()

    def send_pid_params(self, params: list):
        """发送 36 个 PID 参数"""
        if not self.is_open():
            self._log("下发 PID 失败：串口未连接")
            return
        try:
            frame = build_pid_set_frame(params)
            with self._send_lock:
                self.ser.write(frame)
            self.tx_frames += 1
            self._log(f"已发送 PID 参数帧（命令0x{CMD_PID_SET:02X}，{len(frame)} 字节）")
        except Exception as e:
            self.status_changed.emit(f"PID 发送失败: {e}")
            self._log(f"PID 发送失败：{type(e).__name__}: {e}")

    def request_pid_params(self):
        """请求飞控回读当前 PID 参数"""
        if not self.is_open():
            self._log("读取 PID 失败：串口未连接")
            return
        try:
            with self._send_lock:
                self.ser.write(build_frame(CMD_PID_REQ, b""))
            self.tx_frames += 1
            self._log("已发送 PID 读取请求（命令0x05）")
        except Exception as e:
            self.status_changed.emit(f"PID 请求失败: {e}")
            self._log(f"PID 请求失败：{type(e).__name__}: {e}")

    def send_inner_debug(self, pitch: bool, roll: bool, yaw: bool):
        """发送三轴内环调试标志（每轴独立：True=关闭外环，内环直驱）"""
        if not self.is_open():
            return
        try:
            flags = bytes([
                1 if pitch else 0,
                1 if roll else 0,
                1 if yaw else 0,
            ])
            with self._send_lock:
                self.ser.write(build_frame(CMD_INNER_DEBUG, flags))
            self._log(f"已发送内环调试标志 pitch={int(pitch)} roll={int(roll)} yaw={int(yaw)}")
        except Exception as e:
            self.status_changed.emit(f"内环模式发送失败: {e}")
            self._log(f"内环调试发送失败：{type(e).__name__}: {e}")

    def send_direct_debug(self, enabled: bool):
        """发送地面直控标志（1=绕过PID，直接把角度指令映射为舵机偏转）"""
        if not self.is_open():
            return
        try:
            with self._send_lock:
                self.ser.write(build_frame(CMD_DIRECT_DEBUG, b"\x01" if enabled else b"\x00"))
            self.tx_frames += 1
            self._log(f"已发送地面直控标志 enabled={int(enabled)}")
        except Exception as e:
            self.status_changed.emit(f"地面直控发送失败: {e}")
            self._log(f"地面直控发送失败：{type(e).__name__}: {e}")

    def disconnect(self):
        was_open = self._running or self.ser is not None
        self._running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        if was_open:
            self.connected_changed.emit(False)
            self.status_changed.emit("已断开")
            self._log(f"已断开连接（本次共收 {self.rx_bytes} 字节 / {self.rx_frames} 有效帧）")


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

        # 滑块：初始位置与初始值0对应
        #   油门(0~100) -> 滑块在最左端；俯仰/横滚/偏航 -> 滑块在中位
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 1000)
        _ratio = (0.0 - min_v) / (max_v - min_v) if max_v > min_v else 0.0
        self.slider.setValue(int(_ratio * 1000))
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


class GamepadReader:
    """Xbox 手柄读取（基于 pygame）。

    设计：不在子线程里操作 pygame，而是由 UI 线程的定时器周期性调用 open()/poll()，
    这样与 Qt 事件循环不会互相干扰，也不会有线程安全隐患。
    逻辑与 xbox_controller.py 保持一致（同样的轴顺序、死区处理、扳机兼容）。
    """

    def __init__(self, deadzone=0.15, stick_index=0):
        self.deadzone = deadzone
        self.stick_index = stick_index
        self.js = None
        self.connected = False
        self.name = ""
        self.error = ""
        self.state = {}
        self._axis_f = {}          # 各轴滤波状态 {"hist":[],"out":x,"hold":b}
        self.glitch_drops = 0      # 累计拦截的轴毛刺次数（UI日志里上报）
        self.suppress_until = 0.0  # (重)连接后此时刻前强制输出中性值（防枚举毛刺）

    # ---------- 打开 / 关闭 ----------
    def open(self) -> bool:
        if self.js is not None:
            return True
        if not HAS_PYGAME:
            self.error = "未安装 pygame（请先 pip install pygame）"
            return False
        try:
            if not pygame.get_init():
                pygame.init()
            pygame.joystick.init()
            if pygame.joystick.get_count() <= self.stick_index:
                self.error = "未检测到手柄"
                return False
            self.js = pygame.joystick.Joystick(self.stick_index)
            self.js.init()
            self._axis_f = {}      # 重新连接后清空滤波状态，避免旧样本参与
            # (重)连接后的枚举期里 SDL 常报满幅轴值垃圾，0.3秒内一律输出中性值
            self.suppress_until = time.time() + 0.3
            self.connected = True
            self.name = self.js.get_name()
            self.error = ""
            return True
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"
            self.js = None
            self.connected = False
            return False

    def close(self):
        try:
            if self.js is not None:
                self.js.quit()
        except Exception:
            pass
        self.js = None
        self.connected = False
        if HAS_PYGAME:
            try:
                pygame.joystick.quit()
            except Exception:
                pass

    # ---------- 读取 ----------
    @staticmethod
    def _dz(v, deadzone):
        """死区处理，并把剩余区间重新映射到 0~1，避免跨死区跳变"""
        if abs(v) < deadzone:
            return 0.0
        if v > 0:
            return (v - deadzone) / (1.0 - deadzone)
        return (v + deadzone) / (1.0 - deadzone)

    def _smooth(self, key, raw):
        """轴值鲁棒滤波（防手柄毛刺被映射成 ±30° 指令打出去）：

        1) 三选中值：滤掉孤立 1~2 帧的轴毛刺，真实打杆只多 1 帧(20ms)延迟；
        2) 端位闸门：中值从平静(|输出|<0.3)直接跳到端位(|值|≥0.95)判定为毛刺
           ——USB重枚举/无线瞬断时 SDL 会连续多帧报满幅轴值，死区挡不住。
           保持态先冻结4帧、再以 0.05/帧 限速跟随：真实满杆约 0.5s 仍能到满幅，
           而常见 100~200ms 的重枚举毛刺峰值被压到 ~9° 以内；
        3) 计数：原始读数满幅(|raw|≥0.9)而中值平静 => 记一次毛刺（日志上报）。
        """
        st = self._axis_f.setdefault(key, {"hist": [], "out": 0.0, "hold": False, "n": 0})
        hist = st["hist"]
        hist.append(raw)
        if len(hist) > 3:
            del hist[0]
        med = raw if len(hist) < 3 else sorted(hist)[1]
        prev_out = st["out"]
        if abs(raw) >= 0.9 and abs(med) < 0.3:
            self.glitch_drops += 1          # 孤立满幅毛刺（中值已滤掉，这里计数）
        if st["hold"]:
            st["n"] += 1
            if abs(med) >= 0.9:             # 仍钉在端位：先冻结4帧，再限速缓慢跟随
                step = 0.0 if st["n"] <= 4 else 0.05
                if med > prev_out:
                    out = min(med, prev_out + step)
                else:
                    out = max(med, prev_out - step)
            else:                           # 读数离开端位：恢复正常跟随
                st["hold"] = False
                out = med
        elif abs(med) >= 0.95 and abs(prev_out) < 0.3:
            st["hold"] = True               # 平静中直跳端位 => 判定为毛刺
            st["n"] = 0
            out = prev_out                  # 本帧冻结在平静值
        else:
            out = med
        st["out"] = out
        return out

    def poll(self):
        """刷新并返回一帧状态 dict；断开或异常返回 None"""
        if self.js is None or not HAS_PYGAME:
            return None
        try:
            pygame.event.pump()
            if not self.js.get_init():
                self.connected = False
                self.js = None
                return None

            if time.time() < self.suppress_until:
                # (重)连接后的枚举期：轴值/按键都可能是满幅垃圾，强制输出中性值
                st = {"left_x": 0.0, "left_y": 0.0, "right_x": 0.0,
                      "right_y": 0.0, "lt": 0.0, "rt": 0.0}
                for name in GAMEPAD_BUTTONS:
                    st[name] = False
                return st

            dz = self.deadzone
            n = self.js.get_numaxes()
            left_x = self._smooth("lx", self.js.get_axis(0))
            left_y = -self._smooth("ly", self.js.get_axis(1))  # Y轴向上为负，取反后上=+1
            if n >= 6:
                right_x = self._smooth("rx", self.js.get_axis(2))
                right_y = -self._smooth("ry", self.js.get_axis(3))
                lt = max(0.0, min(1.0, (self.js.get_axis(4) + 1.0) / 2.0))
                rt = max(0.0, min(1.0, (self.js.get_axis(5) + 1.0) / 2.0))
            elif n >= 3:
                right_x = self._smooth("rx", self.js.get_axis(3)) if n >= 4 else 0.0
                right_y = -self._smooth("ry", self.js.get_axis(4)) if n >= 5 else 0.0
                z = self.js.get_axis(2)
                lt, rt = max(0.0, z), max(0.0, -z)
            else:
                right_x = right_y = lt = rt = 0.0

            st = {
                "left_x": self._dz(left_x, dz),
                "left_y": self._dz(left_y, dz),
                "right_x": self._dz(right_x, dz),
                "right_y": self._dz(right_y, dz),
                "lt": lt, "rt": rt,
            }
            nb = self.js.get_numbuttons()
            for i, name in enumerate(GAMEPAD_BUTTONS):
                st[name] = bool(i < nb and self.js.get_button(i))
            self.state = st
            return st
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"
            self.connected = False
            try:
                if self.js is not None:
                    self.js.quit()
            except Exception:
                pass
            self.js = None
            return None


class MainWindow(QMainWindow):

    autodetect_done = pyqtSignal(str)        # 自动查找结束：找到的端口名（空串=没找到）
    worker_log = pyqtSignal(str, bool)       # 子线程 -> UI 线程的日志（跨线程必须走信号）

    def __init__(self):
        super().__init__()
        self.setWindowTitle("无人机地面站（串口）")
        self.resize(1360, 800)

        self.client = SerialClient()
        self.client.status_changed.connect(self._on_status)
        self.client.data_received.connect(self._on_data)
        self.client.pid_received.connect(self._on_pid)
        self.client.connected_changed.connect(self._on_connected)
        self.client.log_message.connect(self._on_log)
        self.autodetect_done.connect(self._on_autodetect_done)
        self.worker_log.connect(self._on_log)

        # 接收到的实际值
        self.actual = {
            "pitch_set": 0.0, "pitch_angle": 0.0,
            "roll_set": 0.0, "roll_angle": 0.0,
            "yaw_set": 0.0, "yaw_angle": 0.0,
            "throttle": 0.0,
        }

        # PID 请求状态机：None / "set" / "get"，带超时和重试
        self._pid_pending = None
        self._pid_pending_since = 0.0
        self._pid_retry = 0
        self._pid_retry_params = None

        # 诊断看门狗状态
        self._last_nodata_warn = 0.0
        self._last_rx_frames = 0
        self._last_rx_bytes = 0

        # 控制帧去重状态（"仅变化时发送"模式用）
        self._last_sent_values = None
        self._last_send_time = 0.0

        # Xbox 手柄
        self.gamepad_enabled = False
        self.gamepad = GamepadReader()
        self._gpad_prev = {}
        self._last_gpad_warn = 0.0
        self._gpad_glitch_reported = 0   # 已上报的毛刺拦截数（只在增加时写日志）
        self._gpad_manual_hold = False   # 手动保持：用户改过面板后暂停手柄覆盖，直到摇杆离开中位
        self._throttle = 0.0        # 手柄增量式油门的当前值（%）
        self._gpad_last_ts = 0.0    # 上次手柄轮询时刻（用于算积分步长dt）

        self._build_ui()
        self._refresh_ports()

        # 定时发送（频率由顶部"发送频率"下拉框决定，默认10Hz）
        self.send_timer = QTimer(self)
        self.send_timer.timeout.connect(self._send_tick)
        self.send_timer.start(int(self.rate_combo.currentData() or 100))

        # 通讯诊断定时器（每 1s 刷新统计并检查是否收不到数据）
        self.diag_timer = QTimer(self)
        self.diag_timer.timeout.connect(self._diag_tick)
        self.diag_timer.start(1000)

        # PID 回包超时检查（100ms 粒度，避免按钮点了没反应）
        self.pid_timer = QTimer(self)
        self.pid_timer.timeout.connect(self._check_pid_timeout)
        self.pid_timer.start(100)

        # 手柄轮询定时器（20ms，仅在勾选"启用手柄控制"时实际工作）
        self.gpad_timer = QTimer(self)
        self.gpad_timer.timeout.connect(self._gamepad_tick)
        self.gpad_timer.start(20)

        self._on_log("上位机启动。请选择串口 -> 点击“连接”，日志会显示后续过程", LOG_INFO)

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

        # 顶部：连接设置（链路类型 + 串口 + 波特率）
        conn_box = QHBoxLayout()
        conn_box.addWidget(QLabel("链路:"))
        self.link_combo = QComboBox()
        self.link_combo.addItems(["串口", "网络TCP(ESP32桥)"])
        self.link_combo.currentIndexChanged.connect(self._on_link_mode_changed)
        self.link_combo.setToolTip("串口：USB转TTL直连飞控。\n"
                                   "网络TCP：PC --WiFi/TCP--> ESP32桥 --UART--> 飞控")
        conn_box.addWidget(self.link_combo)
        self.tcp_edit = QLineEdit("192.168.4.1:8888")
        self.tcp_edit.setMaximumWidth(160)
        self.tcp_edit.setToolTip("ESP32桥的 IP:端口。\n"
                                 "ESP32上电后调试串口会打印它的IP；\n"
                                 "若没连上WiFi会自开热点 FC-BRIDGE(密码12345678)，\n"
                                 "电脑连该热点后填 192.168.4.1:8888")
        self.tcp_edit.setVisible(False)
        conn_box.addWidget(self.tcp_edit)
        conn_box.addWidget(QLabel("串口:"))
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(220)
        conn_box.addWidget(self.port_combo)
        self.refresh_btn = QPushButton("刷新")
        self.refresh_btn.clicked.connect(self._refresh_ports)
        conn_box.addWidget(self.refresh_btn)
        self.autodetect_btn = QPushButton("自动查找飞控")
        self.autodetect_btn.setToolTip("逐个串口试探，自动找出飞控接在哪个口")
        self.autodetect_btn.clicked.connect(self._on_autodetect)
        conn_box.addWidget(self.autodetect_btn)
        conn_box.addWidget(QLabel("波特率:"))
        self.baud_combo = QComboBox()
        for b in ("115200", "57600", "230400", "460800", "921600"):
            self.baud_combo.addItem(b)
        self.baud_combo.setCurrentText("115200")
        conn_box.addWidget(self.baud_combo)
        conn_box.addWidget(QLabel("发送频率:"))
        self.rate_combo = QComboBox()
        for label, ms in (("50Hz(20ms)", 20), ("20Hz(50ms)", 50), ("10Hz(100ms)", 100),
                          ("5Hz(200ms)", 200), ("2Hz(500ms)", 500)):
            self.rate_combo.addItem(label, ms)
        self.rate_combo.setCurrentIndex(2)          # 默认 10Hz
        self.rate_combo.setToolTip("控制帧的发送/检查频率。\n"
                                   "勾选'仅变化时发送'时，它是'检查变化的频率'（也是最大发送频率）；\n"
                                   "取消勾选时，它是'持续发送的频率'。\n"
                                   "LoRa 等无线链路务必降到 10Hz 及以下，否则会灌爆模块缓冲导致丢字节")
        self.rate_combo.currentIndexChanged.connect(self._on_rate_changed)
        conn_box.addWidget(self.rate_combo)
        self.connect_btn = QPushButton("连接")
        self.connect_btn.clicked.connect(self._on_connect)
        conn_box.addWidget(self.connect_btn)
        self.disconnect_btn = QPushButton("断开")
        self.disconnect_btn.clicked.connect(lambda: self.client.disconnect())
        self.disconnect_btn.setEnabled(False)
        conn_box.addWidget(self.disconnect_btn)
        self.pause_send_chk = QCheckBox("停止发送(只接收)")
        self.pause_send_chk.setToolTip(
            "勾选后上位机不再发任何控制帧，只收数据。\n"
            "用途：如果勾选后飞控的帧马上就能正常解析，说明是上位机的发送在干扰接收（接线/回灌问题）")
        conn_box.addWidget(self.pause_send_chk)
        self.change_only_chk = QCheckBox("仅变化时发送")
        self.change_only_chk.setChecked(True)
        self.change_only_chk.setToolTip(
            "勾选后：只有通道值真的发生变化时才发控制帧，链路空闲时不占用带宽。\n"
            "长时间无变化时每 %.0f 秒补发一次心跳——" % SEND_HEARTBEAT_S +
            "这是必须的，否则飞控的失控保护会把油门归零。\n"
            "（心跳间隔必须小于飞控的 PID_FAILSAFE_MS，当前飞控是 40000ms）\n"
            "取消勾选：按顶部'发送频率'持续发送（原来的行为）。")
        conn_box.addWidget(self.change_only_chk)
        conn_box.addStretch(1)
        self.status_label = QLabel("未连接")
        self.status_label.setStyleSheet("color:#ff5c5c;")
        conn_box.addWidget(self.status_label)
        root.addLayout(conn_box)

        # 通讯统计（每秒刷新一次）
        self.stats_label = QLabel("通讯统计：未连接")
        self.stats_label.setStyleSheet("color:#888; font-size:11px;")
        root.addWidget(self.stats_label)

        # Xbox 手柄控制
        gp_row = QHBoxLayout()
        self.gpad_chk = QCheckBox("启用手柄控制 (Xbox)")
        self.gpad_chk.setToolTip(
            "左摇杆: 上下=油门(0~100%)、左右=偏航(满杆=±30°航向偏移)\n"
            "右摇杆: 上下=俯仰(±30°)、左右=横滚(±30°)\n"
            "按钮 A = 全部归零，按钮 B = 油门归零\n"
            "需要: pip install pygame")
        self.gpad_chk.stateChanged.connect(self._on_gpad_toggle)
        gp_row.addWidget(self.gpad_chk)
        self.gpad_reconnect_btn = QPushButton("重连手柄")
        self.gpad_reconnect_btn.clicked.connect(self._on_gpad_reconnect)
        gp_row.addWidget(self.gpad_reconnect_btn)
        self.gpad_status = QLabel("手柄未启用")
        self.gpad_status.setStyleSheet("color:#888; font-size:11px;")
        gp_row.addWidget(self.gpad_status)
        gp_row.addStretch(1)
        root.addLayout(gp_row)

        # 中部：通道控制 + 曲线
        middle = QHBoxLayout()

        # 左侧通道控制
        ctrl_box = QGridLayout()
        self.pitch_panel = ChannelPanel("俯仰 Pitch", -PITCH_CMD_MAX, PITCH_CMD_MAX, 0.5)
        self.roll_panel = ChannelPanel("横滚 Roll", -ROLL_CMD_MAX, ROLL_CMD_MAX, 0.5)
        # 偏航面板的单位是"相对基准航向的偏移角"，满杆 ±YAW_CMD_MAX_OFFSET，
        # 而不是 ±180 的绝对航向：这样差动输出在整个行程内都是线性的
        self.yaw_panel = ChannelPanel("偏航 Yaw",
                                      -YAW_CMD_MAX_OFFSET, YAW_CMD_MAX_OFFSET, 0.5)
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
            # 俯仰/横滚显示范围与面板一致；偏航固定为 ±180，因为曲线画的是
            # 飞控回传的【绝对航向】yaw_set / yaw_angle（飞控端已换算成
            # Wrap180(基准航向 + 偏移)），而面板上的 ±30 只是"偏移角"，
            # 两者单位不同，所以偏航曲线不能跟着面板改。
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

        # 地面直控：绕过PID，直接把角度指令映射为舵机偏转（仅地面调试）
        self.direct_debug_chk = QCheckBox("地面直控（绕过PID）")
        self.direct_debug_chk.setToolTip(
            "勾选后：不管油门多少，俯仰/偏航角度指令都直接变成舵机偏转，\n"
            "方便地面看舵机动作。飞行中必须取消勾选，否则失去姿态稳定。")
        self.direct_debug_chk.stateChanged.connect(self._on_direct_debug_changed)
        mode_row.addWidget(self.direct_debug_chk)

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

        # 调试日志面板
        root.addWidget(self._build_log_panel())

        # 底部：操作提示
        tip = QLabel("方向键：↑↓ 油门   ←→ 横滚   W/S 俯仰   A/D 偏航   Q 全部归零")
        tip.setStyleSheet("color:#888; font-size:11px;")
        root.addWidget(tip)

        self.setFocusPolicy(Qt.StrongFocus)

    def _build_output_panel(self):
        """构建实时输出监控面板：舵机/电机/俯仰横滚环输出值"""
        group = QGroupBox("实时输出监控")
        grid = QGridLayout(group)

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
        """构建 PID 参数设置面板（6 环 × 6 字段）"""
        group = QGroupBox("PID 参数（实时下发）")
        grid = QGridLayout(group)

        headers = ["环", "Kp", "Ki", "Kd", "积分下限", "积分上限", "积分限幅"]
        for c, h in enumerate(headers):
            lbl = QLabel(h)
            lbl.setStyleSheet("color:#4da6ff; font-weight:bold;")
            grid.addWidget(lbl, 0, c)

        self.pid_inputs = {}  # {环名: {字段: QLineEdit}}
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

    def _build_log_panel(self):
        """调试日志面板：显示连接过程、收发统计、解析异常"""
        group = QGroupBox("调试日志（连接不上飞控时看这里）")
        v = QVBoxLayout(group)

        row = QHBoxLayout()
        self.log_check = QCheckBox("显示逐帧细节（帧头对齐/校验错等）")
        self.log_check.setChecked(True)
        row.addWidget(self.log_check)
        self.log_clear_btn = QPushButton("清空日志")
        self.log_clear_btn.clicked.connect(lambda: self.log_view.clear())
        row.addWidget(self.log_clear_btn)
        self.log_save_btn = QPushButton("导出日志到 gcs_log.txt")
        self.log_save_btn.clicked.connect(self._on_save_log)
        row.addWidget(self.log_save_btn)
        row.addStretch(1)
        v.addLayout(row)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1000)      # 只保留最近 1000 行
        self.log_view.setMinimumHeight(150)
        self.log_view.setStyleSheet(
            "background-color:#1e1e1e; color:#b8e0b8; "
            "font-family:Consolas,monospace; font-size:11px;")
        v.addWidget(self.log_view)

        return group

    def _on_log(self, msg: str, verbose: bool = False):
        """接收后台线程日志：逐帧细节可按勾选过滤"""
        if verbose and not self.log_check.isChecked():
            return
        self.log_view.appendPlainText(msg)

    def _on_save_log(self):
        try:
            with open("gcs_log.txt", "w", encoding="utf-8") as f:
                f.write(self.log_view.toPlainText() + "\n")
            self.status_label.setText("日志已导出到 gcs_log.txt")
        except Exception as e:
            QMessageBox.warning(self, "错误", f"导出日志失败: {e}")

    def _diag_tick(self):
        """每秒刷新通讯统计，并在“连上了但收不到数据”时给出提示"""
        c = self.client
        if not c.is_open():
            self.stats_label.setText("通讯统计：未连接")
            return

        now = time.time()
        age = (now - c.last_frame_ts) if c.last_frame_ts else -1.0
        age_txt = f"{age:.1f}s" if age >= 0 else "从未"
        fps = c.rx_frames - self._last_rx_frames
        self._last_rx_frames = c.rx_frames
        bps = c.rx_bytes - self._last_rx_bytes
        self._last_rx_bytes = c.rx_bytes

        # 实测帧头间距（正常应只有 62；出现其它数字说明实际帧长/数据流不对）
        spacing_items = sorted(c.spacing.items(), key=lambda kv: -kv[1])[:3]
        spacing_txt = " ".join(f"{k}字节×{v}" for k, v in spacing_items) if spacing_items else "无"

        self.stats_label.setText(
            f"通讯统计：收 {c.rx_bytes} B（{bps} B/s）| 有效帧 {c.rx_frames}（{fps} 帧/s）| "
            f"校验错 {c.rx_bad_chk} | 帧尾错 {c.rx_bad_tail} | 未知命令 {c.rx_bad_cmd} | "
            f"重新同步 {c.rx_resync} | 发 {c.tx_frames} 帧 | 最近有效帧: {age_txt} 前 | "
            f"实测帧头间距: {spacing_txt}"
        )

        # 帧长不匹配的诊断提示
        if c.rx_resync > 30 and c.rx_frames == 0 and spacing_items:
            main_gap = spacing_items[0][0]
            if main_gap != 62 and now - self._last_nodata_warn > 5.0:
                self._last_nodata_warn = now
                self._on_log(
                    f"⚠ 实测相邻帧头间距主要落在 {main_gap} 字节，而预期是 62 字节——"
                    f"说明上位机收到的字节流与飞控发出的不一致（帧长差 {62 - main_gap} 字节）。"
                    f"请重点检查：① 串口模块/驱动(换回之前正常的CH340口试试)；"
                    f"② 是否两个程序同时占用该口；③ 波特率；④ 线材/接触", LOG_INFO)

        # 看门狗1：串口打开很久，但一个字节都没收到
        if c.rx_bytes == 0 and (now - c.open_ts) > 3.0:
            if now - self._last_nodata_warn > 10.0:
                self._last_nodata_warn = now
                self._on_log("⚠ 串口已打开 3 秒，但一个字节都没收到！"
                             "请检查：① 飞控是否上电并运行本固件；"
                             "② TX/RX 是否交叉（飞控 PA9->USB转串口RXD）；"
                             "③ 波特率是否为 115200；④ 是否选错 COM 口", LOG_INFO)

        # 看门狗2：收到过数据但长时间没有有效帧（协议对不上/帧被丢弃）
        elif c.last_frame_ts and age > 2.0:
            if now - self._last_nodata_warn > 2.0:
                self._last_nodata_warn = now
                self._on_log("⚠ 超过 2 秒没收到有效帧：已收到字节但解析不出帧，"
                             "可能是波特率不匹配、帧头/协议不一致或线路干扰", LOG_INFO)

    # ---------- Xbox 手柄 ----------
    def _on_gpad_toggle(self):
        self.gamepad_enabled = self.gpad_chk.isChecked()
        if self.gamepad_enabled:
            if not HAS_PYGAME:
                self._on_log("未安装 pygame，无法使用手柄：请先 pip install pygame", LOG_INFO)
                self.gpad_status.setText("缺少 pygame（pip install pygame）")
                self.gpad_chk.blockSignals(True)
                self.gpad_chk.setChecked(False)
                self.gpad_chk.blockSignals(False)
                self.gamepad_enabled = False
                return
            self._last_gpad_warn = 0.0          # 立即尝试连接
            self._throttle = 0.0                # 油门从0开始（安全）
            self._gpad_last_ts = 0.0
            self.throttle_panel.set_value(0.0)
            self._on_log("手柄控制已启用（油门从0开始：左摇杆上推加油、下拉减油、回中保持）", LOG_INFO)
        else:
            self.gamepad.close()
            self.gpad_status.setText("手柄未启用")
            self._on_log("手柄控制已停用", LOG_INFO)

    def _on_gpad_reconnect(self):
        self.gamepad.close()
        self._last_gpad_warn = 0.0
        self._on_log("正在重新连接手柄...", LOG_INFO)

    def _gamepad_tick(self):
        """20ms周期：读取手柄并映射到四个通道（仅在勾选"启用手柄控制"时工作）"""
        if not self.gamepad_enabled:
            return

        gp = self.gamepad
        if not gp.connected:
            if not gp.open():
                now = time.time()
                if now - self._last_gpad_warn > 3.0:
                    self._last_gpad_warn = now
                    self._on_log(f"手柄未连接：{gp.error}", LOG_INFO)
                    self.gpad_status.setText(f"手柄未连接（{gp.error}）")
                return
            self._on_log(f"手柄已连接：{gp.name}（0.3秒内忽略轴值，防连接枚举毛刺）", LOG_INFO)

        st = gp.poll()
        if st is None:
            self.gpad_status.setText(f"手柄断开（{gp.error}）")
            return

        # 毛刺拦截上报：滤波器拦到新的满幅轴毛刺时写一条日志
        # （用 getattr 防御：gp 若被替换成无该属性的实现，也不能让槽函数抛异常——
        #   PyQt5 从 C++ 回调里抛未捕获异常会直接 qFatal 退出整个程序）
        drops = getattr(gp, "glitch_drops", 0)
        if drops > self._gpad_glitch_reported:
            self._gpad_glitch_reported = drops
            self._on_log("⚠ 已拦截手柄轴毛刺 %d 次（疑似接收器/USB瞬断产生的±1.0满幅抖动）"
                         % drops, LOG_INFO)

        # 本次轮询的时间步长（用于油门增量积分）
        now = time.time()
        dt = (now - self._gpad_last_ts) if self._gpad_last_ts else 0.02
        self._gpad_last_ts = now
        dt = min(max(dt, 0.0), 0.2)         # 限幅，防止异常值导致突跳

        # 摇杆 -> 通道（Mode 2 映射）
        # 偏航：满杆映射成 ±YAW_CMD_MAX_OFFSET(30°) 的航向偏移（不是 ±180°）
        yaw = st["left_x"] * YAW_CMD_MAX_OFFSET
        pitch = st["right_y"] * PITCH_CMD_MAX
        roll = st["right_x"] * ROLL_CMD_MAX

        # 杆量量化：目标角按 GAMEPAD_ANGLE_STEP 一档跳变（阶梯响应）
        if GAMEPAD_ANGLE_STEP > 0:
            yaw = round(yaw / GAMEPAD_ANGLE_STEP) * GAMEPAD_ANGLE_STEP
            pitch = round(pitch / GAMEPAD_ANGLE_STEP) * GAMEPAD_ANGLE_STEP
            roll = round(roll / GAMEPAD_ANGLE_STEP) * GAMEPAD_ANGLE_STEP
            # 消除 -0.0 显示
            yaw, pitch, roll = (0.0 if abs(v) < 1e-9 else v for v in (yaw, pitch, roll))

        # 油门采用"增量式"：
        #   左摇杆上推 -> 按速率增加；下拉 -> 按速率减少；回中 -> 保持当前值不变（松手锁住）
        if st["left_y"] != 0.0:
            self._throttle += st["left_y"] * GAMEPAD_THROTTLE_RATE * dt
            self._throttle = max(0.0, min(100.0, self._throttle))   # 限幅到 0~100%

        # 静默更新面板：不触发额外发送，发送统一交给 send_timer 按设定频率节流。
        # 手动保持中且摇杆仍在回中位 -> 不覆盖俯仰/横滚/偏航，只刷新油门显示；
        # 任一姿态摇杆离开中位 -> 立即恢复手柄接管（"回中归零"语义不丢失）
        if self._gpad_manual_hold and pitch == 0.0 and roll == 0.0 and yaw == 0.0:
            panel_vals = ((self.throttle_panel, self._throttle),)
        else:
            self._gpad_manual_hold = False
            panel_vals = ((self.throttle_panel, self._throttle), (self.yaw_panel, yaw),
                          (self.pitch_panel, pitch), (self.roll_panel, roll))
        for panel, val in panel_vals:
            panel.blockSignals(True)
            panel.set_value(val)
            panel.blockSignals(False)

        # 立即直发：值变化且距上次发送超过最小间隔时，当场发一帧，
        # 不等 send_timer 的节拍（否则平均要多等半个发送周期）。
        if self.client.is_open() and not self.pause_send_chk.isChecked():
            now2 = time.time()
            if ((now2 - self._last_send_time) >= GAMEPAD_SEND_MIN_INTERVAL
                    and self._current_values() != self._last_sent_values):
                self._send_frame()

        hold_note = "   🔒手动保持(动摇杆接管)" if self._gpad_manual_hold else ""
        self.gpad_status.setText(
            f"手柄: {gp.name}   俯仰{pitch:+.1f}° 横滚{roll:+.1f}° "
            f"偏航{yaw:+.1f}° 油门{self._throttle:.0f}%")

        # 按钮（上升沿触发）
        if st.get("a") and not self._gpad_prev.get("a"):
            self._throttle = 0.0
            for p in (self.pitch_panel, self.roll_panel, self.yaw_panel, self.throttle_panel):
                p.set_value(0.0)
            self._on_log("手柄A键：全部归零", LOG_INFO)
        if st.get("b") and not self._gpad_prev.get("b"):
            self._throttle = 0.0
            self.throttle_panel.set_value(0.0)
            self._on_log("手柄B键：油门归零", LOG_INFO)

        self._gpad_prev = {name: st.get(name, False) for name in GAMEPAD_BUTTONS}

    # ---------- 串口 ----------
    def _refresh_ports(self):
        self.port_combo.clear()
        ports = list(list_ports.comports())
        if not ports:
            self.port_combo.addItem("无可用串口", None)
            self._on_log("未检测到任何串口，请确认 USB 转串口已插好、驱动已安装", LOG_INFO)
            return
        for p in ports:
            desc = f"{p.device}  {p.description}" if p.description else p.device
            self.port_combo.addItem(desc, p.device)
        self._on_log("检测到串口：" + ", ".join(p.device for p in ports), LOG_INFO)

    # ---------- 槽函数 ----------
    def _on_link_mode_changed(self, idx: int):
        """链路类型切换：网络模式隐藏串口选择、显示IP输入框"""
        tcp = (idx == 1)
        self.tcp_edit.setVisible(tcp)
        self.port_combo.setEnabled(not tcp)
        self.refresh_btn.setEnabled(not tcp)
        self.autodetect_btn.setEnabled(not tcp)
        self.baud_combo.setEnabled(not tcp)

    def _on_connect(self):
        # 网络TCP模式：解析 IP:端口
        if self.link_combo.currentIndex() == 1:
            text = self.tcp_edit.text().strip()
            host, _, port_s = text.partition(":")
            try:
                port_num = int(port_s)
            except ValueError:
                QMessageBox.warning(self, "错误", "网络地址格式应为 IP:端口，例如 192.168.4.1:8888")
                return
            self.status_label.setText("连接中...")
            self.status_label.setStyleSheet("color:#dddddd;")
            self._last_nodata_warn = 0.0
            self._last_rx_frames = 0
            self._last_rx_bytes = 0
            self._last_sent_values = None
            self._last_send_time = 0.0
            self.client.connect_tcp(host.strip(), port_num)
            return
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.warning(self, "错误", "没有可用串口，请检查连接后点击刷新")
            return
        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            baud = 115200
        self.status_label.setText("连接中...")
        self.status_label.setStyleSheet("color:#dddddd;")
        self._last_nodata_warn = 0.0
        self._last_rx_frames = 0
        self._last_rx_bytes = 0
        self._last_sent_values = None
        self._last_send_time = 0.0
        self.client.connect(port, baud)

    # ---------- 自动查找飞控 ----------
    def _on_autodetect(self):
        ports = [p.device for p in list_ports.comports()]
        if not ports:
            self._on_log("未检测到任何串口，请确认 USB 转串口已插好、驱动已安装", LOG_INFO)
            return
        if self.client.is_open():
            self.client.disconnect()
        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            baud = 115200
        self.autodetect_btn.setEnabled(False)
        self._on_log(f"开始自动查找飞控，依次试探 {len(ports)} 个串口（每个约 1.5 秒）...", LOG_INFO)
        threading.Thread(target=self._autodetect_worker, args=(ports, baud), daemon=True).start()

    def _autodetect_worker(self, ports, baud):
        found = ""
        for dev in ports:
            ok, info = probe_port(dev, baud)
            self.worker_log.emit(f"{dev}: {info}", LOG_INFO)   # 子线程内不能直接操作控件
            if ok and not found:
                found = dev
                break                       # 找到即停（飞控一般只接一个口）
        self.autodetect_done.emit(found)

    def _on_autodetect_done(self, port: str):
        self.autodetect_btn.setEnabled(True)
        if not port:
            self._on_log("未找到飞控：所有串口都没有收到飞控状态帧。"
                         "请检查飞控是否上电、TX/RX 是否交叉、是否共地、波特率是否 115200", LOG_INFO)
            self.status_label.setText("未找到飞控")
            return
        # 在端口下拉框里选中并直接连接
        for i in range(self.port_combo.count()):
            if self.port_combo.itemData(i) == port:
                self.port_combo.setCurrentIndex(i)
                break
        self._on_log(f"已找到飞控: {port}，正在连接...", LOG_INFO)
        self._on_connect()

    def _on_status(self, text: str):
        self.status_label.setText(text)

    def _on_rate_changed(self):
        """切换控制帧发送频率"""
        if not hasattr(self, "send_timer"):
            return
        ms = int(self.rate_combo.currentData() or 100)
        self.send_timer.start(ms)
        self._on_log(f"控制帧发送周期已改为 {ms} ms（{1000 // ms} Hz）", LOG_INFO)

    def _on_connected(self, connected: bool):
        self.connect_btn.setEnabled(not connected)
        self.refresh_btn.setEnabled(not connected)
        self.autodetect_btn.setEnabled(not connected)
        self.disconnect_btn.setEnabled(connected)
        if connected:
            self.status_label.setStyleSheet("color:#4da6ff;")
            # 连接成功后重发"一次性标志"的当前状态：这些标志平时只在勾选变化时发送，
            # 若连接前就已勾选、或飞控/LoRa 模块断电重启过，固件侧会停留在 0。
            # 每次连接成功都补发一次，保证固件状态与界面一致。
            if self.direct_debug_chk.isChecked():
                self.client.send_direct_debug(True)
                self._on_log("已重发地面直控标志（保持连接前勾选状态）", LOG_INFO)
            if any(chk.isChecked() for chk in self.inner_debug_chks.values()):
                self.client.send_inner_debug(
                    self.inner_debug_chks["pitch"].isChecked(),
                    self.inner_debug_chks["roll"].isChecked(),
                    self.inner_debug_chks["yaw"].isChecked())
                self._on_log("已重发内环调试标志（保持连接前勾选状态）", LOG_INFO)
        else:
            self.status_label.setStyleSheet("color:#ff5c5c;")
        # 重新应用链路模式的控件可用状态（断开重连后串口控件会被重新置为可用）
        self._on_link_mode_changed(self.link_combo.currentIndex())

    def _on_value_changed(self, v: float):
        # 手动拖动滑块（或键盘/按钮）时，同步"增量油门的内部值"，
        # 这样手改油门后，手柄再推动也会从手动值继续加减，不会打架
        self._throttle = self.throttle_panel.value()
        # 手柄开启时用户手动改了姿态面板（步进/归零/输入框/滑块）：
        # 暂停手柄对该面板的覆盖，保留手动值；摇杆再次离开中位时恢复接管
        if self.sender() in (self.pitch_panel, self.roll_panel, self.yaw_panel):
            self._gpad_manual_hold = True
        # 通道值变化时立即发送一帧
        self._send_frame()

    def _current_values(self):
        """收集当前四通道值，返回元组 (pitch, roll, yaw, throttle)

        内环调试模式下，对应轴的角速度目标会覆盖面板角度值。
        """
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
        return (vals["pitch"], vals["roll"], vals["yaw"], self.throttle_panel.value())

    def _send_frame(self):
        """立即发送一帧（滑块/按钮/手柄触发时用），并记录本次发送的值与时刻"""
        if not self.client.is_open():
            return
        if self.pause_send_chk.isChecked():
            return                      # 只接收模式：一个字都不发
        v = self._current_values()
        self.client.send_4f(v[0], v[1], v[2], v[3])
        self._last_sent_values = v
        self._last_send_time = time.time()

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

    def _on_direct_debug_changed(self):
        """地面直控开关变化：发送标志并立即生效"""
        enabled = self.direct_debug_chk.isChecked()
        self.client.send_direct_debug(enabled)
        self._send_frame()
        if enabled:
            self.status_label.setText("🔧 地面直控开启：舵机直接跟随角度指令")
        else:
            self.status_label.setText("已退出地面直控")

    def _send_tick(self):
        """定时器回调：两种发送模式

        模式1 仅变化时发送（勾选"仅变化时发送"）：
            通道值发生变化才发；长时间无变化则每 SEND_HEARTBEAT_S 补一帧心跳，
            否则飞控的失控保护(PID_FAILSAFE_MS=1500ms)会把油门归零。
        模式2 按频率持续发送（取消勾选）：
            按顶部"发送频率"一直发，作为标准心跳。
        """
        if self.pause_send_chk.isChecked():
            return

        if not self.change_only_chk.isChecked():
            self._send_frame()
            return

        v = self._current_values()
        now = time.time()
        if v != self._last_sent_values or (now - self._last_send_time) >= SEND_HEARTBEAT_S:
            self.client.send_4f(v[0], v[1], v[2], v[3])
            self._last_sent_values = v
            self._last_send_time = now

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
        self._pid_retry_params = vals
        self._pid_pending = "set"
        self._pid_retry = 0
        self._pid_pending_since = time.time()
        self.client.send_pid_params(vals)
        self.status_label.setText("PID 参数已发送，等待飞控确认...")

    def _on_read_pid(self):
        if not self.client.is_open():
            self.status_label.setText("未连接，无法读取 PID")
            return
        self._pid_retry_params = None
        self._pid_pending = "get"
        self._pid_retry = 0
        self._pid_pending_since = time.time()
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
        """收到飞控回读的 PID 参数，刷新到界面并结清对应的请求状态"""
        for ring, fields in params.items():
            if ring not in self.pid_inputs:
                continue
            for field, val in fields.items():
                if field in self.pid_inputs[ring]:
                    self.pid_inputs[ring][field].setText(f"{val:g}")

        kind = self._pid_pending
        if kind == "set":
            self._pid_pending = None
            self._pid_retry_params = None
            self.status_label.setText("✅ PID 参数下发成功")
            QMessageBox.information(self, "下发成功", "PID 参数已成功下发到飞控")
        elif kind == "get":
            self._pid_pending = None
            self.status_label.setText("已从飞控读取 PID 参数")
        else:
            self.status_label.setText("收到飞控 PID 参数回读")

    def _check_pid_timeout(self):
        """PID 回包超时重试；避免按钮点了以后一直挂在等待状态"""
        if not self._pid_pending:
            return
        if not self.client.is_open():
            self._pid_pending = None
            self._pid_retry_params = None
            self.status_label.setText("串口已断开，PID 操作取消")
            return
        if time.time() - self._pid_pending_since < PID_ACK_TIMEOUT_S:
            return

        if self._pid_retry < PID_RETRY_MAX:
            self._pid_retry += 1
            self._pid_pending_since = time.time()
            if self._pid_pending == "set":
                if self._pid_retry_params is None:
                    return
                self.client.send_pid_params(self._pid_retry_params)
                action = "下发"
            else:
                self.client.request_pid_params()
                action = "读取"
            self.status_label.setText(
                f"PID {action}未收到回包，重试 {self._pid_retry}/{PID_RETRY_MAX}...")
            self._on_log(f"PID {action}超时，重试 {self._pid_retry}/{PID_RETRY_MAX}", LOG_INFO)
            return

        action = "下发" if self._pid_pending == "set" else "读取"
        self._pid_pending = None
        self._pid_retry_params = None
        self.status_label.setText(f"PID {action}失败：重试 {PID_RETRY_MAX} 次仍无回包")
        self._on_log(f"PID {action}失败：未收到飞控 PID_GET 回包，请检查 Comm_RxDrops/Comm_ErrorFrames",
                     LOG_INFO)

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
        try:
            self.gamepad.close()
        except Exception:
            pass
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
        QComboBox { background-color: #3c3c3c; border: 1px solid #555; border-radius: 4px; padding: 4px; }
        QSlider::groove:horizontal { height: 8px; background: #3c3c3c; border-radius: 4px; }
        QSlider::handle:horizontal { width: 18px; margin: -5px 0; background: #4da6ff; border-radius: 9px; }
        QSlider::sub-page:horizontal { background: #2f6db0; border-radius: 4px; }
    """)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
