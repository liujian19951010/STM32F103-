# -*- coding: utf-8 -*-
"""无硬件台架：实测 drone_gcs_serial.py 发送链路的延迟与抖动。

方法：mock 串口(记录 write 时刻) + mock 手柄(可编程阶跃/斜坡)，
真实运行 MainWindow 的 Qt 定时器与发送逻辑，测量：
  A. send_timer 在 10Hz/50Hz 持续发送模式下的真实周期与抖动
  B. 手柄阶跃 -> ser.write() 的端到端延迟（仅变化时发送 ON，10Hz/50Hz）
  C. 连续动杆 1 秒时的实际发帧数（10Hz vs 50Hz，仅变化时发送 ON）
  D. 手动滑块路径（_send_frame 直发）的延迟
"""
import os
import sys
import time
import struct
import statistics

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import drone_gcs_serial as m
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QEventLoop, QTimer


class FakeSerial:
    """记录每次 write 的时刻与内容"""
    def __init__(self):
        self.is_open = True
        self.frames = []          # [(t_perf, bytes)]

    def write(self, data):
        self.frames.append((time.perf_counter(), bytes(data)))
        return len(data)

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass


class FakeGamepad:
    """可编程手柄：直接改 state 字典即可"""
    name = "FAKE-PAD"
    error = ""
    glitch_drops = 0

    def __init__(self):
        self.connected = True
        self._st = {"left_x": 0.0, "left_y": 0.0, "right_x": 0.0, "right_y": 0.0,
                    "a": False, "b": False}

    def poll(self):
        return dict(self._st)

    def close(self):
        pass


def decode_pitch(frame: bytes) -> float:
    # AA 55 + cmd + 4*float(LE) + chk + 55 AA
    return struct.unpack_from("<f", frame, 3)[0]


def run_ms(ms):
    loop = QEventLoop()
    QTimer.singleShot(ms, loop.quit)
    loop.exec_()


def period_stats(fake, t0, t1):
    ts = [t for t, _ in fake.frames if t0 <= t <= t1]
    if len(ts) < 3:
        return None
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    return {
        "n": len(ts),
        "mean_ms": statistics.mean(gaps) * 1000,
        "min_ms": min(gaps) * 1000,
        "max_ms": max(gaps) * 1000,
        "stdev_ms": statistics.pstdev(gaps) * 1000,
    }


def wait_for_pitch(fake, t_start, target, timeout_ms=500):
    """轮询等待一帧 pitch≈target 出现，返回发送时刻或 None"""
    deadline = t_start + timeout_ms / 1000
    while time.perf_counter() < deadline:
        for t, f in fake.frames:
            if t >= t_start and abs(decode_pitch(f) - target) < 1.0:
                return t
        run_ms(2)
    return None


def main():
    app = QApplication(sys.argv)
    window = m.MainWindow()

    fake = FakeSerial()
    window.client.ser = fake
    window.client.disconnect = lambda *a, **k: None   # 防看门狗把假串口拆掉
    window.client.open_ts = time.time()

    pad = FakeGamepad()
    window.gamepad = pad
    window.gamepad_enabled = True

    rate_index = {50: 0, 20: 1, 10: 2, 5: 3, 2: 4}
    results = {}

    # ---------- A: 持续发送模式的真实周期 ----------
    for hz in (10, 50):
        window.change_only_chk.setChecked(False)
        window.rate_combo.setCurrentIndex(rate_index[hz])
        run_ms(300)                       # 等定时器稳定
        t0 = time.perf_counter()
        fake.frames.clear()
        run_ms(2000)
        st = period_stats(fake, t0, time.perf_counter())
        results["period_%dHz" % hz] = st

    # ---------- B: 手柄阶跃延迟（仅变化时发送 ON） ----------
    window.change_only_chk.setChecked(True)
    for hz in (10, 50):
        window.rate_combo.setCurrentIndex(rate_index[hz])
        run_ms(300)
        lats = []
        for i in range(10):
            target = 30.0 if i % 2 == 0 else -30.0
            pad._st["right_y"] = 1.0 if target > 0 else -1.0
            t_inject = time.perf_counter()
            t_tx = wait_for_pitch(fake, t_inject, target)
            if t_tx is not None:
                lats.append((t_tx - t_inject) * 1000)
            fake.frames.clear()
            run_ms(150)
            pad._st["right_y"] = 0.0
            run_ms(150)
        results["step_%dHz" % hz] = lats

    # ---------- C: 连续动杆 1 秒的实际发帧数（斜坡） ----------
    for hz in (10, 50):
        window.rate_combo.setCurrentIndex(rate_index[hz])
        run_ms(300)
        fake.frames.clear()
        n_ticks = 50                      # 50*20ms = 1s 斜坡
        for i in range(n_ticks):
            pad._st["right_y"] = -1.0 + 2.0 * i / (n_ticks - 1)
            run_ms(20)
        pad._st["right_y"] = 0.0
        results["ramp_%dHz" % hz] = len(fake.frames)

    # ---------- D: 手动滑块路径（直发） ----------
    window.change_only_chk.setChecked(False)
    window.rate_combo.setCurrentIndex(rate_index[10])
    run_ms(300)
    fake.frames.clear()
    lats = []
    for v in (10.0, -10.0, 20.0):
        t0 = time.perf_counter()
        window.pitch_panel.set_value(v)   # 触发 _on_value_changed -> _send_frame
        t_tx = wait_for_pitch(fake, t0, v, timeout_ms=200)
        if t_tx is not None:
            lats.append((t_tx - t0) * 1000)
        run_ms(120)
    results["manual_slider"] = lats

    # ---------- 汇总 ----------
    print("\n===== 台架实测结果 =====")
    for key in ("period_10Hz", "period_50Hz"):
        st = results[key]
        if st:
            print("[%s] n=%d 周期 mean=%.1fms min=%.1f max=%.1f stdev=%.1f"
                  % (key, st["n"], st["mean_ms"], st["min_ms"], st["max_ms"], st["stdev_ms"]))
        else:
            print("[%s] 无数据" % key)
    for key in ("step_10Hz", "step_50Hz"):
        lats = results[key]
        if lats:
            print("[%s] n=%d 阶跃延迟 mean=%.1fms min=%.1f max=%.1f 各值=%s"
                  % (key, len(lats), statistics.mean(lats), min(lats), max(lats),
                     ",".join("%.0f" % x for x in lats)))
        else:
            print("[%s] 无数据" % key)
    for key in ("ramp_10Hz", "ramp_50Hz"):
        print("[%s] 1秒连续动杆实际发帧数 = %d" % (key, results[key]))
    lats = results["manual_slider"]
    print("[manual_slider] n=%d 延迟 mean=%.1fms 各值=%s"
          % (len(lats), statistics.mean(lats) if lats else -1,
             ",".join("%.1f" % x for x in lats)))

    window.gamepad.close()
    window.close()


if __name__ == "__main__":
    main()
