# -*- coding: utf-8 -*-
"""
Xbox 手柄数据捕获脚本（基于 pygame，跨平台）

依赖:
    pip install pygame

用法:
    python xbox_controller.py                 实时显示所有摇杆 / 扳机 / 按钮状态
    python xbox_controller.py --once          只读取一次，输出 JSON 快照
    python xbox_controller.py --json          持续输出 JSON（每行一帧，便于其它程序消费）
    python xbox_controller.py --rate 60       采样频率，默认 20 Hz
    python xbox_controller.py --deadzone 0.2  摇杆死区，默认 0.15
    python xbox_controller.py --id 1          选择第 2 个手柄

输出量说明:
    摇杆  : left_x / left_y / right_x / right_y -> -1.0 ~ +1.0（已做死区处理，Y 轴向上为正）
    扳机  : left_trigger / right_trigger        -> 0.0 ~ 1.0
    按钮  : a/b/x/y/lb/rb/back/start/guide/ls/rs -> True / False
    方向键: dpad -> (x, y)，取值 -1 / 0 / 1，y=1 表示上

Ctrl + C 退出
"""

import argparse
import json
import sys
import time

import pygame

# Xbox 标准按钮映射（XInput 布局）
BUTTON_NAMES = [
    "a", "b", "x", "y",          # 0-3   按键
    "lb", "rb",                  # 4-5   肩键
    "back", "start", "guide",    # 6-8   视图 / 菜单 / Xbox 徽标键
    "ls", "rs",                  # 9-10  左、右摇杆下压
]

# 方向键 (x, y) -> 显示文本
DPAD_TEXT = {
    (0, 0): "—",
    (0, 1): "↑", (0, -1): "↓", (-1, 0): "←", (1, 0): "→",
    (1, 1): "↗", (-1, 1): "↖", (1, -1): "↘", (-1, -1): "↙",
}


class XboxController:
    """封装单个 Xbox 手柄的读取逻辑。"""

    def __init__(self, joystick_id=0, stick_deadzone=0.15, trigger_deadzone=0.05):
        if not pygame.get_init():
            pygame.init()
        pygame.joystick.init()
        self.id = joystick_id
        self.stick_deadzone = stick_deadzone
        self.trigger_deadzone = trigger_deadzone
        self.js = None
        self.open()

    # ---------- 设备管理 ----------
    @staticmethod
    def count():
        pygame.joystick.init()
        return pygame.joystick.get_count()

    def open(self):
        """打开指定编号的手柄；若不存在则阻塞等待插入。"""
        while True:
            pygame.joystick.init()
            n = pygame.joystick.get_count()
            if n > self.id:
                self.js = pygame.joystick.Joystick(self.id)
                self.js.init()
                print("已连接 [%d] %s | 轴:%d 按钮:%d 帽子:%d"
                      % (self.id, self.js.get_name(), self.js.get_numaxes(),
                         self.js.get_numbuttons(), self.js.get_numhats()),
                      file=sys.stderr)
                return
            print("未检测到手柄，等待连接...(检测到 %d 个设备)" % n, file=sys.stderr)
            time.sleep(1.0)

    def close(self):
        if self.js is not None:
            try:
                self.js.quit()
            finally:
                self.js = None
        pygame.joystick.quit()
        pygame.quit()

    # ---------- 工具 ----------
    @staticmethod
    def _apply_deadzone(v, deadzone):
        if abs(v) < deadzone:
            return 0.0
        # 将剩余区间重新映射到 0~1，避免跨过死区时数值跳变
        if v > 0:
            return (v - deadzone) / (1.0 - deadzone)
        return (v + deadzone) / (1.0 - deadzone)

    def _axis(self, i):
        """安全读取轴，超出范围返回 0。"""
        if self.js is None or i >= self.js.get_numaxes():
            return 0.0
        return self.js.get_axis(i)

    def _read_triggers(self):
        """读取 LT/RT。兼容两种布局：6 轴（独立扳机）与 5 轴（扳机合并）。"""
        n = self.js.get_numaxes()
        if n >= 6:
            # Windows XInput：扳机为独立轴，松开 -1.0，踩满 +1.0
            lt = (self._axis(4) + 1.0) / 2.0
            rt = (self._axis(5) + 1.0) / 2.0
        elif n >= 3:
            # 部分 DirectInput 设备：扳机共用一个轴，左为正、右为负
            z = self._axis(2)
            lt, rt = max(0.0, z), max(0.0, -z)
        else:
            return 0.0, 0.0
        return tuple(max(0.0, min(1.0, t)) for t in (lt, rt))

    # ---------- 核心读取 ----------
    def read(self):
        """返回一帧完整状态（dict），所有控制量已归一化。"""
        pygame.event.pump()  # 刷新底层状态
        if self.js is None or not self.js.get_init():
            raise RuntimeError("手柄已断开")

        dz = self.stick_deadzone
        # Y 轴原始值向上为负，取反后更符合直觉（上 = +1）
        left_x = self.js.get_axis(0)
        left_y = -self._axis(1)
        right_x = self._axis(2) if self.js.get_numaxes() >= 6 else self._axis(3)
        right_y = -self._axis(3) if self.js.get_numaxes() >= 6 else self._axis(4)

        lt, rt = self._read_triggers()

        buttons = {}
        for i, name in enumerate(BUTTON_NAMES):
            buttons[name] = bool(i < self.js.get_numbuttons() and self.js.get_button(i))

        dpad = self.js.get_hat(0) if self.js.get_numhats() > 0 else (0, 0)

        return {
            "timestamp": time.time(),
            "name": self.js.get_name(),
            "left_x": round(self._apply_deadzone(left_x, dz), 4),
            "left_y": round(self._apply_deadzone(left_y, dz), 4),
            "right_x": round(self._apply_deadzone(right_x, dz), 4),
            "right_y": round(self._apply_deadzone(right_y, dz), 4),
            "left_trigger": round(0.0 if lt < self.trigger_deadzone else lt, 4),
            "right_trigger": round(0.0 if rt < self.trigger_deadzone else rt, 4),
            "dpad": {"x": dpad[0], "y": dpad[1]},
            "buttons": buttons,
        }


# ---------- 终端渲染 ----------
def bar(v, width=18):
    """把 -1~1 或 0~1 的数值画成条形图。"""
    if v >= 0:
        half = width // 2
        filled = int(round(v * half))
        return " " * half + "|" + "#" * filled + "." * (half - filled)
    half = width // 2
    filled = int(round(-v * half))
    return " " * (half - filled) + "#" * filled + "|" + "." * half


def fmt(v):
    return "%+0.2f" % v


def render(state, started):
    pressed = [k.upper() for k, v in state["buttons"].items() if v]
    dpad = DPAD_TEXT.get((state["dpad"]["x"], state["dpad"]["y"]), "?")
    lines = [
        "=" * 62,
        "Xbox 手柄状态   设备: %s   运行: %.1f s   Ctrl+C 退出"
        % (state["name"], time.time() - started),
        "=" * 62,
        "左摇杆 X  %s  %s" % (fmt(state["left_x"]), bar(state["left_x"])),
        "左摇杆 Y  %s  %s" % (fmt(state["left_y"]), bar(state["left_y"])),
        "右摇杆 X  %s  %s" % (fmt(state["right_x"]), bar(state["right_x"])),
        "右摇杆 Y  %s  %s" % (fmt(state["right_y"]), bar(state["right_y"])),
        "扳机 LT   %s  %s" % (fmt(state["left_trigger"]), bar(state["left_trigger"])),
        "扳机 RT   %s  %s" % (fmt(state["right_trigger"]), bar(state["right_trigger"])),
        "-" * 62,
        "方向键: %s" % dpad,
        "已按下: %s" % ("  ".join(pressed) if pressed else "（无）"),
        "=" * 62,
    ]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="捕获 Xbox 手柄摇杆与按钮控制量")
    ap.add_argument("--rate", type=float, default=20.0, help="采样频率 Hz，默认 20")
    ap.add_argument("--deadzone", type=float, default=0.15, help="摇杆死区，默认 0.15")
    ap.add_argument("--id", type=int, default=0, help="手柄编号，默认 0（第一个）")
    ap.add_argument("--json", action="store_true", help="持续输出 JSON（每行一帧）")
    ap.add_argument("--once", action="store_true", help="只读取一帧并打印 JSON")
    args = ap.parse_args()

    ctrl = XboxController(args.id, stick_deadzone=args.deadzone)

    if args.once:
        print(json.dumps(ctrl.read(), ensure_ascii=False))
        ctrl.close()
        return

    interval = 1.0 / max(1.0, args.rate)
    started = time.time()
    try:
        while True:
            t0 = time.time()
            state = ctrl.read()
            if args.json:
                print(json.dumps(state, ensure_ascii=False), flush=True)
            else:
                # 刷新整个面板：VT100 光标归位 + 清屏（失败则退化为整屏打印）
                sys.stdout.write("\033[H\033[J" + render(state, started) + "\n")
                sys.stdout.flush()
            time.sleep(max(0.0, interval - (time.time() - t0)))
    except KeyboardInterrupt:
        print("\n已退出", file=sys.stderr)
    except RuntimeError as e:
        print("错误: %s" % e, file=sys.stderr)
    finally:
        ctrl.close()


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    main()
