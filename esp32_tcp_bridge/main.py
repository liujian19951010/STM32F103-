# -*- coding: utf-8 -*-
# =============================================================================
# ESP32 WiFi-TCP <-> UART 透传桥（MicroPython）
#
# 拓扑：  上位机(PC) --WiFi/TCP:8888--> ESP32 --UART2--> STM32飞控
#
# 接线（ESP32 与飞控共地！）：
#   ESP32 GPIO17 (TX2) -> 飞控 PA10 (RX)
#   ESP32 GPIO16 (RX2) <- 飞控 PA9  (TX)
#   GND                -> GND
#
# 使用：
#   1. 用 Thonny（或 ampy/mpremote）把本文件作为 main.py 烧进 ESP32，复位运行
#   2. ESP32 上电自动开热点：  名 FC-BRIDGE / 密码 12345678
#   3. 电脑连接该热点，上位机"链路"选 网络TCP，地址填  192.168.4.1:8888
#
# 可选：如果想让 ESP32 同时连路由器（局域网内其他设备也能访问），
#       把下面的 USE_STA 改为 True 并填 SSID/PASSWORD，热点和STA会同时工作
#
# 说明：
#   - 纯字节透传，不解析协议；帧头/帧尾/校验由两端软件自己负责
#   - 局域网WiFi单向转发延迟约 1~5ms，远低于 LoRa 的几十~一百多ms
#   - 发送频率因此可以用 50Hz（LoRa 时代必须 ≤10Hz 的限制不再需要）
# =============================================================================

import time
import network
import socket
import uselect
import machine

# ---------- 按需修改 ----------
USE_STA   = False         # True=同时连路由器；False=只开热点（默认）
SSID      = "你的WiFi名"
PASSWORD  = "你的WiFi密码"
TCP_PORT  = 8888          # 上位机连接的端口
AP_NAME   = "FC-BRIDGE"   # 热点名
AP_PASS   = "12345678"    # 热点密码（至少8位）
# ----------------------------

# UART2：TX=GPIO17, RX=GPIO16，与飞控 115200-8-N-1 一致
uart = machine.UART(2, baudrate=115200, tx=17, rx=16, rxbuf=2048)


def wifi_connect():
    """连路由器，20秒超时；失败返回 None"""
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    if not sta.isconnected():
        print("连接WiFi:", SSID)
        sta.connect(SSID, PASSWORD)
        t0 = time.time()
        while not sta.isconnected():
            time.sleep_ms(300)
            if time.time() - t0 > 20:
                print("WiFi连接超时")
                return None
    print("WiFi已连接, IP:", sta.ifconfig()[0])
    return sta


def start_ap():
    """WiFi连不上时开热点，返回热点的IP(固定192.168.4.1)"""
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=AP_NAME, password=AP_PASS)
    while not ap.active():
        time.sleep_ms(100)
    print("已开热点 %s，IP: %s （电脑连上它后填 192.168.4.1:%d）"
          % (AP_NAME, ap.ifconfig()[0], TCP_PORT))
    return ap


def send_all(conn, data):
    """把 buffer 全部发出（send 可能只发一部分）"""
    view = memoryview(data)
    while view:
        n = conn.send(view)
        if n <= 0:
            raise OSError("send fail")
        view = view[n:]


class ConnLost(Exception):
    """当前连接已断开，回到 accept 等待下一次连接"""


def serve_once(server_sock):
    """接受一个上位机连接并透传，直到断开；断开后返回"""
    conn, addr = server_sock.accept()
    print("上位机已连接:", addr)
    conn.settimeout(0.002)            # recv 最多阻塞2ms，保证UART方向不被拖住
    poller = uselect.poll()
    poller.register(uart, uselect.POLLIN)
    try:
        while True:
            # ---- UART -> TCP（飞控遥测上行）----
            n = uart.any()
            if n:
                data = uart.read(min(n, 512))
                try:
                    send_all(conn, data)
                except OSError:
                    raise ConnLost

            # ---- TCP -> UART（上位机指令下行）----
            try:
                data = conn.recv(512)
                if not data:                       # 对端正常关闭
                    raise ConnLost
                uart.write(data)
            except OSError as e:
                err = e.args[0] if e.args else -1
                if err in (11, 116, 118, -1) or "timed out" in str(e):
                    pass                           # 超时=暂时没数据，正常
                else:
                    raise ConnLost                 # 真正的连接错误
    except ConnLost:
        print("上位机断开，等待重连...")
    finally:
        try:
            poller.unregister(uart)
        except Exception:
            pass
        try:
            conn.close()
        except Exception:
            pass


def main():
    # 热点模式（默认）：ESP32 自己开热点，电脑直连它
    ap_ip = start_ap()
    sta = None
    if USE_STA:
        sta = wifi_connect()       # 可选：同时连路由器（AP+STA 共存）
        if sta is None:
            print("STA连接失败，仅热点模式继续")

    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", TCP_PORT))
    s.listen(1)
    print("TCP服务器已就绪: %s:%d （热点模式下电脑连上热点后填 %s:%d）"
          % (ap_ip, TCP_PORT, ap_ip, TCP_PORT))

    while True:
        try:
            # 可选STA模式下掉线自动重连
            if sta is not None and not sta.isconnected():
                print("WiFi掉线，重连中...")
                sta = wifi_connect()
            serve_once(s)
        except Exception as e:
            print("服务异常，2秒后重来:", e)
            try:
                s.close()
            except Exception:
                pass
            time.sleep(2)
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("0.0.0.0", TCP_PORT))
            s.listen(1)


main()
