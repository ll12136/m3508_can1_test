#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
香橙派 ↔ STM32 机械臂：视觉跟随参考实现（方案 A：绝对坐标）

配套文档：App/Docs/视觉跟随协议.md
用法：
    python3 orangepi_track_example.py --selftest        # 不接相机，发一个小圆圈轨迹（链路自检）
    python3 orangepi_track_example.py --calib calib.json  # 接相机跑跟随（需自己补 detect_ball）

依赖：pyserial（必需）；numpy（标定/自检需要）；cv2（仅接相机时需要）
"""

import argparse
import json
import math
import time

import serial

# ============================ 协议常量 ============================
BAUD = 115200                 # ★ 与固件一致
CMD_GRIP = 0x0A               # 夹取（就地闭合并）
CMD_OPEN = 0x0B               # 松手（张开）
CMD_OPEN_LOOSE = 0x0C         # 松开位（更开）
CMD_MOTOR_EN = 0x0D           # 电机使能：A1 = 1 开 / 0 关
CMD_TRACK_DELTA = 0x20        # 跟随增量（int8 mm；备用，不推荐）
CMD_TRACK_EN = 0x21           # 跟随开关：A1 = 1 开 / 0 关
CMD_ABS_X = 0x22              # 绝对 X（A1=低字节, A2=高字节）
CMD_ABS_Y = 0x23              # 绝对 Y
CMD_SELFTEST = 0x0F           # 未定义命令 ⇒ 回 ERR_CMD，用于链路自检

ZONE_RED = 0x00               # 红区
ZONE_BLUE = 0x10              # 蓝区

ST_ERR_CMD = 0x02


def frame(cmd: int, a1: int = 0, a2: int = 0, zone: int = ZONE_RED) -> bytes:
    """组一个 6 字节帧：AA CMD ZONE A1 A2 55"""
    return bytes([0xAA, cmd & 0xFF, zone & 0xFF, a1 & 0xFF, a2 & 0xFF, 0x55])


class ArmLink:
    def __init__(self, port: str, zone: int = ZONE_RED, baud: int = BAUD):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.zone = zone

    # ---------- 基础收发 ----------
    def send(self, cmd: int, a1: int = 0, a2: int = 0):
        self.ser.write(frame(cmd, a1, a2, self.zone))

    def read_reply(self, timeout=0.3):
        """读一帧 4 字节回应；没有则返回 None"""
        t0 = time.time()
        buf = bytearray()
        while time.time() - t0 < timeout:
            b = self.ser.read(1)
            if not b:
                continue
            buf += b
            while len(buf) >= 4:
                if buf[0] == 0xAA and buf[3] == 0x55:
                    r = bytes(buf[:4])
                    del buf[:4]
                    return r
                del buf[0]
        return None

    def send_and_wait(self, cmd: int, a1: int = 0, a2: int = 0, timeout=0.3):
        self.send(cmd, a1, a2)
        return self.read_reply(timeout)

    # ---------- 语义封装 ----------
    def selftest(self) -> bool:
        """链路自检：发未定义命令，应回 AA 02 0F 55"""
        r = self.send_and_wait(CMD_SELFTEST)
        ok = (r is not None) and (len(r) == 4) and (r[1] == ST_ERR_CMD)
        print("[selftest]", "OK ✓" if ok else "失败 ✗ (回帧=%s)" % (r.hex(" ") if r else "无")
              )
        return ok

    def motor_enable(self, on=True):
        return self.send_and_wait(CMD_MOTOR_EN, 1 if on else 0)

    def track_on(self):
        return self.send_and_wait(CMD_TRACK_EN, 1)

    def track_off(self):
        return self.send_and_wait(CMD_TRACK_EN, 0)

    def grip_close(self):
        return self.send_and_wait(CMD_GRIP)

    def grip_open(self, loose=False):
        return self.send_and_wait(CMD_OPEN_LOOSE if loose else CMD_OPEN)

    def send_xy(self, x_mm: float, y_mm: float):
        """★ 绝对坐标：两帧必须在 20ms 内到齐 ⇒ 一次 write() 连发"""
        x = int(round(x_mm)) & 0xFFFF
        y = int(round(y_mm)) & 0xFFFF
        self.ser.write(frame(CMD_ABS_X, x & 0xFF, (x >> 8) & 0xFF, self.zone) +
                       frame(CMD_ABS_Y, y & 0xFF, (y >> 8) & 0xFF, self.zone))


# ============================ 标定 ============================
class Calib:
    """像素 (u,v) → 机械臂平面 (x,y) mm 的仿射映射：[x,y] = M·[u,v,1]"""

    def __init__(self, pix_uv, mm_xy):
        import numpy as np
        A = np.array([[u, v, 1.0] for (u, v) in pix_uv], dtype=float)
        bx = np.array([p[0] for p in mm_xy], dtype=float)
        by = np.array([p[1] for p in mm_xy], dtype=float)
        self.mx = np.linalg.lstsq(A, bx, rcond=None)[0]
        self.my = np.linalg.lstsq(A, by, rcond=None)[0]

    def to_mm(self, u, v):
        import numpy as np
        return (float(self.mx @ [u, v, 1.0]), float(self.my @ [u, v, 1.0]))

    def save(self, path):
        json.dump({"mx": list(self.mx), "my": list(self.my)}, open(path, "w"))

    @staticmethod
    def load(path):
        d = json.load(open(path))
        c = Calib.__new__(Calib)
        c.mx, c.my = d["mx"], d["my"]
        return c


# ============================ 自检轨迹（不接相机） ============================
def run_selftest(link: ArmLink, center=(270.0, 380.0), radius=40.0, speed_mm_s=40.0):
    """在工作空间里画一个小圆圈，用来验证"链路 + 跟随"整条通路"""
    print("[selftest] 电机使能 → 进入跟随 → 画圆（Ctrl-C 退出）")
    link.motor_enable(True)
    r = link.track_on()
    print("  track on 回帧:", r.hex(" ") if r else "无（若为 03 ⇒ 电机未使能）")

    period = 2.0 * math.pi * radius / speed_mm_s      # 一圈用时
    t0 = time.time()
    try:
        while True:
            t = time.time() - t0
            ang = 2.0 * math.pi * (t / period)
            x = center[0] + radius * math.cos(ang)
            y = center[1] + radius * math.sin(ang)
            link.send_xy(x, y)
            time.sleep(0.02)                          # ~50 Hz
    except KeyboardInterrupt:
        pass
    finally:
        link.track_off()
        print("\n[selftest] 已退出跟随")


# ============================ 接相机（占位） ============================
def detect_ball(img):
    """
    ★ 需要你实现的检测：返回 (u, v, found)
    建议：HSV 阈值 + 轮廓/圆拟合，取面积最大的球；找不到就 found=False
    """
    u, v = 0.0, 0.0
    found = False
    return u, v, found


def run_vision(link: ArmLink, calib: Calib, cam_index=0, rate_hz=40.0):
    import cv2
    cap = cv2.VideoCapture(cam_index)
    if not cap.isOpened():
        raise RuntimeError("打不开相机")

    print("[vision] 使能 → 进入跟随（相机检测需自行实现 detect_ball）")
    link.grip_open(loose=True)        # 先张开夹爪
    link.motor_enable(True)
    link.track_on()

    period = 1.0 / rate_hz
    try:
        while True:
            t_start = time.time()
            ok, img = cap.read()
            if ok:
                u, v, found = detect_ball(img)
                if found:
                    x, y = calib.to_mm(u, v)
                    link.send_xy(x, y)          # 30~50 Hz
                # else: 不发新目标 ⇒ 200ms 后机械臂自动停住保持
            dt = time.time() - t_start
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        pass
    finally:
        link.track_off()
        print("\n[vision] 已退出跟随")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyS1", help="接机械臂的串口（按实际改）")
    ap.add_argument("--zone", default="red", choices=["red", "blue"])
    ap.add_argument("--selftest", action="store_true", help="不接相机：链路自检 + 画圆")
    ap.add_argument("--calib", help="标定文件 calib.json（接相机时用）")
    ap.add_argument("--cam", type=int, default=0)
    args = ap.parse_args()

    zone = ZONE_BLUE if args.zone == "blue" else ZONE_RED
    link = ArmLink(args.port, zone)

    if not link.selftest():
        print("链路自检没通过：先查波特率(115200)/接线(TX→pin1, RX←pin2)/共地")
        return

    if args.selftest:
        run_selftest(link)
    elif args.calib:
        run_vision(link, Calib.load(args.calib), args.cam)
    else:
        print("请指定 --selftest（不接相机）或 --calib <calib.json>（接相机）")


if __name__ == "__main__":
    main()
