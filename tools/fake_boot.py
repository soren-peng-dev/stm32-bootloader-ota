# -*- coding: utf-8 -*-
"""
假 boot —— 在 PC 上冒充单片机，用来在没有板子时验证上位机

它做的事和 bootloader 里的 Frame_Parse 完全一样：
  从串口收字节 -> 状态机找 55 AA -> 攒满一帧 -> 算 CRC -> 回 OK / CRC FAIL

故意保留了一个能力：--drop N 表示"每收到 N 帧就故意不回一次"。
真实链路里几乎不会遇到丢包，不主动造一个，你的重发逻辑永远测不到。

用法（配合 M icrosoft Loopback / VSPD 虚拟串口对，例：COM1 <-> COM2）：
  窗口 A（假 boot）  : D:\\Python\\python.exe fake_boot.py COM1
  窗口 B（上位机）   : D:\\Python\\python.exe fw_update.py fake_fw.bin --port COM2
  想测重发           : D:\\Python\\python.exe fake_boot.py COM1 --drop 7
"""
import sys
import zlib
import struct
import argparse

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import serial

FRAME_MAX = 265


def crc32(buf):
    return zlib.crc32(buf) & 0xFFFFFFFF


class Parser(object):
    """与 main.c 里 Frame_Parse 逐字节同构的状态机。

    0 = 找 0x55    1 = 等 0xAA    2 = 正在收
    """

    def __init__(self):
        self.fb = bytearray(FRAME_MAX)
        self.fl = 0          # 已收字节数
        self.fn = 0          # 整帧应有多少字节
        self.fd = 0          # 数据段多长
        self.st = 0          # 状态

    def feed(self, b):
        """喂一个字节；如果这一帧收齐了，返回 'OK' / 'CRC FAIL'，否则返回 None"""
        if self.st == 0:
            if b == 0x55:
                self.fb[0] = b
                self.fl = 1
                self.st = 1
            return None

        if self.st == 1:
            if b == 0xAA:
                self.fb[1] = b
                self.fl = 2
                self.st = 2
            elif b == 0x55:
                self.fl = 1          # 又来一个 55，当作新的开头
            else:
                self.fl = 0
                self.st = 0
            return None

        if self.fl < FRAME_MAX:
            self.fb[self.fl] = b
        self.fl += 1

        if self.fl == 5:
            self.fd = self.fb[3] | (self.fb[4] << 8)
            if self.fd > 256:
                self.fl = 0
                self.fn = 0
                self.st = 0
                return None
            self.fn = 5 + self.fd + 4

        if self.fn and self.fl >= self.fn:
            recv = struct.unpack("<I", bytes(self.fb[5 + self.fd:9 + self.fd]))[0]
            calc = crc32(bytes(self.fb[:5 + self.fd]))
            res = "OK" if recv == calc else "CRC FAIL"
            self.fl = 0
            self.fn = 0
            self.fd = 0
            self.st = 0
            return res

        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="假 boot 占用的串口，例如 COM1")
    ap.add_argument("--drop", type=int, default=0,
                    help="每收到 N 帧故意不回一次，用来测试上位机重发；0 = 不回丢")
    ap.add_argument("--verbose", action="store_true", help="每一帧都打印")
    a = ap.parse_args()

    port = serial.Serial(a.port, 115200, timeout=0.05)
    parser = Parser()
    n = 0
    dropped = 0

    print("假 boot 已启动：%s，波特率 115200" % a.port)
    print("--drop %s" % (a.drop if a.drop else "关（每帧都回）"))
    print("等上位机发帧，Ctrl+C 退出")
    print("-" * 52)

    try:
        while True:
            data = port.read(64)
            if not data:
                continue
            for b in data:
                res = parser.feed(b)
                if res is None:
                    continue
                n += 1
                if a.drop and n % a.drop == 0:
                    dropped += 1
                    print("第 %3d 帧  %-8s  故意不回（丢包测试 #%d）" % (n, res, dropped))
                    continue
                port.write((res + "\r\n").encode())
                port.flush()
                if a.verbose or n % 10 == 0 or res != "OK":
                    print("第 %3d 帧  %s" % (n, res))
    except KeyboardInterrupt:
        print("\n退出。共收 %d 帧，故意丢 %d 帧" % (n, dropped))
    finally:
        port.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
