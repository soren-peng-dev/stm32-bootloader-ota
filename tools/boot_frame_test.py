# -*- coding: utf-8 -*-
"""
Bootloader 帧协议自测（15.3 第②步）

发 4 组帧给 boot，看回什么：
  1. 正常帧                       期望 OK
  2. 数据改坏、帧尾 CRC 不改      期望 CRC FAIL
  3. 前面塞垃圾字节再发正常帧     期望 OK（验证找头对齐）
  4. 256 字节满帧                 期望 OK（验证边界）

用法：
  D:\\Python\\python.exe D:\\STM32PRO\\text\\tools\\boot_frame_test.py COM3
  不带参数默认 COM3
"""
import sys
import zlib
import struct
import time

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

import serial

MAGIC = b"\x55\xaa"


def crc32(buf):
    """标准 IEEE 802.3 CRC32，与单片机里 CRC32_Calc 结果一致"""
    return zlib.crc32(buf) & 0xFFFFFFFF


def make_frame(data, cmd=0x02, bad_data=False, bad_crc=False):
    """按 55 AA + 指令 + 长度(小端2字节) + 数据 + CRC32(小端4字节) 打包"""
    body = MAGIC + bytes([cmd]) + struct.pack("<H", len(data)) + data
    # CRC 永远按"原始数据"算，这样才能模拟"数据在路上被改坏"
    crc = crc32(MAGIC + bytes([cmd]) + struct.pack("<H", len(data)) + data)
    if bad_crc:
        crc ^= 0x00000001          # 故意改坏帧尾校验
    payload = MAGIC + bytes([cmd]) + struct.pack("<H", len(data))
    payload += (b"HELLO" if bad_data else data)
    return payload + struct.pack("<I", crc)


def ask(port, frame, timeout=1.5):
    """发一帧，把回来的东西读成一行"""
    port.reset_input_buffer()
    port.write(frame)
    port.flush()
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        buf += port.read(64)
        if b"\n" in buf:
            break
        time.sleep(0.02)
    return buf.decode("utf-8", "replace").strip()


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "COM3"
    try:
        port = serial.Serial(name, 115200, timeout=0.2)
    except Exception as e:
        print("打开 %s 失败：%s" % (name, e))
        print("本机当前能看到的串口：")
        from serial.tools import list_ports
        for p in list_ports.comports():
            print("   %-6s %s" % (p.device, p.description))
        print("把上面的 COM 号作为参数传进来，例如：")
        print("   boot_frame_test.py COM5")
        return 1

    cases = [
        ("1 正常帧 hello", make_frame(b"hello"), "OK"),
        ("2 数据改坏 hello->HELLO", make_frame(b"hello", bad_data=True), "CRC FAIL"),
        ("3 垃圾前缀 + 正常帧", b"\x00\xff\x13\x55\x55" + make_frame(b"hello"), "OK"),
        ("4 256 字节满帧", make_frame(bytes(range(256))), "OK"),
    ]

    print("端口 %s 打开成功，波特率 115200" % name)
    print("-" * 52)
    passed = 0
    for title, frame, want in cases:
        got = ask(port, frame)
        ok = (got == want)
        passed += 1 if ok else 0
        print("%-24s 发 %3d 字节 -> 收到 %-10s %s"
              % (title, len(frame), repr(got), "PASS" if ok else "FAIL 期望 " + want))
        time.sleep(0.1)

    print("-" * 52)
    print("通过 %d / %d" % (passed, len(cases)))
    port.close()
    return 0 if passed == len(cases) else 1


if __name__ == "__main__":
    sys.exit(main())
