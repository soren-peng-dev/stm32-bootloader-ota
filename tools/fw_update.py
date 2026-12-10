# -*- coding: utf-8 -*-
"""
Bootloader 上位机（项目二 · 15.3）

分两块：
  第 1 块  打包：读 bin -> 切 256 字节一块 -> 每块套上信封      当前已实现，可 --dry 自测
  第 2 块  发送：串口逐帧发出去 -> 等 OK -> 失败重发            待实现

帧格式（与 boot 里 Frame_Parse 严格对应）：
  55 AA | 指令 1B | 长度 2B(小端) | 数据 0~256B | CRC32 4B(小端)
  CRC32 的计算范围 = 前 5+数据长度 个字节，不含帧尾 4 字节

用法：
  D:\\Python\\python.exe fw_update.py 固件.bin --dry     只打包不发送，验证切块无损
"""
import sys
import zlib
import struct
import hashlib
import time
import argparse

import serial

MAGIC = b"\x55\xaa"      # 帧头两个字节，boot 靠它认出"新的一包开始了"
CMD_START = 0x01         # 指令：开始升级（第③步才用）
CMD_DATA = 0x02          # 指令：这是数据
CMD_END = 0x03           # 指令：发完了（第③步才用）
CHUNK = 256              # 每帧数据段最多几个字节，受 boot 里 frameData<=256 的限制


def crc32(buf):
    """标准 IEEE 802.3 CRC32。zlib 的实现与单片机里 CRC32_Calc 逐位算法结果完全一致。

    参数 buf: 参与计算的字节串
    返回     : 0 ~ 0xFFFFFFFF 的整数
    """
    return zlib.crc32(buf) & 0xFFFFFFFF


def build_frame(cmd, data=b""):
    """把一段数据套上信封，变成能发出去的帧。

    参数 cmd : 1 字节指令，取 CMD_START / CMD_DATA / CMD_END
    参数 data: 数据段，长度 0~256
    返回     : 完整的帧字节串，长度 = 5 + len(data) + 4
    """
    body = MAGIC + bytes([cmd]) + struct.pack("<H", len(data)) + data
    # struct.pack("<H", n) = 把 n 打包成 2 字节小端（低字节在前，和高低地址顺序一致）
    # struct.pack("<I", n) = 把 n 打包成 4 字节小端
    return body + struct.pack("<I", crc32(body))


def split_frames(fw):
    """把整个固件切成若干块，每块套一个数据帧。

    参数 fw: 整个 bin 文件的字节串
    返回   : 帧列表，最后一个可能不满 256 字节
    """
    frames = []
    for off in range(0, len(fw), CHUNK):      # off 是一块的首地址，每次前进 256
        frames.append(build_frame(CMD_DATA, fw[off:off + CHUNK]))
    return frames


def split_frames_dry(fw):
    """只打包不发送：把每帧再拆开，看能不能原样拼回整个固件。"""
    frames = split_frames(fw)
    rebuilt = b""
    total = 0
    for i, f in enumerate(frames):
        assert f[0] == 0x55 and f[1] == 0xAA, "第 %d 帧帧头不对" % i
        ln = f[3] | (f[4] << 8)                       # 长度：低字节在前
        data = f[5:5 + ln]                            # 数据段
        crc_in_frame = struct.unpack("<I", f[5 + ln:9 + ln])[0]   # 帧尾带的指纹
        assert crc_in_frame == crc32(f[:5 + ln]), "第 %d 帧 CRC 不自洽" % i
        rebuilt += data
        total += len(f)

    print("固件大小   : %d 字节" % len(fw))
    print("切成块数   : %d 块（每块最多 %d 字节）" % (len(frames), CHUNK))
    print("最后一帧   : %d 字节（含 5 头 + 4 校验）" % len(frames[-1]))
    print("帧字节总计 : %d 字节" % total)
    print("还原一致   : %s" % ("是" if rebuilt == fw else "否 —— 切块有损，必须修"))
    print("原文 md5   : %s" % hashlib.md5(fw).hexdigest())
    print("还原 md5   : %s" % hashlib.md5(rebuilt).hexdigest())
    return rebuilt == fw


def wait_reply(port, timeout=1.0):
    """等一行回复。boot 回的每一句都以 \\r\\n 结尾，所以读到换行就算收到完整一句。

    参数 port   : 已打开的串口对象
    参数 timeout: 最多等几秒，超时返回空串
    返回        : 去掉首尾空白的字符串，例如 'OK' 或 'CRC FAIL'
    """
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        buf += port.read(64)
        if b"\n" in buf:
            break
    return buf.decode("utf-8", "replace").strip()


def send_frames(port_name, frames, timeout=1.0, retry=3, quiet=False):
    """逐帧发出去，每帧都要等到 OK 才发下一帧。

    参数 port_name: 上位机占用的串口，例如 COM2
    参数 frames   : split_frames() 产出的帧列表
    参数 timeout  : 单帧等回复的超时（秒），超时视为失败
    参数 retry    : 单帧最多试几次，用完了就整体判定升级失败
    参数 quiet    : True = 只打印异常，不刷进度
    返回          : True = 全部帧确认成功；False = 有帧用完重试次数
    """
    port = serial.Serial(port_name, 115200, timeout=0.05)
    total = len(frames)
    resent = 0
    t0 = time.time()

    try:
        for i, fr in enumerate(frames, 1):
            done = False
            for attempt in range(1, retry + 1):
                port.reset_input_buffer()      # 丢掉上一次残留，避免读串了
                port.write(fr)                 # 一帧整块写出去
                port.flush()                   # 等驱动真正发完再往下
                reply = wait_reply(port, timeout)

                if reply == "OK":
                    done = True
                    break

                resent += 1
                print("\n  第 %d 帧第 %d 次没通过（收到 %r），重发" % (i, attempt, reply))

            if not done:
                print("\n第 %d 帧 %d 次都没成功，升级中止" % (i, retry))
                return False

            if not quiet:
                rate = i / max(time.time() - t0, 1e-6)
                print("\r  已确认 %d/%d 帧  %.0f 帧/秒" % (i, total, rate), end="")
    finally:
        port.close()

    dt = time.time() - t0
    print("\r  已确认 %d/%d 帧  用时 %.2f 秒，%d 次重发，%.1f KB/s"
          % (total, total, dt, resent, sum(len(f) for f in frames) / dt / 1024))
    return True


def main():
    ap = argparse.ArgumentParser(description="Bootloader 上位机")
    ap.add_argument("bin", help="要升级的固件文件（.bin）")
    ap.add_argument("--dry", action="store_true", help="只打包自测，不开串口")
    ap.add_argument("--port", default="COM3", help="串口号，默认 COM3")
    ap.add_argument("--timeout", type=float, default=1.0, help="单帧等回复超时（秒）")
    ap.add_argument("--retry", type=int, default=3, help="单帧最多试几次")
    a = ap.parse_args()

    with open(a.bin, "rb") as f:
        fw = f.read()
    print("读入 %s，%d 字节" % (a.bin, len(fw)))
    print("-" * 52)

    if a.dry:
        ok = split_frames_dry(fw)
        return 0 if ok else 1

    frames = split_frames(fw)
    print("切成 %d 帧，开始发送到 %s" % (len(frames), a.port))
    ok = send_frames(a.port, frames, a.timeout, a.retry)
    print("结果：%s" % ("全部确认，链路通过" if ok else "失败"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
