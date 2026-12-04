# -*- coding: utf-8 -*-
"""ota_tool.py —— F407 A/B 蓝牙 OTA 上位机

两种通道共用同一个串口：
  · 二进制帧：A5 5A | cmd | seq | len(2) | payload | crc16(2)   —— 用于 OTA
  · 纯文本  ：ping / stat / ota / rollback ...                  —— 用于调试控制

用法：
    pip install pyserial

    python ota_tool.py --list
    python ota_tool.py --scan
    python ota_tool.py --port COM26 info
    python ota_tool.py --port COM26 cmd ping              # 发一条文本命令
    python ota_tool.py --port COM26 shell                 # 交互模式（推荐）
    python ota_tool.py --port COM26 send --bin-a app_a.bin --bin-b app_b.bin
"""

import argparse
import struct
import sys
import time
import zlib

try:
    import serial
    from serial.tools import list_ports
    SERIAL_OK = True
except Exception:
    serial = None
    list_ports = None
    SERIAL_OK = False

HEAD = b"\xA5\x5A"
CMD_START, CMD_DATA, CMD_FINISH, CMD_ABORT, CMD_INFO = 0x01, 0x02, 0x03, 0x04, 0x05
ACK_MASK = 0x80
CHUNK = 128


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd, seq, payload=b""):
    body = struct.pack("<BBH", cmd, seq & 0xFF, len(payload)) + payload
    return HEAD + body + struct.pack("<H", crc16(body))


class Link:
    def __init__(self, port, baud, timeout=1.0):
        self.ser = serial.Serial(port, baud, timeout=timeout, write_timeout=2.0)
        self.buf = bytearray()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # ---------------- 二进制帧 ----------------

    def _read_frame(self, timeout):
        deadline = time.time() + timeout
        while time.time() < deadline:
            data = self.ser.read(1)
            if not data:
                continue
            self.buf += data
            while len(self.buf) >= 2 and self.buf[:2] != HEAD:
                del self.buf[0]
            if len(self.buf) < 6:
                continue
            ln = self.buf[4] | (self.buf[5] << 8)
            if ln > 200:
                del self.buf[0]
                continue
            if len(self.buf) < 6 + ln + 2:
                continue
            frame = bytes(self.buf[:6 + ln + 2])
            del self.buf[:len(frame)]
            body = frame[2:6 + ln]
            crc = frame[6 + ln] | (frame[7 + ln] << 8)
            if crc != crc16(body):
                continue
            return frame[2], frame[3], frame[6:6 + ln]
        return None

    def request(self, cmd, seq, payload=b"", timeout=6.0, retries=5):
        for attempt in range(retries):
            try:
                self.ser.write(build_frame(cmd, seq, payload))
                self.ser.flush()
            except Exception as e:
                print("  写串口失败：%s" % e)
                return None
            got = self._read_frame(timeout)
            if got is None:
                print("  timeout (%d/%d)" % (attempt + 1, retries))
                continue
            rcmd, rseq, rpl = got
            if rcmd != (cmd | ACK_MASK) or rseq != (seq & 0xFF):
                print("  非预期应答 cmd=0x%02X seq=%d" % (rcmd, rseq))
                continue
            return rpl
        return None

    # ---------------- 文本命令 ----------------

    def send_text(self, text, wait=1.0):
        """发一行文本，收集 wait 秒内的回复"""
        self.buf.clear()
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        try:
            self.ser.write((text + "\r\n").encode("ascii", "ignore"))
            self.ser.flush()
        except Exception as e:
            return "写串口失败：%s" % e

        out = bytearray()
        deadline = time.time() + wait
        while time.time() < deadline:
            chunk = self.ser.read(64)
            if chunk:
                out += chunk
                deadline = time.time() + 0.25     # 有数据就再等一小会儿
        if not out:
            return ""
        return out.decode("utf-8", "replace").strip()


def open_link(port, baud, attempts=6, delay=1.5):
    """蓝牙串口打开常抛"信号灯超时"(OS error 22)，多重试几次"""
    last = None
    for i in range(attempts):
        try:
            link = Link(port, baud, timeout=1.0)
            if i > 0:
                print("  第 %d 次尝试打开 %s 成功" % (i + 1, port))
            return link
        except Exception as e:
            last = e
            print("  打开 %s 失败（第 %d/%d 次）：%s" % (port, i + 1, attempts, e))
            time.sleep(delay)
    raise last


def cmd_info(link):
    pl = link.request(CMD_INFO, 0, timeout=6.0, retries=5)
    if pl is None or len(pl) < 2:
        print("INFO 无应答（设备没在跑 / 端口不对 / 蓝牙未连接）")
        return None

    err, sid = pl[0], pl[1]
    if err:
        print("INFO err=%d" % err)
        return None

    slot = "B" if (sid & 0x7F) == 0xB1 else "A"
    if len(pl) >= 10:
        gen = struct.unpack("<I", pl[2:6])[0]
        ver = struct.unpack("<I", pl[6:10])[0]
        print("当前槽=%s%s  generation=%d  version=%d"
              % (slot, " (无镜像头)" if sid & 0x80 else "", gen, ver))
        return slot, gen, ver

    print("当前槽=%s（Bootloader 应答）" % slot)
    return slot, 0, 0


def cmd_send(link, path, version):
    try:
        data = open(path, "rb").read()
    except Exception as e:
        print("读取固件失败：%s" % e)
        return False

    pad = (-len(data)) % 4
    if pad:
        data += b"\xFF" * pad
    total = len(data)
    crc = zlib.crc32(data) & 0xFFFFFFFF
    print("固件 %s：%d 字节，CRC32=0x%08X" % (path, total, crc))

    print("① 请求 App 进入升级模式...")
    pl = link.request(CMD_START, 0, timeout=6.0, retries=3)
    if pl is None:
        print("   App 无应答（可能已在 Bootloader），继续")
    else:
        print("   App 已应答，等待复位进 Bootloader...")
        time.sleep(3.0)

    print("② Bootloader 擦除目标槽，请稍候...")
    pl = None
    for _ in range(5):
        pl = link.request(CMD_START, 0, timeout=30.0, retries=1)
        if pl is not None and len(pl) >= 1 and pl[0] == 0:
            break
        time.sleep(0.5)
    if pl is None or pl[0] != 0:
        print("Bootloader 无应答或擦除失败")
        return False

    tgt = "B" if (len(pl) >= 2 and pl[1] == 0xB1) else "A"
    print("   擦除完成，目标槽 = %s，开始传输（%d 包）..."
          % (tgt, (total + CHUNK - 1) // CHUNK))

    t0 = time.time()
    for i, off in enumerate(range(0, total, CHUNK)):
        seq = i & 0xFF
        pl = link.request(CMD_DATA, seq, data[off:off + CHUNK], timeout=6.0, retries=5)
        if pl is None or len(pl) < 1 or pl[0] != 0:
            print("第 %d 包失败，中止" % i)
            link.request(CMD_ABORT, 0, timeout=3.0, retries=1)
            return False
        if (i + 1) % 32 == 0 or off + CHUNK >= total:
            pct = min(100, int((off + CHUNK) * 100 / total))
            print("  %3d%%  %d/%d  %.1fs" % (pct, off + CHUNK, total, time.time() - t0))

    print("③ 提交校验...")
    pl = link.request(CMD_FINISH, 0,
                      struct.pack("<III", total, crc, version),
                      timeout=15.0, retries=3)
    if pl is None or len(pl) < 1 or pl[0] != 0:
        print("FINISH 失败（err=%s）" % (pl[0] if pl else "timeout"))
        return False

    print("升级完成，设备正在复位...")
    time.sleep(2.0)
    return True


def send_auto(link, bin_a, bin_b, version):
    """问设备当前在哪个槽，自动发另一个槽的固件"""
    info = cmd_info(link)
    if info is None:
        print("拿不到当前槽位，无法自动选择固件")
        return False
    active = info[0]
    path = bin_b if active == "A" else bin_a
    print("当前在 %s 槽 -> 发送 %s" % (active, path))
    return cmd_send(link, path, version)


def cmd_scan(baud):
    if not SERIAL_OK:
        print("缺少 pyserial: pip install pyserial")
        return
    ports = list(list_ports.comports())
    if not ports:
        print("没有可用串口")
        return

    print("扫描 %d 个串口（每个最多等 2.5 秒）...\n" % len(ports))
    found = []
    for p in ports:
        name = p.device
        try:
            ser = serial.Serial(name, baud, timeout=0.3, write_timeout=1.0)
        except Exception as e:
            print("  %-8s 打不开（%s）" % (name, type(e).__name__))
            continue
        try:
            ser.write(build_frame(CMD_INFO, 0xEE))
            ser.flush()
            buf = bytearray()
            t0 = time.time()
            while time.time() - t0 < 2.5:
                chunk = ser.read(64)
                if chunk:
                    buf += chunk
                if HEAD in buf:
                    break
            if HEAD in buf:
                print("  %-8s <<< 有设备应答！  %s" % (name, p.description))
                found.append(name)
            else:
                print("  %-8s 无应答" % name)
        except Exception as e:
            print("  %-8s 通讯异常（%s）" % (name, type(e).__name__))
        finally:
            try:
                ser.close()
            except Exception:
                pass

    print()
    if found:
        print("用这个命令继续： python tools\\ota_tool.py --port %s info" % found[0])
    else:
        print("没有设备应答。检查：HC-05 是否已连接（LED 双闪）、MCU 是否在跑")


HELP = """\
  info                    查询当前槽/代数/版本（二进制帧）
  send [bin]              升级；不带参数则按 --bin-a/--bin-b 自动选槽
  ping                    链路测试 -> PONG
  stat                    完整状态
  pos                     球位置/速度/误差
  start | stop            启动/停止控制
  reset                   清故障
  tz <0-319> | tz off     改目标点 / 交还相机
  ota                     请求升级（设备复位进 Bootloader）
  rollback                回滚到另一个槽
  reboot                  软复位
  help | quit
"""


def shell(link, bin_a, bin_b, version):
    print("\n已连接。输入 help 看命令\n")
    while True:
        try:
            line = input("ota> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue

        parts = line.split()
        cmd = parts[0].lower()

        if cmd in ("quit", "exit", "q"):
            break
        elif cmd == "help":
            print(HELP)
        elif cmd == "info":
            cmd_info(link)
        elif cmd == "send":
            if len(parts) >= 2:
                cmd_send(link, parts[1], version)
            elif bin_a and bin_b:
                send_auto(link, bin_a, bin_b, version)
            else:
                print("用法： send <bin>   或启动时给 --bin-a/--bin-b 自动选槽")
        else:
            reply = link.send_text(line, wait=1.0)
            print(reply if reply else "（无回复）")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="串口，例如 COM26")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--list", action="store_true", help="列出串口")
    ap.add_argument("--scan", action="store_true", help="扫描所有串口找设备")
    ap.add_argument("--version", type=int, default=2)
    ap.add_argument("--bin-a", help="A 槽固件（链接在 0x08008080）")
    ap.add_argument("--bin-b", help="B 槽固件（链接在 0x08020080）")
    ap.add_argument("action", nargs="?", choices=["info", "send", "shell", "cmd"])
    ap.add_argument("rest", nargs="*", help="send 的 bin 路径 / cmd 的文本命令")
    args = ap.parse_args()

    if args.list:
        if not SERIAL_OK:
            print("缺少 pyserial: pip install pyserial")
            return
        for p in list_ports.comports():
            print("%s  %s" % (p.device, p.description))
        return

    if args.scan:
        cmd_scan(args.baud)
        return

    if not args.port or not args.action:
        ap.print_help()
        return

    if not SERIAL_OK:
        print("缺少 pyserial: pip install pyserial")
        return

    try:
        link = open_link(args.port, args.baud)
    except Exception as e:
        print("打开 %s 失败：%s" % (args.port, e))
        print("用 --scan 自动找口，或 --list 看有哪些口")
        return

    try:
        if args.action == "shell":
            shell(link, args.bin_a, args.bin_b, args.version)

        elif args.action == "info":
            cmd_info(link)

        elif args.action == "cmd":
            if not args.rest:
                print("用法： --port COMx cmd <文本命令>")
                return
            text = " ".join(args.rest)
            reply = link.send_text(text, wait=1.5)
            print(reply if reply else "（无回复）")

        else:  # send
            if args.rest:
                cmd_send(link, args.rest[0], args.version)
            elif args.bin_a and args.bin_b:
                send_auto(link, args.bin_a, args.bin_b, args.version)
            else:
                print("用法： send <bin>   或 send --bin-a A.bin --bin-b B.bin")
    finally:
        link.close()


if __name__ == "__main__":
    main()
