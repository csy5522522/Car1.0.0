"""创源启明 V3 底盘串口试车。默认只读，使用 --jog 并确认后低速点动。"""

import argparse
from binascii import crc_hqx
import struct
import sys
import time


HEADER = b"\xA5\x5A"
BAUD_RATE = 500_000
BUSINESS_BAUD_RATES = (115_200, BAUD_RATE)
JOG_SPEED = 500  # 0.1 mm/s per count, so this is 50 mm/s.
JOG_LEASE_MS = 150


def make_frame(command, data=b""):
    body = struct.pack("<BH", command, len(data)) + data
    return HEADER + body + struct.pack("<H", crc_hqx(body, 0xFFFF))


class Chassis:
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()

    def request(self, command, data=b"", *, reply_size=2, timeout=0.5):
        frame = make_frame(command, data)
        if self.port.write(frame) != len(frame):
            raise RuntimeError(f"命令 {command:02X} 写入不完整，执行结果未知。")

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.buffer.extend(self.port.read(self.port.in_waiting or 1))
            while len(self.buffer) >= 7:
                start = self.buffer.find(HEADER)
                if start < 0:
                    del self.buffer[:-1]
                    break
                del self.buffer[:start]
                if len(self.buffer) < 7:
                    break

                reply_command, size = struct.unpack_from("<BH", self.buffer, 2)
                if size > 256:
                    del self.buffer[0]
                    continue
                frame_size = size + 7
                if len(self.buffer) < frame_size:
                    break
                crc = struct.unpack_from("<H", self.buffer, frame_size - 2)[0]
                if crc_hqx(self.buffer[2:frame_size - 2], 0xFFFF) != crc:
                    del self.buffer[0]
                    continue

                reply = bytes(self.buffer[5:frame_size - 2])
                del self.buffer[:frame_size]
                if reply_command == 0x91 and command == 0x10 and reply:
                    if reply[0] in (0x02, 0x03, 0x04, 0x05, 0x06, 0x09, 0x10):
                        raise RuntimeError(f"点动时收到停车或故障事件 91/{reply[0]:02X}。")
                if reply_command != command:
                    continue
                if len(reply) >= 2 and reply[0] == 1:
                    raise RuntimeError(f"底盘拒绝命令 {command:02X}，原因码 {reply[1]:02X}。")
                if len(reply) != reply_size or reply[:2] != b"\0\0":
                    raise RuntimeError(f"命令 {command:02X} 的应答格式异常。")
                return reply

        raise RuntimeError(f"等待命令 {command:02X} 应答超时，结果未知。")

    def status(self):
        reply = self.request(0x3B, reply_size=54)
        flags = struct.unpack_from("<H", reply, 6)[0]
        speeds = struct.unpack_from("<iii", reply, 14)
        return flags, speeds

    def jog(self, angle_limit):
        try:
            self.request(0x0F, struct.pack("<BII", 1, JOG_SPEED, angle_limit))
            flags, _ = self.status()
            if not flags & 1 or flags & (1 << 8):
                raise RuntimeError("底盘未成功使能或报告了安全故障。")

            speed = struct.pack("<iiiI", JOG_SPEED, 0, 0, JOG_LEASE_MS)
            for _ in range(6):
                sent_at = time.monotonic()
                self.request(0x10, speed, timeout=0.08)
                delay = 0.05 - (time.monotonic() - sent_at)
                if delay > 0:
                    time.sleep(delay)
        finally:
            try:
                self.request(0x06)
            except (RuntimeError, OSError) as error:
                print(f"STOP 未获确认，请立即切断电机动力。{error}", file=sys.stderr)
                raise


def run(port, jog):
    chassis = Chassis(port)
    info = chassis.request(0x01, reply_size=28)
    version = ".".join(map(str, info[3:6]))
    print(f"协议 V{info[2]}，底盘固件 {version}，轮数 {info[6]}。")
    if info[2] != 3:
        raise RuntimeError("本脚本仅支持创源启明 V3 协议。")
    chassis.request(0x37, reply_size=22)
    chassis.request(0x0E, reply_size=95)
    limits = chassis.request(0x3C, reply_size=59)
    linear_limit = struct.unpack_from("<I", limits, 3)[0]
    angle_limit = min(500, struct.unpack_from("<I", limits, 15)[0])
    flags, _ = chassis.status()
    print(f"RAM 参数{'已确认' if limits[2] == 1 else '未确认'}，线速上限 {linear_limit / 10:g} mm/s，状态 0x{flags:04X}。")
    if not jog:
        return
    if limits[2] != 1 or linear_limit < JOG_SPEED or angle_limit == 0:
        raise RuntimeError("当前底盘参数未确认，或限制不允许本次 50 mm/s 点动。")
    if input("确认车身已固定架空、人员远离轮子且可立即切断动力后，输入 YES：").strip() != "YES":
        return

    flags, speeds = chassis.status()
    if flags & 1 or flags & (1 << 8) or any(speeds):
        raise RuntimeError("点动前需要底盘停稳、驱动已禁用且无安全故障。")
    chassis.jog(angle_limit)
    flags, speeds = chassis.status()
    if flags & 1:
        raise RuntimeError("STOP 已应答，但仍报告驱动使能，请切断动力检查。")
    print(f"STOP 已应答，驱动已禁用。速度反馈（协议单位）{speeds}，请现场确认车轮停稳。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="例如 COM5 或 /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, choices=BUSINESS_BAUD_RATES, default=BAUD_RATE,
                        help="USART1 业务串口的实测波特率，默认 500000")
    parser.add_argument("--jog", action="store_true", help="人工确认后，短时测试车体 +X")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, "请先运行 python -m pip install pyserial\n")

    try:
        with serial.Serial(args.port, args.baud, timeout=0.01, write_timeout=0.08) as port:
            port.reset_input_buffer()
            run(port, args.jog)
    except KeyboardInterrupt:
        parser.exit(130, "测试已中断，请现场确认车轮停稳。\n")
    except (RuntimeError, OSError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
