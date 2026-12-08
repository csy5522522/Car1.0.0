"""Read-only V3 chassis snapshot. Sends only 01, 37, 0E, 3C and 3B queries."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import struct

from chassis_test import Chassis, BAUD_RATE, make_frame


class QueryOnlyPort:
    """Reject all writes except the five documented empty query frames."""

    def __init__(self, port):
        self.serial = port
        self.port = port.port
        self.received_count = 0
        self.received_tail = bytearray()

    @property
    def in_waiting(self):
        return self.serial.in_waiting

    def read(self, size):
        data = self.serial.read(size)
        self.received_count += len(data)
        self.received_tail.extend(data)
        del self.received_tail[:-256]
        return data

    def write(self, data):
        if data not in tuple(make_frame(c) for c in (0x01, 0x37, 0x0E, 0x3C, 0x3B)):
            raise RuntimeError("Blocked a non-query serial write.")
        return self.serial.write(data)


def read_snapshot(port):
    chassis = Chassis(port)
    replies = {}
    for command, size in ((0x01, 28), (0x37, 22), (0x0E, 95), (0x3C, 59), (0x3B, 54)):
        replies[command] = chassis.request(command, reply_size=size)
        print(f"Query {command:02X}: OK ({size} bytes)", flush=True)
        if command == 0x01 and replies[command][2] != 3:
            raise RuntimeError("Unsupported protocol version; no further queries sent.")

    info, ability, mapping, limits, status = (replies[c] for c in (0x01, 0x37, 0x0E, 0x3C, 0x3B))
    flags = struct.unpack_from("<H", status, 6)[0]
    features = struct.unpack_from("<I", ability, 18)[0]
    motor_directions = struct.unpack_from("<4b", mapping, 23)
    encoder_directions = struct.unpack_from("<4b", mapping, 31)
    wheels = []
    for i, name in enumerate(("FL", "FR", "RL", "RR")):
        wheels.append({
            "wheel": name,
            "motor_index": mapping[19 + i],
            "motor_direction": motor_directions[i],
            "encoder_index": mapping[27 + i],
            "encoder_direction": encoder_directions[i],
        })
    return {
        "read_at_utc": datetime.now(timezone.utc).isoformat(),
        "port": port.port,
        "read_only": True,
        "protocol": info[2],
        "firmware": ".".join(map(str, info[3:6])),
        "wheel_count": info[6],
        "flash_valid": bool(info[7]),
        "build_date": struct.unpack_from("<I", info, 20)[0],
        "features_hex": f"0x{features:08X}",
        "full_task_supported": bool(features & (1 << 8)),
        "dual_uart_control_supported": bool(features & (1 << 10)),
        "geometry_mm": dict(zip(("wheel_radius", "wheelbase", "track_width"),
                                (v / 10 for v in struct.unpack_from("<III", mapping, 2)))),
        "mecanum_layout": mapping[18],
        "counts_per_revolution": struct.unpack_from("<I", mapping, 91)[0],
        "wheels": wheels,
        "ram_confirmed": limits[2],
        "ram_revision": struct.unpack_from("<I", limits, 55)[0],
        "linear_speed_limit_mm_s": struct.unpack_from("<I", limits, 3)[0] / 10,
        "angular_speed_limit_deg_s": struct.unpack_from("<I", limits, 15)[0] / 100,
        "wheel_speed_limit_rpm": struct.unpack_from("<I", limits, 43)[0] / 100,
        "status_flags_hex": f"0x{flags:04X}",
        "drive_enabled": bool(flags & 1),
        "status_vm_flag": bool(flags & (1 << 1)),
        "status_ram_modified": bool(flags & (1 << 3)),
        "status_flash_valid": bool(flags & (1 << 4)),
        "status_velocity_lease_expired": bool(flags & (1 << 7)),
        "safety_fault": bool(flags & (1 << 8)),
        "status_ram_confirmed": bool(flags & (1 << 9)),
        "control_mode": status[8],
        "motion_authorization_owner": status[13],
        "velocity_protocol_units": list(struct.unpack_from("<iii", status, 14)),
        "raw_query_replies": {f"{c:02X}": r.hex(" ") for c, r in replies.items()},
        "physical_wiring_verified": False,
        "note": "Current device readback. Does not verify physical wiring, motor motion, or wheel PID gains.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--baud", type=int, default=BAUD_RATE, help="底盘业务口的实际波特率")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        import serial
    except ModuleNotFoundError:
        parser.exit(1, "缺少 pyserial，请先安装 requirements-diagnostics.txt。\n")
    trace = None
    try:
        port = serial.Serial(port=None, baudrate=args.baud, timeout=0.01, write_timeout=0.08)
        port.port = args.port
        port.dtr = False
        port.rts = False
        with port:
            port.reset_input_buffer()
            trace = QueryOnlyPort(port)
            snapshot = read_snapshot(trace)
        result = json.dumps(snapshot, indent=2, ensure_ascii=False)
        print(result)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(result + "\n", encoding="utf-8")
            print(f"Saved: {args.output}")
    except (OSError, RuntimeError) as error:
        if trace is not None:
            print(f"Received bytes: {trace.received_count}; tail: {trace.received_tail.hex(' ')}", flush=True)
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
