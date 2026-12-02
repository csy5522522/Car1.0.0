"""通过功能板 CN6 SWD 导出 KEY2 扫描日志；保持目标运行。"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from zlib import crc32

from read_trial_log import read_exact


PROBE = "132004250300"
UID = "3F0035000751373337343835"
BASE, SLOT_BYTES, SLOT_COUNT = 0x0807C000, 512, 32
ROTATION_ADDRESS = 0x0800C000
ROTATION_MARKER = bytes.fromhex("FE 4B 45 59 32 2D 4C 4F 47 2D 52 4F 54 41 54 45 "
                                "01 07 20 02 4B 32 A9 56 3C C3 5A A5 66 99 F0 FE")
SIGNATURE = bytes((0xFE,)) + b"K21"
EVENT = struct.Struct("<IiBHB")
SCAN = struct.Struct("<IHHhh8B")
OBSTACLE = struct.Struct("<hhBBBH")
FINAL = struct.Struct("<Iiii7Bb")
UNKNOWN_POSITION = -(1 << 31)
STAGES = ("", "舵机准备", "开始伸出", "到达伸出位", "开始扫场", "扫场返回", "恢复力矩", "恢复力矩返回",
          "开始收回", "收回到位", "收回失败", "KEY1 行车前扫场", "伸出前检查雷达空闲", "伸出位已稳定",
          "重新伸出前的归位实读")
OUTCOMES = ("成功", "按键中止", "舵机故障", "雷达故障", "力矩恢复故障", "日志写入故障", "收回故障")
SERVO_ERRORS = ("正常", "按键中止", "等底盘应答超时", "底盘拒绝命令", "应答字段异常", "等舵机完成超时",
                "舵机返回失败", "初始位置超出行程", "位置读回超差", "力矩状态不符", "底盘协议版本不符",
                "底盘使能、运动或报警", "未确认伸出", "伸出位持续稳定超时")
RADAR_ERRORS = ("正常", "按键中止", "雷达忙", "UART错误", "查询超时", "雷达版本不符", "位姿未通过校验",
                "雷达拒绝命令", "雷达报告故障", "扫描无进展", "扫描超时", "障碍物回包无效",
                "雷达停止未获确认", "参数无效")


def named(code, names):
    return {"code": code, "name": names[code] if code < len(names) else "未知"}


def decode_slot(data):
    record = {"stages": []}
    start, inverted = struct.unpack_from("<II", data, 4)
    if start ^ inverted == 0xFFFFFFFF:
        record["start_uptime_ms"] = start
    else:
        record["header_error"] = "起始时间未完整提交"

    for i in range(12):
        offset = 12 + i * EVENT.size
        raw = data[offset:offset + EVENT.size]
        if raw == b"\xff" * EVENT.size:
            continue
        tick, value, stage, checksum, marker = EVENT.unpack(raw)
        if marker == 0x5A and (crc32(raw[:9]) & 0xFFFF) == checksum:
            record["stages"].append({"uptime_ms": tick, "stage": named(stage, STAGES), "value": value})
        else:
            record["stages"].append({"event_slot": i + 1, "state": "未完整提交"})

    if data[444:448] == b"SCAN":
        seq, detail, heading, x, y, zone, major, minor, laps, count, stop, error, remote = SCAN.unpack_from(data, 160)
        end = 160 + SCAN.size + count * OBSTACLE.size
        if count <= 25 and crc32(data[160:end]) == struct.unpack_from("<I", data, 440)[0]:
            obs = []
            for i in range(count):
                ox, oy, grid, hits, confidence, points = OBSTACLE.unpack_from(data, 160 + SCAN.size + i * OBSTACLE.size)
                obs.append({"x_mm": ox, "y_mm": oy, "grid": grid, "frame_hits": hits,
                            "confidence": confidence, "point_count": points})
            valid = error == 0 and stop == 1 and laps == 14
            record["radar"] = {
                "error": named(error, RADAR_ERRORS), "remote_code": remote, "detail": detail, "firmware_major": major,
                "firmware_minor": minor, "zone": zone,
                "reported_pose": {"x_mm": x, "y_mm": y, "heading_deg": heading / 64} if zone else None,
                "scan_sequence": seq, "laps": laps, "stop_confirmed": bool(stop),
                "result_valid": valid, "obstacle_count": count if valid else None, "obstacles": obs,
            }
        else:
            record["scan_error"] = "扫描记录长度或 CRC 错误"
    elif data[160:448] != b"\xff" * 288:
        record["scan_error"] = "扫描记录未完整提交"

    if data[508:512] != b"DONE":
        record["state"] = "未完成"
        return record
    if crc32(data[448:448 + FINAL.size]) != struct.unpack_from("<I", data, 504)[0]:
        record["state"] = "最终状态 CRC 错误"
        return record
    tick, initial, extended, final, outcome, err, restore, command, reason, rcmd, rreason, torque = FINAL.unpack_from(data, 448)
    record.update({
        "state": "已完成", "outcome": named(outcome, OUTCOMES), "end_uptime_ms": tick,
        "servo": {"initial_position": None if initial == UNKNOWN_POSITION else initial,
                  "extended_position": None if extended == UNKNOWN_POSITION else extended,
                  "final_position": None if final == UNKNOWN_POSITION else final,
                  "initial_torque": None if torque < 0 else bool(torque),
                  "failure": named(err, SERVO_ERRORS), "failed_command": command, "device_reason": reason,
                  "restore_failure": named(restore, SERVO_ERRORS), "restore_command": rcmd, "restore_reason": rreason},
    })
    if "start_uptime_ms" in record:
        record["duration_ms"] = (tick - record["start_uptime_ms"]) & 0xFFFFFFFF
    return record


def torn_signature(data):
    if data[0] != SIGNATURE[0]:
        return False
    for index, value in enumerate(SIGNATURE[1:], 1):
        if data[index] != value:
            return (data[index] & value) == value and all(b == 255 for b in data[index + 1:])
    return False


def decode(region):
    if len(region) != SLOT_BYTES * SLOT_COUNT:
        raise ValueError("日志区长度须为 16 KiB")
    records, free, appendable = [], 0, True
    for i in range(SLOT_COUNT):
        block = region[i * SLOT_BYTES:(i + 1) * SLOT_BYTES]
        if block == b"\xff" * SLOT_BYTES:
            free += 1
            continue
        if free:
            appendable = False
        if block.startswith(SIGNATURE):
            record = decode_slot(block)
            if any(block[a:b] != b"\xff" * (b - a) for a, b in ((156, 160), (405, 440), (472, 504))):
                record["storage_warning"] = "记录保留区含有未知数据，自动清理会停止"
                appendable = False
        elif torn_signature(block):
            record = {"state": "记录头未完整提交"}
        else:
            record = {"state": "存在未知数据"}
            appendable = False
        records.append({"slot": i + 1, **record})
    return {"log_address": f"0x{BASE:08X}", "capacity": SLOT_COUNT, "blank_slots": free,
            "remaining_scans": free if appendable else 0, "records": records}


def batch_edges(mem):
    return (read_exact(mem, ROTATION_ADDRESS, len(ROTATION_MARKER)),
            read_exact(mem, BASE, 12),
            read_exact(mem, BASE + (SLOT_COUNT - 1) * SLOT_BYTES, 12))


def read_batch(mem):
    total = SLOT_COUNT * SLOT_BYTES
    for _ in range(3):
        before = batch_edges(mem)
        region = b"".join(read_exact(mem, BASE + off, 32) for off in range(0, total, 32))
        if before != batch_edges(mem):
            continue
        marker, first, last = before
        last_offset = total - SLOT_BYTES
        if region[:12] != first or region[last_offset:last_offset + 12] != last:
            continue
        result = decode(region)
        if (marker != b"\xff" * len(marker)
                and all((actual & expected) == expected for actual, expected in zip(marker, ROTATION_MARKER))):
            result["batch_status"] = "检测到换批标记，以下为换批期间仍可读取的记录"
        return result
    raise RuntimeError("读取期间日志批次发生变化，请等本次 KEY2 动作结束后再次导出")


def read_key1_ram(mem, elf_path):
    from elftools.elf.elffile import ELFFile
    from read_trial_log import SRAM_START, SRAM_END, load_image, verify_image

    _, segments, _ = load_image(elf_path)
    with elf_path.open("rb") as stream:
        symbols = ELFFile(stream).get_section_by_name(".symtab").get_symbol_by_name("key1_ram_scan")
        if not symbols or len(symbols) != 1 or symbols[0]["st_size"] != SLOT_BYTES:
            raise ValueError("所选 ELF 不含 KEY1 内存扫描记录")
        address = symbols[0]["st_value"]
    if not SRAM_START <= address <= SRAM_END - SLOT_BYTES:
        raise ValueError("KEY1 内存扫描记录地址越界")
    verify_image(mem, segments)
    for _ in range(3):
        data = read_exact(mem, address, SLOT_BYTES)
        if data == read_exact(mem, address, SLOT_BYTES):
            return decode_slot(data) if data.startswith(SIGNATURE) else None
    raise RuntimeError("KEY1 扫描正在更新内存，请在车停稳后回读")


def snapshot(key1_elf=None):
    from pyocd.core.session import Session
    from pyocd.coresight.ap import AccessPort, APv1Address, MEM_AP
    from pyocd.probe.aggregator import DebugProbeAggregator
    from pyocd.probe.debug_probe import DebugProbe

    Session.get_current().options.set("cmsis_dap.prefer_v1", True)
    probes = [p for p in DebugProbeAggregator.get_all_connected_probes(PROBE) if p.unique_id == PROBE]
    if len(probes) != 1:
        raise RuntimeError(f"没有找到唯一匹配的功能板 CN6 探针 {PROBE}")
    probe = probes[0]
    probe.create_associated_board = lambda: None
    original_dir = Path.cwd()
    with TemporaryDirectory(prefix="key2-log-") as project_dir:
        try:
            session = Session(probe, auto_open=False, project_dir=project_dir, target_override="cortex_m",
                              no_config=True, frequency=100000)
            dp = session.target.dp
            probe.open()
            try:
                probe.set_clock(100000)
                dp.connect(DebugProbe.Protocol.SWD)
                try:
                    dp.power_up_debug()
                    mem = AccessPort.create(dp, APv1Address(0))
                    if not isinstance(mem, MEM_AP):
                        raise RuntimeError("功能板 AP0 未提供内存读访问")
                    device = struct.unpack("<I", read_exact(mem, 0xE0042000, 4))[0] & 0xFFF
                    size = struct.unpack("<H", read_exact(mem, 0x1FFF7A22, 2))[0]
                    uid = read_exact(mem, 0x1FFF7A10, 12).hex().upper()
                    if (device, size, uid) != (0x413, 512, UID):
                        raise RuntimeError(f"当前目标与功能板不匹配，器件 0x{device:03X}，Flash {size} KiB，UID {uid}")
                    batch = read_batch(mem)
                    if key1_elf is not None:
                        batch["key1_ram_scan"] = read_key1_ram(mem, key1_elf)
                finally:
                    probe.disconnect()
            finally:
                probe.close()
        finally:
            os.chdir(original_dir)
    return {"probe_id": PROBE, "target_uid": uid, **batch}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="保存 JSON 的路径，默认输出到终端")
    parser.add_argument("--dump", type=Path, help="离线读取已有的 16 KiB 日志区或 512 KiB 全 Flash 镜像")
    parser.add_argument("--key1-elf", type=Path, help="同时读出本次上电中 KEY1 最近一次写在 RAM 的扫描，需使用板上固件对应的 ELF")
    args = parser.parse_args()
    if args.key1_elf and args.dump:
        parser.error("--key1-elf 需要连接实车回读 RAM")
    elf = args.key1_elf.resolve() if args.key1_elf else None
    try:
        if args.dump:
            buf = args.dump.read_bytes()
            if len(buf) == 512 * 1024:
                buf = buf[-SLOT_BYTES * SLOT_COUNT:]
            result = {"dump": str(args.dump.resolve()), **decode(buf)}
        else:
            result = snapshot(elf)
        result["exported_utc"] = datetime.now(timezone.utc).isoformat()
        report = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
        if args.output:
            args.output.write_text(report, encoding="utf-8")
        else:
            print(report, end="")
    except (Exception, KeyboardInterrupt) as exc:
        parser.exit(1, f"读取 KEY2 日志失败：{type(exc).__name__} {exc}\n")


if __name__ == "__main__":
    main()
