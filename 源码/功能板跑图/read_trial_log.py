"""Read an F407 trial log over SWD without initializing, halting or resetting the core."""

import argparse
import hashlib
from io import BytesIO
import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import os
from time import sleep


FOLDER = Path(__file__).resolve().parent
DEFAULT_PROBE = "132004250300"
DEFAULT_UID = "47003F000350484655393920"
DEFAULT_ELF = (FOLDER / "build" / "auto_trial_115200_empty_imu_wheel_log"
               / "auto_trial_f407_115200_empty_imu_wheel_log.elf")
FLASH_START, FLASH_END = 0x08000000, 0x08080000
SRAM_START, SRAM_END = 0x20000000, 0x20020000
MAGIC, VERSION, CAPACITY = 0x544C4F47, 1, 128
WRITER_BUSY = 0x80000000
HEADER = struct.Struct("<IIII")
RECORD = struct.Struct("<IHHII")
LOG_SIZE = HEADER.size + CAPACITY * RECORD.size
EVENT_NAMES = {
    1: "启动快照", 2: "试跑模式", 3: "启动检查通过", 4: "启动条件未通过",
    5: "底盘 V3 应答", 6: "底盘 V3 拒绝", 7: "底盘 V3 超时", 8: "底盘 V3 应答长度异常",
    9: "SW5 中止底盘请求", 10: "底盘速度限制", 11: "底盘状态", 12: "底盘预检未通过",
    13: "开始雷达扫描", 14: "雷达结果", 15: "路径规划结果", 16: "出发前往路点",
    17: "已到达路点", 18: "路段中止", 19: "本次试跑结束", 20: "功能板核心故障",
    21: "陀螺仪状态", 22: "陀螺仪就绪", 23: "陀螺仪预检中止", 24: "速度指令",
    25: "轮口映射", 26: "轮端运行限制", 27: "KEY1 重新试跑", 28: "停车位姿误差",
    29: "停车驱动与平移反馈", 30: "停车判定与角速度", 31: "底盘安全与动作事件",
    32: "扫码结果或搜索位置", 33: "里程计中线对正", 34: "横移或绕行规划", 35: "行车净空不足后重规划",
    36: "KEY1 导航归零回读", 37: "保护原因与实测速度", 38: "保护判定位姿",
    39: "KEY1 雷达地图角度补偿",
}
GUARD_REASONS = {
    1: "车身超出场地边界", 2: "固定方块挡路", 3: "雷达障碍挡路",
    4: "首段车身越过起跑侧边线", 5: "首段前后偏离起跑线", 6: "首段向右越过终点容差",
    7: "航向超限", 8: "停稳后车身净空不足", 9: "停稳后到位误差超限",
    10: "行驶中驱动失能", 11: "速度租约失效", 12: "未检测到运动", 13: "底盘安全故障",
}
BOOT_FAILURES = {1: "未满足冷启动条件", 2: "调试器已接管", 3: "SW5 停止键触发"}
BASE_FAILURES = {
    1: "设备信息查询失败", 2: "底盘协议版本不符", 3: "底盘能力查询失败",
    4: "底盘布局不符", 5: "运动限制查询失败", 6: "RAM 未确认", 7: "速度超出当前限制",
    8: "底盘状态查询失败", 9: "底盘未停稳或驱动仍使能", 10: "测得起点发生变化",
    11: "底盘轮端限值、速度有效期或几何回读无效",
    12: "底盘 Flash 参数无效", 13: "底盘轮口映射或方向与本车试跑配置不符",
}
LEG_FAILURES = {
    1: "运动使能失败", 2: "运动反馈失败", 3: "使能已失效", 4: "速度租约已失效",
    5: "未检测到运动", 6: "离开场地范围", 7: "剩余轨迹净空不足", 8: "航向超出容差",
    9: "速度指令无有效应答", 10: "SW5 停止键触发", 11: "到达路点超时",
    12: "停车未得到确认", 13: "停止位姿超出容差", 14: "整车投影未进入终点区",
}
V3_REASONS = {
    0x03: "参数非法", 0x04: "未使能", 0x05: "忙或控制权冲突", 0x06: "Flash 操作失败",
    0x0A: "未确认地面安全条件", 0x0B: "控制模式不符", 0x0C: "航向数据无效或未对齐",
    0x0D: "尚未停稳", 0x20: "RAM 未确认", 0x21: "超过允许范围",
}
BASE_EVENTS = {
    0x01: "单轮测试完成", 0x02: "通信看门狗停车", 0x03: "STOP 已处理",
    0x04: "速度命令有效期超时，速度目标归零", 0x05: "轮端堵转", 0x06: "轮端反馈方向与目标相反",
    0x07: "旋转完成", 0x08: "旋转超时", 0x09: "航向 IMU 数据失效", 0x0A: "旋转残差异常",
    0x0B: "编码器位置动作到位", 0x0C: "编码器位置动作超时",
    0x0D: "目标点到位", 0x0E: "目标点动作超时", 0x0F: "目标点运动被中断",
    0x10: "编码器计数异常跳变", 0x11: "路径执行失败",
}
BASE_EVENT_WHEELS = {0: "FL 左前", 1: "FR 右前", 2: "RL 左后", 3: "RR 右后", 0xFF: "未指定单轮"}
IMU_FAILURES = {1: "0x49 查询失败", 2: "等待陀螺仪就绪超时", 3: "SW5 停止键触发",
                4: "0x11 导航归零未获确认", 5: "归零后未确认静止位姿", 6: "回读坐标或航向超出归零容差"}
STOP_CHECKS = {1: "首个反馈", 2: "连续确认停稳", 3: "停稳等待超时", 4: "底盘故障", 5: "读取失败前最后反馈"}


def load_image(path):
    from elftools.elf.elffile import ELFFile

    binary = path.read_bytes()
    elf = ELFFile(BytesIO(binary))
    if elf.elfclass != 32 or not elf.little_endian or elf["e_machine"] != "EM_ARM":
        raise ValueError("必须提供 32 位小端 ARM ELF")

    symbols = elf.get_section_by_name(".symtab")
    logs = symbols.get_symbol_by_name("trial_log") if symbols else None
    if not logs or len(logs) != 1:
        raise ValueError("ELF 中没有唯一的 trial_log 符号")
    address = logs[0]["st_value"]
    if (address % 4 or not SRAM_START <= address <= SRAM_END - LOG_SIZE
            or logs[0]["st_size"] != LOG_SIZE):
        raise ValueError("ELF 的 trial_log 大小或 SRAM 地址不匹配日志协议")

    segments = []
    for segment in elf.iter_segments(type="PT_LOAD"):
        start, length = segment["p_paddr"], segment["p_filesz"]
        if not length or SRAM_START <= start < SRAM_END:
            continue
        if not FLASH_START <= start < start + length <= FLASH_END:
            raise ValueError("ELF 有超出功能板 Flash 的加载段")
        segments.append((start, segment.data()))
    segments.sort()
    if (not segments or segments[0][0] != FLASH_START or len(segments[0][1]) < 16
            or any(a + len(data) > b for (a, data), (b, _) in zip(segments, segments[1:]))):
        raise ValueError("ELF 的启动向量或 Flash 段布局不匹配功能板")
    return address, segments, hashlib.sha256(binary).hexdigest()


def read_exact(memory, address, size):
    data = bytes(memory.read_memory_block8(address, size))
    if len(data) != size:
        raise RuntimeError(f"SWD 地址 0x{address:08X} 读取不完整")
    return data


def verify_image(memory, segments):
    for start, data in segments:
        for offset in range(0, len(data), 1024):
            expected = data[offset:offset + 1024]
            if read_exact(memory, start + offset, len(expected)) != expected:
                raise ValueError(f"板上固件与 ELF 在 0x{start + offset:08X} 附近不匹配")


def decode_records(header, data):
    magic, version, capacity, count = HEADER.unpack(header)
    if (magic, version, capacity) != (MAGIC, VERSION, CAPACITY) or len(data) != CAPACITY * RECORD.size:
        raise ValueError("日志签名、版本、容量或数据长度不匹配")
    if count & WRITER_BUSY:
        raise ValueError("日志正在更新")
    first = max(0, count - CAPACITY)
    events = []
    for index in range(first, count):
        tick, event, detail, value0, value1 = RECORD.unpack_from(data, (index % CAPACITY) * RECORD.size)
        record = {"number": index + 1, "ms": tick, "event": event, "name": EVENT_NAMES.get(event, f"事件 {event}"),
                  "detail": detail, "value0": value0, "value1": value1}
        if event == 1:
            record["description"] = f"按键 0x{detail:X}，复位标志 0x{value0:08X}，调试状态 0x{value1:08X}"
        elif event == 2:
            mode = "空场" if detail == 1 else "雷达"
            record["description"] = f"{mode}，{value0} baud，启动等待 {value1} ms"
        elif event == 4:
            record["description"] = BOOT_FAILURES.get(detail, f"原因 {detail}")
        elif event == 5:
            record["description"] = f"命令 0x{detail:02X} 回读 {value0} 字节"
        elif event == 6:
            reason = V3_REASONS.get(value0, "查询 V3 原因码表")
            record["description"] = f"命令 0x{detail:02X} 被拒绝，原因 0x{value0:02X}，{reason}"
        elif event == 7:
            record["description"] = f"命令 0x{detail:02X} 等待 {value0} ms 未得到有效应答"
        elif event == 8:
            record["description"] = f"命令 0x{detail:02X} 应答长度 {value0}，预期 {value1}"
        elif event == 10:
            confirmed = "RAM 已确认" if detail == 1 else "RAM 未确认"
            record["description"] = f"{confirmed}，线速上限 {value0 / 10:g} mm/s，角速度上限 {value1 / 100:g} °/s"
        elif event == 13 and detail == 1:
            record["description"] = f"KEY1 避障采用伸出雷达中心 u={value0} mm，v={value1} mm"
        elif event == 12:
            record["description"] = BASE_FAILURES.get(detail, f"原因 {detail}")
        elif event in (16, 17):
            record["description"] = f"第 {detail} 路点，X={value0} mm，Y={value1} mm"
        elif event == 18:
            record["description"] = LEG_FAILURES.get(value0, f"原因 {value0}")
        elif event in (14, 15, 19):
            record["description"] = "成功" if detail == 1 else "失败"
        elif event in (21, 22):
            age = "尚无样本" if value1 == 0xFFFFFFFF else f"样本年龄 {value1} ms"
            record["description"] = f"校准阶段 {detail & 0xFF}，运动禁止 {detail >> 8}，状态 0x{value0:04X}，{age}"
        elif event == 23:
            reason = IMU_FAILURES.get(detail, f"原因 {detail}")
            record["description"] = f"{reason}，已等待 {value0} ms"
        elif event == 24:
            vx, vy, w = struct.unpack("<hhi", struct.pack("<II", value0, value1))
            ack = "底盘已接收" if detail == 1 else "未获成功应答"
            record["description"] = f"{ack}，X {vx / 10:g} mm/s，Y {vy / 10:g} mm/s，角速度 {w / 100:g} °/s"
        elif event == 25:
            fields = struct.unpack("<4B4b", struct.pack("<II", value0, value1))
            indices, directions = fields[:4], fields[4:]
            label = "电机" if detail == 0 else "编码器"
            wheels = ", ".join(f"{wheel} M{index + 1} ({direction:+d})"
                               for wheel, index, direction in zip(("FL", "FR", "RL", "RR"), indices, directions))
            record["description"] = f"{label}，{wheels}"
        elif event == 26:
            lease = f"速度有效期上限 {value1} ms" if value1 else "底板未报告速度有效期上限"
            record["description"] = f"轮端上限 {value0 / 100:g} RPM，{lease}"
        elif event == 27:
            record["description"] = "收到 KEY1 按键，开始本轮底盘预检"
        elif event in (28, 36):
            yaw, dx, dy = struct.unpack("<hii", struct.pack("<HII", detail, value0, value1))
            label = "场地" if event == 28 else "归零后"
            record["description"] = f"{label} X {dx / 10:+g} mm，Y {dy / 10:+g} mm，航向 {yaw / 100:+g}°"
        elif event == 29:
            vx, vy = struct.unpack("<ii", struct.pack("<II", value0, value1))
            drive = "已使能" if detail & 1 else "已禁用"
            record["description"] = f"驱动{drive}，状态 0x{detail:04X}，Vx {vx / 10:+g} mm/s，Vy {vy / 10:+g} mm/s"
        elif event == 30:
            (w,) = struct.unpack("<i", struct.pack("<I", value0))
            check = STOP_CHECKS.get(detail, f"状态 {detail}")
            record["description"] = f"{check}，Wz {w / 100:+g} °/s，已等待 {value1} ms"
        elif event == 31:
            action = BASE_EVENTS.get(detail, "未知事件")
            wheel = BASE_EVENT_WHEELS.get(value0, f"无效逻辑轮号 0x{value0:02X}")
            context = f"等待 0x{value1:02X} 应答" if value1 else "串口空闲"
            record["description"] = f"事件 0x{detail:02X}，{action}，{wheel}，{context}"
        elif event == 32:
            if detail == 0:
                record["task_code"] = "+".join(str(g) for g in (value0 & 0xffff, value0 >> 16, value1 & 0xffff, value1 >> 16))
            else:
                record["description"] = ("前往搜索位" if detail == 1 else "搜索完成仍未读码") + f" X={value0}，Y={value1}"
        elif event == 33:
            record["description"] = f"停车核对里程计 X={value0}，Y={value1} mm"
        elif event == 34:
            record["description"] = f"{'可通行' if detail else '无路'}，路点 {value0} 个，开局回波 {value1} 个"
        elif event == 35:
            record["description"] = f"停车位置 X={value0}，Y={value1} mm，{'已改道' if detail else '无可行路线'}"
        elif event == 37:
            reason = detail & 0xFF
            vx, vy, w = struct.unpack("<hhi", struct.pack("<II", value0, value1))
            record.update(leg=detail >> 8, guard_reason=reason,
                          guard_name=GUARD_REASONS.get(reason, f"保护 {reason}"),
                          vx_mm_s=vx / 10, vy_mm_s=vy / 10, yaw_rate_deg_s=w / 100)
            record["description"] = (f"第 {record['leg']} 段，{record['guard_name']}，"
                                     f"车体前向 {vx / 10:+g} mm/s、左向 {vy / 10:+g} mm/s、角速度 {w / 100:+g} °/s")
        elif event == 39:
            angle = struct.unpack("<h", struct.pack("<H", detail))[0] / 100
            record.update(map_rotation_deg=angle, pivot_u_mm=value0, pivot_v_mm=value1)
            if angle == 0:
                record["description"] = f"雷达中心 ({value0}, {value1}) mm，附加角度补偿 0°"
            else:
                record["description"] = (f"绕雷达中心 ({value0}, {value1}) mm "
                                         f"{'顺时针' if angle < 0 else '逆时针'}旋转 {abs(angle):g}°")
        elif event == 38:
            yaw, u, v = struct.unpack("<hii", struct.pack("<HII", detail, value0, value1))
            record.update(map_u_mm=u / 10, map_v_mm=v / 10, yaw_from_zero_deg=yaw / 100)
            if events and events[-1]["event"] == 37:
                record.update({key: events[-1][key] for key in ("leg", "guard_reason", "guard_name")})
            record["description"] = f"场地车心 u={u / 10:g} mm，v={v / 10:g} mm，相对起步航向 {yaw / 100:+g}°"
        events.append(record)
    return {"version": version, "capacity": capacity, "total": count, "overwritten": first, "events": events}


def read_log(memory, address):
    for _ in range(5):
        header = read_exact(memory, address, HEADER.size)
        magic, version, capacity, count = HEADER.unpack(header)
        if (magic, version, capacity) == (MAGIC, VERSION, CAPACITY) and not count & WRITER_BUSY:
            data = read_exact(memory, address + HEADER.size, LOG_SIZE - HEADER.size)
            if read_exact(memory, address, HEADER.size) == header:
                return decode_records(header, data)
        sleep(.03)
    raise RuntimeError("本次启动尚未初始化日志，或读取期间日志持续变化。可在本次运行状态稳定后再读。")


def snapshot(probe_id, path, expected_uid=None):
    from pyocd.core.session import Session
    from pyocd.coresight.ap import AccessPort, APv1Address, MEM_AP
    from pyocd.probe.aggregator import DebugProbeAggregator
    from pyocd.probe.debug_probe import DebugProbe

    if expected_uid is None and probe_id == DEFAULT_PROBE:
        expected_uid = DEFAULT_UID
    address, segments, hash_elf = load_image(path)
    if probe_id == DEFAULT_PROBE:
        Session.get_current().options.set("cmsis_dap.prefer_v1", True)
    probes = [probe for probe in DebugProbeAggregator.get_all_connected_probes(probe_id)
              if probe.unique_id == probe_id]
    if len(probes) != 1:
        raise RuntimeError(f"没有找到唯一匹配的 SWD 探针 {probe_id}")

    # An empty project dir also prevents pyOCD from discovering a local user script.
    probe = probes[0]
    # The target is selected and verified below. Avoid an extra probe open for board metadata.
    probe.create_associated_board = lambda: None
    original_dir = Path.cwd()
    with TemporaryDirectory(prefix="f407-log-") as project_dir:
        try:
            session = Session(probe, auto_open=False, project_dir=project_dir,
                              target_override="cortex_m", no_config=True, frequency=100000)
            dp = session.target.dp
            probe.open()
            try:
                probe.set_clock(100000)
                dp.connect(DebugProbe.Protocol.SWD)
                try:
                    dp.power_up_debug()
                    memory = AccessPort.create(dp, APv1Address(0))
                    if not isinstance(memory, MEM_AP):
                        raise RuntimeError("目标 AP0 未提供内存访问")
                    idcode = struct.unpack("<I", read_exact(memory, 0xE0042000, 4))[0]
                    flash_size = struct.unpack("<H", read_exact(memory, 0x1FFF7A22, 2))[0]
                    uid = read_exact(memory, 0x1FFF7A10, 12).hex().upper()
                    if (idcode & 0xFFF != 0x413 or flash_size != 512
                            or (expected_uid is not None and uid != expected_uid.upper())):
                        raise RuntimeError(f"目标身份与功能板不匹配，ID 0x{idcode:08X}，Flash {flash_size} KiB，UID {uid}")
                    verify_image(memory, segments)
                    result = read_log(memory, address)
                finally:
                    probe.disconnect()
            finally:
                probe.close()
        finally:
            os.chdir(original_dir)

    return {"probe": probe_id, "target_uid": uid, "flash_kib": flash_size,
            "elf": str(path), "elf_sha256": hash_elf, "verified_flash_bytes": sum(len(data) for _, data in segments),
            "log_address": f"0x{address:08X}", **result}


def main():
    parser = argparse.ArgumentParser(description="通过 SWD 读取当前功能板的环形日志，保留本次运行。")
    parser.add_argument("--probe", default=DEFAULT_PROBE, help="SWD 探针的完整序列号")
    parser.add_argument("--uid", help="要读取的功能板 MCU UID（24 位十六进制）")
    parser.add_argument("--elf", type=Path, default=DEFAULT_ELF, help="与板上固件对应的 ELF")
    parser.add_argument("--output", type=Path, help="可选的本地 JSON 文件路径")
    args = parser.parse_args()
    try:
        result = snapshot(args.probe, args.elf.expanduser().resolve(), args.uid)
        report = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
        if args.output:
            args.output.expanduser().write_text(report, encoding="utf-8")
        print(report, end="")
    except Exception as error:
        parser.exit(1, f"读取日志失败：{type(error).__name__} {error}\n")


if __name__ == "__main__":
    main()
