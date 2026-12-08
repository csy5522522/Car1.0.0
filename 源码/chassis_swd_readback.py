"""Read chassis identity through ST-LINK SWD; use --backup for two full reads.

Uses the installed pyOCD STLink command interface, without a target session,
CPU halt, reset, target-memory writes, Flash algorithm, or protection changes.
SWD connection and memory reads necessarily configure the probe/debug port;
pyOCD may clear a debug-port sticky fault after a failed read. The CPU is not
stopped, so snapshots do not establish which code is currently executing.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import struct
import sys


ROOT = Path(__file__).resolve().parent.parent
BACKUP_DIRECTORY = ROOT / "固件备份"
SWD_FREQUENCY_HZ = 100_000
DBGMCU_IDCODE = 0xE0042000
FLASHSIZE = 0x1FFF7A22
SCB_VTOR = 0xE000ED08
FLASH_START = 0x08000000
APP_VECTOR = 0x08010000
EXPECTED_DEVICE_ID = 0x413
EXPECTED_BACKUP_KIB = 1024
FLASH_BYTES = EXPECTED_BACKUP_KIB * 1024
VECTOR_BYTES = 64
CHUNK_BYTES = 1024


class ReadOnlyTarget:
    """Expose only the identity reads and an explicitly authorized Flash range."""

    def __init__(self, link):
        self._link = link
        self._backup_allowed = False

    def identify(self):
        # read_mem32/read_mem16 return bytes, not arrays of words.
        idcode = struct.unpack("<I", self._read32(DBGMCU_IDCODE, 4))[0]
        device_id = idcode & 0xFFF
        if device_id != EXPECTED_DEVICE_ID:
            raise RuntimeError(
                f"Unexpected device family 0x{device_id:03X} "
                f"(DBGMCU_IDCODE=0x{idcode:08X}); remaining reads refused."
            )
        flash_bytes = bytes(self._link.read_mem16(FLASHSIZE, 2, apsel=0, csw=0))
        if len(flash_bytes) != 2:
            raise RuntimeError("Incomplete FLASHSIZE read.")
        flash_kib = struct.unpack("<H", flash_bytes)[0]
        if flash_kib in (0, 0xFFFF):
            raise RuntimeError(f"Invalid Flash capacity read: {flash_kib} KiB.")
        vtor = struct.unpack("<I", self._read32(SCB_VTOR, 4))[0]
        vectors = {}
        for address in (FLASH_START, APP_VECTOR):
            data = self._read32(address, VECTOR_BYTES)
            words = struct.unpack("<16I", data)
            vectors[f"0x{address:08X}"] = {
                "raw_hex": data.hex(" "),
                "words_hex": [f"0x{word:08X}" for word in words],
                "initial_sp_hex": f"0x{words[0]:08X}",
                "reset_vector_hex": f"0x{words[1]:08X}",
            }
        return {
            "dbgmcu_idcode_hex": f"0x{idcode:08X}",
            "device_id_hex": f"0x{device_id:03X}",
            "revision_id_hex": f"0x{(idcode >> 16):04X}",
            "flash_size_kib": flash_kib,
            "scb_vtor_hex": f"0x{vtor:08X}",
            "vectors": vectors,
            "device_identity_note": (
                "Device ID 0x413 is shared by STM32F405/F407 and related parts. "
                "It does not distinguish F405 from F407 or prove connection to U35. "
                "A 1024 KiB capacity is required for this chassis backup, but is "
                "not by itself proof of the exact board or MCU part number."
            ),
            "execution_note": "VTOR and vector contents do not establish the current PC or running firmware.",
        }

    def _read32(self, address, size):
        diagnostic_reads = {
            (DBGMCU_IDCODE, 4),
            (SCB_VTOR, 4),
            (FLASH_START, VECTOR_BYTES),
            (APP_VECTOR, VECTOR_BYTES),
        }
        in_backup_range = (
            self._backup_allowed
            and FLASH_START <= address
            and address + size <= FLASH_START + FLASH_BYTES
            and address % 4 == 0
            and 0 < size <= CHUNK_BYTES
            and size % 4 == 0
        )
        if (address, size) not in diagnostic_reads and not in_backup_range:
            raise RuntimeError("Blocked a read outside the diagnostic/backup allowlist.")
        data = bytes(self._link.read_mem32(address, size, apsel=0, csw=0))
        if len(data) != size:
            raise RuntimeError(f"Incomplete read at 0x{address:08X}: {len(data)}/{size} bytes.")
        return data

    def backup(self, identity):
        if identity["flash_size_kib"] != EXPECTED_BACKUP_KIB:
            raise RuntimeError(
                "Backup refused: expected 1024 KiB for this chassis; "
                f"read {identity['flash_size_kib']} KiB. "
                "The previously programmed upper F407 board has 512 KiB. Check U35."
            )
        self._backup_allowed = True
        try:
            first = self._read_full_flash(1)
            second = self._read_full_flash(2)
        finally:
            self._backup_allowed = False
        first_sha = hashlib.sha256(first).hexdigest()
        second_sha = hashlib.sha256(second).hexdigest()
        if first_sha != second_sha or first != second:
            raise RuntimeError(
                "Flash readbacks differ; no verified backup will be saved. "
                f"Pass 1 SHA256={first_sha}; pass 2 SHA256={second_sha}."
            )
        return first, {"pass_1_sha256": first_sha, "pass_2_sha256": second_sha}

    def _read_full_flash(self, pass_number):
        result = bytearray()
        print(f"Flash read pass {pass_number}/2, {FLASH_BYTES} bytes.", flush=True)
        for offset in range(0, FLASH_BYTES, CHUNK_BYTES):
            size = min(CHUNK_BYTES, FLASH_BYTES - offset)
            result.extend(self._read32(FLASH_START + offset, size))
            if len(result) % 65536 == 0 or len(result) == FLASH_BYTES:
                print(f"Pass {pass_number}/2: {len(result) // 1024}/{FLASH_BYTES // 1024} KiB", flush=True)
        if len(result) != FLASH_BYTES:
            raise RuntimeError("Full Flash read length mismatch.")
        return bytes(result)


def select_probe(usb_interface_class, serial_number):
    # This enumerator filters ST's ST-LINK VID/PIDs; it does not use pyOCD's
    # general discovery and does not open CMSIS-DAP/Horco interfaces.
    devices = usb_interface_class.get_all_connected_devices()
    if serial_number:
        devices = [device for device in devices if device.serial_number == serial_number]
    if not devices:
        raise RuntimeError("No matching ST-LINK is available; no SWD connection attempted.")
    if len(devices) != 1:
        serials = ", ".join(device.serial_number for device in devices)
        raise RuntimeError(f"Multiple ST-LINK probes found ({serials}); select one with --probe.")
    return devices[0]


def collect(args, stlink_class, usb_interface_class):
    device = select_probe(usb_interface_class, args.probe)
    link = stlink_class(device)
    try:
        link.open()
        voltage = link.target_voltage
        print(f"ST-LINK {device.serial_number}, {link.version_str}, target voltage {voltage!r} V.", flush=True)
        if voltage is None or not 2.7 <= voltage <= 3.6:
            raise RuntimeError("Expected a powered chassis target near 3.3 V; check U35 reference and power.")
        # Set a low SWD frequency before connecting. No core-control methods,
        # reset methods, write_mem methods, or high-level target init are used.
        link.set_swd_frequency(SWD_FREQUENCY_HZ)
        link.enter_debug(stlink_class.Protocol.SWD)
        target = ReadOnlyTarget(link)
        if args.link_only:
            dpidr = link.read_dap_register(stlink_class.DP_PORT, 0)
            if dpidr in (0, 0xFFFFFFFF):
                raise RuntimeError(f"Invalid debug-port ID 0x{dpidr:08X}.")
            identity = {"swd_dpidr_hex": f"0x{dpidr:08X}", "target_memory_read": False}
        else:
            identity = target.identify()
        report = {
            "read_started_utc": datetime.now(timezone.utc).isoformat(),
            "mode": "link_only" if args.link_only else ("backup" if args.backup else "identify"),
            "probe_serial": device.serial_number,
            "probe_firmware": link.version_str,
            "target_voltage_v": voltage,
            "swd_frequency_requested_hz": SWD_FREQUENCY_HZ,
            "target_memory_writes": False,
            "halt_requested": False,
            "reset_requested": False,
            "identity": identity,
            "note": (
                "Only diagnostic registers/vector tables and, with --backup, "
                "the 1 MiB internal Flash are read. SWD/DAP setup and "
                "debug-port fault clearing are performed by the probe/library. "
                "The target CPU is not halted by this script."
            ),
        }
        print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
        flash = None
        if args.backup:
            flash, hashes = target.backup(identity)
            report["backup"] = {
                "start_address_hex": f"0x{FLASH_START:08X}",
                "byte_count": len(flash),
                "read_count": 2,
                "readbacks_equal": True,
                **hashes,
            }
        report["read_completed_utc"] = datetime.now(timezone.utc).isoformat()
    finally:
        # Attempt USB cleanup even if opening or disconnecting the probe fails.
        # Any error propagates; output files are not committed by collect().
        if device.is_open:
            try:
                link.close()
            finally:
                if device.is_open:
                    device.close()
    return report, flash


def save_backup(report, flash):
    expected_sha = report["backup"]["pass_1_sha256"]
    if len(flash) != FLASH_BYTES or hashlib.sha256(flash).hexdigest() != expected_sha:
        raise RuntimeError("In-memory backup validation failed; no files saved.")
    BACKUP_DIRECTORY.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    stem = f"chassis_U35_flash_{stamp}"
    binary_path = BACKUP_DIRECTORY / f"{stem}.bin"
    json_path = BACKUP_DIRECTORY / f"{stem}.json"
    created = []
    try:
        with binary_path.open("xb") as output:
            created.append(binary_path)
            if output.write(flash) != FLASH_BYTES:
                raise RuntimeError("Incomplete backup file write.")
        if hashlib.sha256(binary_path.read_bytes()).hexdigest() != expected_sha:
            raise RuntimeError("Saved backup file SHA256 mismatch.")
        report["backup"]["binary_path"] = str(binary_path)
        report["backup"]["metadata_path"] = str(json_path)
        report["backup"]["saved_binary_sha256"] = expected_sha
        with json_path.open("x", encoding="utf-8", newline="\n") as output:
            created.append(json_path)
            output.write(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    except BaseException:
        # Only files newly created by this invocation are removed on failure.
        for path in reversed(created):
            try:
                path.unlink()
            except OSError:
                pass
        raise
    return binary_path, json_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", help="Exact ST-LINK serial number; required if several are connected.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--backup", action="store_true", help="Read exactly 1 MiB twice, compare, and save a new bin/json pair.")
    mode.add_argument("--link-only", action="store_true", help="Read only the SWD debug-port ID, without target memory reads.")
    args = parser.parse_args()
    try:
        from pyocd.probe.stlink.stlink import STLink
        from pyocd.probe.stlink.usb import STLinkUSBInterface
        report, flash = collect(args, STLink, STLinkUSBInterface)
        if args.backup:
            binary_path, json_path = save_backup(report, flash)
            print(f"VERIFIED BACKUP: {binary_path}", flush=True)
            print(f"Metadata: {json_path}", flush=True)
            print(f"SHA256: {report['backup']['pass_1_sha256']}", flush=True)
        elif args.link_only:
            print("SWD debug-port identification completed. No target memory read requested.", flush=True)
        else:
            print("Identification reads completed. No Flash backup requested.", flush=True)
    except KeyboardInterrupt:
        parser.exit(130, "Interrupted. No verified backup completion is reported.\n")
    except Exception as error:
        parser.exit(1, f"FAILED: {error}\nNo verified backup completion is reported.\n")


if __name__ == "__main__":
    main()
