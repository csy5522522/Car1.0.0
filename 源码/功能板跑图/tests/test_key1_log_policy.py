"""Run with a KEY1 ELF as the argument, using unicorn and pyelftools."""
from pathlib import Path
import struct
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_PROT_READ, UC_PROT_EXEC
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1,
                              UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_XPSR)

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from read_key2_log import BASE, ROTATION_ADDRESS, ROTATION_MARKER, SIGNATURE, SLOT_BYTES, decode_slot


def check_fallback(elf, journal, intent):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    with elf.open("rb") as stream:
        image = ELFFile(stream)
        symbols = {s.name: s["st_value"] for s in image.get_section_by_name(".symtab").iter_symbols()}
        cpu.mem_map(0x08000000, 512 * 1024)
        cpu.mem_write(0x08000000, bytes([255]) * (512 * 1024))
        cpu.mem_map(0x20000000, 128 * 1024)
        for segment in image.iter_segments(type="PT_LOAD"):
            if segment["p_filesz"]:
                cpu.mem_write(segment["p_vaddr"], segment.data())
    cpu.mem_write(BASE, journal)
    cpu.mem_write(ROTATION_ADDRESS, intent)
    # Every flash write faults. FLASH controller registers are deliberately unmapped.
    cpu.mem_protect(0x08000000, 512 * 1024, UC_PROT_READ | UC_PROT_EXEC)
    cpu.mem_map(0xE0042000, 4096)
    cpu.mem_write(0xE0042000, struct.pack("<I", 0x413))
    cpu.mem_map(0x1FFF7000, 4096)
    cpu.mem_write(0x1FFF7A22, struct.pack("<H", 512))
    scratch, ret = 0x2001A000, 0x2001C000

    def call(name, *args):
        cpu.reg_write(UC_ARM_REG_XPSR, 1 << 24)
        cpu.reg_write(UC_ARM_REG_SP, 0x2001FFF0)
        cpu.reg_write(UC_ARM_REG_LR, ret | 1)
        for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), args):
            cpu.reg_write(reg, value)
        cpu.emu_start(symbols[name] | 1, ret, count=2_000_000)
        assert cpu.reg_read(UC_ARM_REG_PC) == ret, name
        return cpu.reg_read(UC_ARM_REG_R0)

    for tick in (1000, 2000):
        assert call("key1_log_begin", tick)
        assert call("key2_log_stage", 11, tick + 8, 1)
        radar = bytearray(320)
        struct.pack_into("<IHHhh6B", radar, 0, 13, 0, 12602, 114, 2243, 1, 1, 37, 14, 1, 0)
        radar[18] = 1
        struct.pack_into("<hhBBBxH", radar, 20, 76, 1650, 3, 14, 100, 78)
        cpu.mem_write(scratch, bytes(radar))
        assert call("key2_log_scan", 0, scratch)
        cpu.mem_write(scratch, struct.pack("<Iiii7Bb", tick + 200, 619, 1690, 620, 0, 0, 0, 0, 0, 0, 0, 0))
        assert call("key2_log_finish", scratch)
        raw = bytes(cpu.mem_read(symbols["key1_ram_scan"], SLOT_BYTES))
        record = decode_slot(raw)
        assert raw.startswith(SIGNATURE) and record["outcome"]["code"] == 0
        assert record["start_uptime_ms"] == tick and record["stages"][0]["stage"]["code"] == 11
        assert record["radar"]["obstacles"][0]["grid"] == 3 and record["servo"]["final_position"] == 620
    assert cpu.mem_read(BASE, len(journal)) == journal
    assert cpu.mem_read(ROTATION_ADDRESS, len(intent)) == intent


if __name__ == "__main__":
    elf = Path(sys.argv[1])
    blank = bytes([255]) * (32 * SLOT_BYTES)
    slot = SIGNATURE + bytes([255]) * (SLOT_BYTES - len(SIGNATURE))
    check_fallback(elf, slot * 32, bytes([255]) * 32)
    check_fallback(elf, slot + blank[SLOT_BYTES:], ROTATION_MARKER[:1])
    check_fallback(elf, blank, ROTATION_MARKER)
    check_fallback(elf, blank, bytes([0, 0]))
    print("Full batch, partial/committed/foreign intent: no flash writes; decoded both RAM scans.")
