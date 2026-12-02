"""Build the F407 CN4/U24 bench bridge in the local build directory."""
from pathlib import Path
from subprocess import run

ROOT = Path(__file__).resolve().parent
PREFIX = "build/f407_cn4_u24_bridge"


def main():
    (ROOT / "build").mkdir(exist_ok=True)
    run(
        ["arm-none-eabi-gcc", "-std=gnu11", "-mcpu=cortex-m4", "-mthumb",
         "-Os", "-Wall", "-Wextra", "-Werror", "-ffreestanding", "-fno-builtin",
         "-nostdlib", "-T", "bridge.ld", "bridge.c", "-o", PREFIX + ".elf"],
        cwd=ROOT, check=True,
    )
    run(["arm-none-eabi-objcopy", "-O", "ihex", PREFIX + ".elf", PREFIX + ".hex"],
        cwd=ROOT, check=True)
    run(["arm-none-eabi-size", PREFIX + ".elf"], cwd=ROOT, check=True)
    print(ROOT / (PREFIX + ".hex"))


if __name__ == "__main__":
    main()
