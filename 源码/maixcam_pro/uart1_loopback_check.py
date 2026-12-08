"""在 MaixVision 运行当前文件。只保留 MaixCAM Pro 短排母 A19 与 A18 的跳线。"""

import os
from time import monotonic, sleep


UART_DEVICE = "/dev/ttyS1"
TEST_PACKET = b"UART1_LOOPBACK\n"
WAIT_S = 0.20


def gpio_loopback(pins, gpio):
    pins("A18", "GPIOA18")
    rx = gpio.GPIO("GPIOA18", gpio.Mode.IN, gpio.Pull.PULL_DOWN)
    pins("A19", "GPIOA19")
    tx = gpio.GPIO("GPIOA19", gpio.Mode.OUT)
    levels = (0, 1, 0, 1)
    observed = []
    for level in levels:
        tx.value(level)
        sleep(0.025)
        observed.append(rx.value())
    expected = "".join(map(str, levels))
    result = "".join(map(str, observed))
    print(f"GPIO 回环 {expected} -> {result}", flush=True)


def read_pinmux():
    import mmap
    import struct

    # SG2002 的 pinmux 选择寄存器，地址来自 Sipeed 的 MaixCDK 实现。
    offsets = {"A19": 0x64, "A18": 0x68, "A28": 0x70, "A29": 0x74}
    fd = os.open("/dev/mem", os.O_RDONLY | os.O_SYNC)
    try:
        with mmap.mmap(fd, mmap.PAGESIZE, access=mmap.ACCESS_READ, offset=0x03001000) as registers:
            values = {
                pin: struct.unpack_from("<I", registers, offset)[0] & 7
                for pin, offset in offsets.items()
            }
    finally:
        os.close(fd)
    print("复用寄存器 " + " ".join(f"{pin}={value}" for pin, value in values.items()), flush=True)
    print("UART1 复用值 A19=6 / A18=6，另一路 A28=1 / A29=1", flush=True)


def print_readback(label, written, received):
    status = "一致" if received == TEST_PACKET else "超时" if not received else "不一致"
    print(f"{label} 写入 {written}/{len(TEST_PACKET)}，回读{status} "
          f"{len(received)}/{len(TEST_PACKET)} {received!r}", flush=True)


def maixpy_uart_check(uart):
    port = uart.UART(UART_DEVICE, 9600)
    try:
        queued = port.available(0)
        if queued < 0:
            raise OSError(f"查询接收缓冲失败（{queued}）")
        if queued:
            port.read(queued, 0)
        written = port.write(TEST_PACKET)
        received = bytearray()
        deadline = monotonic() + WAIT_S
        while len(received) < len(TEST_PACKET):
            remaining_ms = int((deadline - monotonic()) * 1000)
            if remaining_ms <= 0:
                break
            queued = port.available(remaining_ms)
            if queued < 0:
                raise OSError(f"查询接收缓冲失败（{queued}）")
            if not queued:
                break
            chunk = port.read(min(queued, len(TEST_PACKET) - len(received)), 0)
            if chunk:
                received.extend(chunk)
        print_readback("MaixPy UART1 9600", written, bytes(received))
    finally:
        port.close()


def linux_uart_check():
    import select
    import termios

    fd = os.open(UART_DEVICE, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        original = termios.tcgetattr(fd)
        try:
            for baud, speed in ((9600, termios.B9600), (115200, termios.B115200)):
                attrs = termios.tcgetattr(fd)
                attrs[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8, 0, speed, speed]
                attrs[6][termios.VMIN] = 0
                attrs[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                termios.tcflush(fd, termios.TCIFLUSH)
                written = os.write(fd, TEST_PACKET)
                received = bytearray()
                deadline = monotonic() + WAIT_S
                while len(received) < len(TEST_PACKET):
                    remaining = deadline - monotonic()
                    if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
                        break
                    chunk = os.read(fd, len(TEST_PACKET) - len(received))
                    if not chunk:
                        break
                    received.extend(chunk)
                print_readback(f"Linux UART1 {baud}", written, bytes(received))
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, original)
    finally:
        os.close(fd)


def main():
    from maix import err, gpio, pinmap, sys as maix_sys, uart

    device = maix_sys.device_id()
    print(f"设备 {device}，MaixPy {maix_sys.maixpy_version()}，系统 {maix_sys.os_version()}", flush=True)
    if device != "maixcam_pro":
        print("本自检使用 MaixCAM Pro 排母，请确认设备型号。", flush=True)
        return

    def set_pin(pin, function):
        err.check_raise(pinmap.set_pin_function(pin, function), f"设置 {pin}/{function} 失败")

    try:
        gpio_loopback(set_pin, gpio)
    except Exception as error:
        print(f"GPIO 回环测试出错 {error}", flush=True)

    set_pin("A19", "UART1_TX")
    set_pin("A18", "UART1_RX")
    print(f"设备节点 {UART_DEVICE} 存在 {os.path.exists(UART_DEVICE)}", flush=True)
    for label, check in (("复用寄存器", read_pinmux),
                         ("MaixPy UART1", lambda: maixpy_uart_check(uart)),
                         ("Linux UART1", linux_uart_check)):
        try:
            check()
        except Exception as error:
            print(f"{label} 测试出错 {error}", flush=True)
    print("UART1 自检结束", flush=True)


if __name__ == "__main__":
    main()
