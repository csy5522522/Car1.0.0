"""在 MaixVision 单独运行，向功能板 CN8.1 发送识别到的比赛任务码。

MaixCAM Pro 白色六针座 A16（UART0_TX）接功能板 CN8.1（PC7 / USART6_RX），GND 接 CN8.3。
使用 115200 8N1，任务帧为前后各一个换行符的 ASCII 任务码。
可将 A17（UART0_RX）并接在功能板侧 CN8.1 观察线上的字节。
A17 悬空时仍会发送。功能板是否收到任务码，以板端接收记录为准。
"""

import re
from math import ceil
from time import monotonic


ROTATION_DEG = 180  # 相机正装时改为 0。
SEND_TO_CN8 = True  # 实车默认发送，设为 False 可只预览和打印识别结果。
BAUD_RATE = 115200
SEND_INTERVAL_S = 0.25
READBACK_TIMEOUT_MS = 50
TASK_PATTERN = re.compile(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}")


def valid_task_code(payload):
    # 与比赛视觉预览和功能板的任务码校验规则一致。
    if not TASK_PATTERN.fullmatch(payload):
        return False
    first_colors, first_slots, second_colors, second_slots = payload.split("+")
    return (
        len(set(first_colors)) == 3
        and set(first_colors) == set(second_colors)
        and sorted(first_slots) == sorted(second_slots) == list("123")
    )


def draw_qr_result(frame, code, payload, image):
    corners = tuple(code.corners())
    for start, end in zip(corners, corners[1:] + corners[:1]):
        frame.draw_line(*start, *end, image.COLOR_GREEN, thickness=3)

    # 默认字体显示 ASCII，完整内容由 DEVICE 控制台输出。
    label = ascii(payload)[1:-1] or "(empty QR)"
    if len(label) > 36:
        label = label[:33] + "..."
    size = image.string_size(label)
    scale = min(1.0, (frame.width() - 10) / max(1, size.width()))
    size = image.string_size(label, scale=scale)
    width, height = size.width() + 8, size.height() + 6
    left = min(x for x, _ in corners)
    top = min(y for _, y in corners) - height - 4
    if top < 26:
        top = max(y for _, y in corners) + 4
    left = max(0, min(left, frame.width() - width))
    top = max(26, min(top, frame.height() - height))
    frame.draw_rect(left, top, width, height, image.COLOR_GREEN, thickness=-1)
    frame.draw_string(left + 4, top + 3, label, image.COLOR_BLACK, scale=scale, wrap=False)


def open_function_board_uart():
    from maix import err, pinmap, uart

    err.check_raise(pinmap.set_pin_function("A16", "UART0_TX"), "设置 A16/UART0_TX 失败")
    err.check_raise(pinmap.set_pin_function("A17", "UART0_RX"), "设置 A17/UART0_RX 失败")
    return uart.UART("/dev/ttyS0", BAUD_RATE)


def send_task_packet(port, packet):
    readback_error = None
    try:
        available = port.available(0)
        if available < 0:
            raise OSError(f"查询接收缓冲区失败（{available}）")
        if available:
            port.read(available, 0)  # 只核对本次发送，丢弃以前残留的字节。
    except Exception as error:
        readback_error = f"清理旧数据失败：{error}"

    written = port.write(packet)
    if written != len(packet):
        raise OSError(f"UART 发送不完整：{written}/{len(packet)} 字节")

    if readback_error is not None:
        return f"CN8.1 回读错误 {readback_error}"
    received = bytearray()
    deadline = monotonic() + READBACK_TIMEOUT_MS / 1000
    try:
        # UART.read 可能提前返回片段，按同一个截止时间收集完整帧。
        while len(received) < len(packet):
            remaining_ms = ceil((deadline - monotonic()) * 1000)
            if remaining_ms <= 0:
                break
            available = port.available(remaining_ms)
            if available < 0:
                raise OSError(f"查询接收缓冲区失败（{available}）")
            if not available:
                break
            chunk = port.read(min(available, len(packet) - len(received)), 0)
            if chunk:
                received.extend(chunk)
    except Exception as error:
        return f"CN8.1 回读错误 {error}"

    received = bytes(received)
    if received == packet:
        return f"CN8.1 回读一致 {len(packet)}/{len(packet)} 字节 {received!r}"
    if not received:
        return f"CN8.1 回读超时 0/{len(packet)} 字节"
    return f"CN8.1 回读不一致 {len(received)}/{len(packet)} 字节 {received!r}"


def main():
    from maix import app, camera, display, image

    if ROTATION_DEG not in (0, 180):
        raise ValueError("ROTATION_DEG 须为 0 或 180")

    capture = camera.Camera(640, 480)
    port = None
    try:
        screen = display.Display()
        if SEND_TO_CN8:
            port = open_function_board_uart()
            print(f"扫码已启动，A16/UART0_TX -> 功能板 CN8.1，{BAUD_RATE} 8N1", flush=True)
            print("A17/UART0_RX 可并接 CN8.1 回读线路字节。功能板收包请看板端记录。", flush=True)
        else:
            print("扫码预览已启动，请将一张比赛二维码对准镜头", flush=True)

        previous = None
        reported = None
        last_readback = None
        visible_codes = set()
        next_send = 0.0
        while not app.need_exit():
            frame = capture.read(block_ms=400)
            if frame is None:
                previous = None
                continue
            if ROTATION_DEG == 180:
                frame.replace(hmirror=True, vflip=True)

            codes = frame.find_qrcodes()
            decoded_codes = [code.payload().strip() for code in codes]
            for code, decoded in zip(codes, decoded_codes):
                draw_qr_result(frame, code, decoded, image)
            seen_codes = set(decoded_codes)
            for decoded in sorted(seen_codes - visible_codes):
                print(f"QR read: {decoded!r}", flush=True)
            visible_codes = seen_codes

            payload = None
            if len(decoded_codes) == 1:
                decoded = decoded_codes[0]
                if valid_task_code(decoded):
                    payload = decoded
                status = "QR: checking task code" if payload else "QR read: not a task code"
            elif codes:
                status = "QR: show only one code"
            else:
                status = "QR: show a task code"

            if payload is not None and payload == previous:
                status = f"QR OK: {payload}"
                if payload != reported:
                    print(status, flush=True)
                    reported = payload
                now = monotonic()
                if port is not None and now >= next_send:
                    # 接收窗口可能从一帧中间打开，前置换行用于重新同步。
                    packet = f"\n{payload}\n".encode("ascii")
                    readback = send_task_packet(port, packet)
                    if readback != last_readback:
                        print(readback, flush=True)
                        last_readback = readback
                    next_send = now + SEND_INTERVAL_S
            else:
                reported = None
                last_readback = None
                next_send = 0.0
            previous = payload

            frame.draw_rect(0, 0, frame.width(), 26, image.COLOR_BLACK, thickness=-1)
            frame.draw_string(6, 3, status, image.COLOR_WHITE)
            screen.show(frame)
    finally:
        try:
            if port is not None:
                port.close()
        finally:
            capture.close()


if __name__ == "__main__":
    main()
