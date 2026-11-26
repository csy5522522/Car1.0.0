"""在 MaixCAM 上运行，将实时图像通过板内 USB 送给树莓派。"""

from maix import app, camera, uvc


# 与树莓派配置及实际协商的 UVC 分辨率一致。换分辨率后重做视觉标定。
WIDTH, HEIGHT, FPS = 320, 240, 30


def main():
    capture = camera.Camera(WIDTH, HEIGHT, fps=FPS)
    stream = uvc.UvcStreamer()
    stream.use_mjpg(True)
    while not app.need_exit():
        frame = capture.read()
        if frame is None:
            raise RuntimeError("MaixCAM 未读到实时图像")
        stream.show(frame)


if __name__ == "__main__":
    main()
