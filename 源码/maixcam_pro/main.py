from maix import app, camera, display, err, http, image, nn, pinmap, time, uart
import gc
import os


UART_DEVICE = "/dev/ttyS0"
UART_BAUDRATE = 115200
UART_TX_PIN = "A16"
UART_RX_PIN = "A17"
UART_TX_FUNCTION = "UART0_TX"
UART_RX_FUNCTION = "UART0_RX"
UART_FRAME_START = 0xAA
UART_FRAME_TYPE = 0x04
# Position payload is a signed 16-bit value. Pixel mode uses raw offset from
# the crop centre; ESP32 multiplies it by BALL_MM_PER_PIXEL (0.5952381 mm/px).
# When the 15-point calibration is active, the MaixCAM should set the
# VISION_FLAG_POSITION_MM_0P1 bit and send 0.1 mm units instead.
UART_OFFSET_LIMIT_PX = 32767
UART_FLAG_BALL_VALID = 0x01
UART_FLAG_POSITION_MM_0P1 = 0x02
UART_ALLOWED_FLAGS = UART_FLAG_BALL_VALID | UART_FLAG_POSITION_MM_0P1
UART_FRAME_SIZE = 7
# Flip this when the ESP32 reports ball_mm with the wrong sign relative to
# the physical -5 cm -> O -> +5 cm ruler.
X_OFFSET_SIGN = 1
# When True, send 0.1 mm units and set UART_FLAG_POSITION_MM_0P1. Leave False
# while running on the legacy 0.5952381 mm/px conversion in the ESP32.
USE_CALIBRATED_MM_0P1 = False

# The detector and UART use the original camera coordinates.
CAMERA_WIDTH = 448
CAMERA_HEIGHT = 448
CROP_TOP_HEIGHT = 25
CROP_BOTTOM_HEIGHT = 15
TRACK_WIDTH_CM = 25.0
REFERENCE_OFFSET_CM = 5.0

DETECTION_CONFIDENCE = 0.50
IOU_TH = 0.45
DISPLAY_INTERVAL = 2
STREAM_INTERVAL = 2
STREAM_JPEG_QUALITY = 25
FPS_PRINT_INTERVAL_MS = 1000

KALMAN_PROCESS_NOISE = 4.0
KALMAN_MEASUREMENT_NOISE = 4.0
KALMAN_RESET_FRAMES = 3

MODEL_DIR_NAME = "yolo26_all_maixcam_yolo26_480_160"
MODEL_FILE_NAME = "model_296890.mud"
MODEL_DEVICE_PATH = "/root/models/bure-yolo26/model_296890.mud"
MODEL_LEGACY_PATH = "/root/diansai/diansai/models/yolo26_all_maixcam_yolo26_480_160/model_296890.mud"

STREAM_HTML = """
<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>钢球检测图传</title>
<style>
body{margin:0;background:#111;color:#eee;font:16px Arial,sans-serif}
header{padding:12px 16px;background:#1d1d1d;display:flex;gap:10px;align-items:center;flex-wrap:wrap}
main{padding:12px}
button{padding:8px 12px;border:0;border-radius:4px;font-size:15px;cursor:pointer}
button:disabled{opacity:.45;cursor:default}
#start{background:#159947;color:#fff}
#stop{background:#cf3d51;color:#fff}
#play{background:#287dd3;color:#fff}
#download{background:#e4a528;color:#111}
#status{margin-left:auto}
img,video{display:block;max-width:100%;height:auto;background:#000}
#preview{position:relative;background:#000}
#stream{width:100%;max-height:calc(100vh - 100px);object-fit:contain}
#preview:fullscreen{width:100%;height:100%}
#preview:fullscreen #stream{width:100%;height:100%;max-height:none;object-fit:fill}
#exitFullscreen{display:none;position:absolute;right:12px;top:12px;background:#222c;color:#fff}
#preview:fullscreen #exitFullscreen{display:block}
video{margin-top:12px}
canvas{display:none}
</style>
</head>
<body>
<header>
<span>钢球检测实时画面</span>
<button id="fullscreen" type="button">全屏</button>
<button id="start">开始录制</button>
<button id="stop" disabled>停止录制</button>
<button id="play" disabled>回放</button>
<button id="download" disabled>下载视频</button>
<span id="status">等待图像</span>
</header>
<main>
<div id="preview">
<img id="stream" src="/stream" alt="实时检测画面">
<button id="exitFullscreen" type="button">退出全屏</button>
</div>
<canvas id="canvas"></canvas>
<video id="playback" controls></video>
</main>
<script>
const streamImage=document.getElementById("stream");
const preview=document.getElementById("preview");
const fullscreenButton=document.getElementById("fullscreen");
const exitFullscreenButton=document.getElementById("exitFullscreen");
const canvas=document.getElementById("canvas");
const context=canvas.getContext("2d");
const startButton=document.getElementById("start");
const stopButton=document.getElementById("stop");
const playButton=document.getElementById("play");
const downloadButton=document.getElementById("download");
const status=document.getElementById("status");
const playback=document.getElementById("playback");
let recorder=null;
let chunks=[];
let videoBlob=null;
let videoUrl=null;
let copyTimer=null;
let statusTimer=null;
let startedAt=0;

fullscreenButton.disabled=!document.fullscreenEnabled;
fullscreenButton.onclick=async()=>{
    try{
        await preview.requestFullscreen();
    }catch(error){
        status.textContent="浏览器无法进入全屏";
    }
};
exitFullscreenButton.onclick=()=>document.exitFullscreen();
document.addEventListener("fullscreenchange",()=>{
    if(document.fullscreenElement===preview) exitFullscreenButton.focus();
    else fullscreenButton.focus();
});

function copyFrame(){
    if(!streamImage.complete || streamImage.naturalWidth===0) return;
    if(canvas.width!==streamImage.naturalWidth || canvas.height!==streamImage.naturalHeight){
        canvas.width=streamImage.naturalWidth;
        canvas.height=streamImage.naturalHeight;
    }
    context.drawImage(streamImage,0,0,canvas.width,canvas.height);
}

startButton.onclick=()=>{
    if(!canvas.captureStream){
        status.textContent="请使用 Chrome 或 Edge 录制";
        return;
    }
    copyFrame();
    if(canvas.width===0 || canvas.height===0){
        status.textContent="等待图传画面后再开始";
        return;
    }
    chunks=[];
    videoBlob=null;
    playback.removeAttribute("src");
    playback.load();
    if(videoUrl){
        URL.revokeObjectURL(videoUrl);
        videoUrl=null;
    }
    copyTimer=setInterval(copyFrame,50);
    try{
        recorder=new MediaRecorder(canvas.captureStream(20),{mimeType:"video/webm;codecs=vp8"});
    }catch(error){
        recorder=new MediaRecorder(canvas.captureStream(20));
    }
    recorder.ondataavailable=event=>{
        if(event.data && event.data.size>0) chunks.push(event.data);
    };
    recorder.onstop=()=>{
        clearInterval(copyTimer);
        clearInterval(statusTimer);
        videoBlob=new Blob(chunks,{type:"video/webm"});
        videoUrl=URL.createObjectURL(videoBlob);
        playback.src=videoUrl;
        startButton.disabled=false;
        stopButton.disabled=true;
        playButton.disabled=false;
        downloadButton.disabled=false;
        status.textContent="录制完成";
    };
    recorder.start();
    startedAt=Date.now();
    statusTimer=setInterval(()=>{
        status.textContent="正在录制 "+((Date.now()-startedAt)/1000).toFixed(1)+" 秒";
    },100);
    startButton.disabled=true;
    stopButton.disabled=false;
    playButton.disabled=true;
    downloadButton.disabled=true;
};

stopButton.onclick=()=>{
    if(recorder && recorder.state==="recording") recorder.stop();
};
playButton.onclick=()=>{
    if(videoUrl){
        playback.currentTime=0;
        playback.play();
    }
};
downloadButton.onclick=()=>{
    if(!videoBlob || !videoUrl) return;
    const link=document.createElement("a");
    link.href=videoUrl;
    link.download="bure-steel-ball-"+new Date().toISOString().replace(/[:.]/g,"-")+".webm";
    link.click();
};
</script>
</body>
</html>
"""


class SimpleKalman:
    def __init__(self, process_noise, measurement_noise):
        self.process_noise = process_noise
        self.measurement_noise = measurement_noise
        self.estimate = 0.0
        self.error = 1.0
        self.initialized = False

    def reset(self):
        self.initialized = False

    def update(self, measurement):
        measurement = float(measurement)
        if not self.initialized:
            self.estimate = measurement
            self.error = 1.0
            self.initialized = True
            return self.estimate

        self.error += self.process_noise
        gain = self.error / (self.error + self.measurement_noise)
        self.estimate += gain * (measurement - self.estimate)
        self.error *= 1.0 - gain
        return self.estimate


def find_model_path():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    bundled_path = os.path.join(script_dir, "models", MODEL_DIR_NAME, MODEL_FILE_NAME)
    for path in (bundled_path, MODEL_DEVICE_PATH, MODEL_LEGACY_PATH):
        if os.path.exists(path):
            return path
    raise RuntimeError(
        "YOLOv5 model missing. Upload model_296890.mud and model_296890.cvimodel "
        "to /root/models/bure-yolo26/"
    )


def map_objs_to_crop(objs, crop_width, crop_height, model_width, crop_y_in_model):
    mapped_objs = []
    x_scale = crop_width / float(model_width)

    for obj in objs:
        x1 = max(0.0, obj.x * x_scale)
        y1 = max(0.0, obj.y - crop_y_in_model)
        x2 = min(float(crop_width), (obj.x + obj.w) * x_scale)
        y2 = min(float(crop_height), obj.y + obj.h - crop_y_in_model)

        if x2 <= x1 or y2 <= y1:
            continue

        mapped_objs.append((
            x1,
            y1,
            x2 - x1,
            y2 - y1,
            obj.class_id,
            obj.score,
        ))
    return mapped_objs


def draw_reference_lines(img, top, height):
    width = img.width()
    px_per_cm = width / TRACK_WIDTH_CM
    center_x = width - 1 - width // 2
    offset_px = int(round(REFERENCE_OFFSET_CM * px_per_cm))
    left_x = max(0, min(width - 1, center_x - offset_px))
    right_x = max(0, min(width - 1, center_x + offset_px))
    center_x = max(0, min(width - 1, center_x))
    bottom_y = top + height - 1

    img.draw_line(left_x, top, left_x, bottom_y, image.COLOR_RED, thickness=1)
    img.draw_line(right_x, top, right_x, bottom_y, image.COLOR_RED, thickness=1)
    img.draw_line(center_x, top, center_x, bottom_y, image.COLOR_WHITE, thickness=1)


def draw_preview(img, crop_y, crop_height, ball_box):
    # Rotate the preview after inference so the original track coordinates stay valid.
    img.replace(hmirror=True, vflip=True)
    draw_reference_lines(img, img.height() - crop_y - crop_height, crop_height)
    if ball_box is not None:
        x, y, width, height = ball_box
        img.draw_rect(img.width() - x - width, img.height() - crop_y - y - height,
                      width, height, color=image.COLOR_RED)


def init_stream_safe():
    try:
        stream = http.JpegStreamer()
        stream.set_html(STREAM_HTML)
        stream.start()
        print("stream url: http://{}:{}".format(stream.host(), stream.port()))
        return stream
    except Exception as e:
        print("stream init failed:", e)
        return None


def stream_write_safe(stream, img):
    if stream is None:
        return
    try:
        stream.write(img.to_jpeg(quality=STREAM_JPEG_QUALITY))
    except Exception as e:
        print("stream write failed:", e)


def init_uart_safe():
    try:
        err.check_raise(
            pinmap.set_pin_function(UART_TX_PIN, UART_TX_FUNCTION),
            "set UART0 TX failed",
        )
        err.check_raise(
            pinmap.set_pin_function(UART_RX_PIN, UART_RX_FUNCTION),
            "set UART0 RX failed",
        )
        port = uart.UART(UART_DEVICE, UART_BAUDRATE)
        print(
            "uart ready: {}={} {}={} {} {}".format(
                UART_TX_PIN,
                UART_TX_FUNCTION,
                UART_RX_PIN,
                UART_RX_FUNCTION,
                UART_DEVICE,
                UART_BAUDRATE,
            )
        )
        return port
    except Exception as e:
        print("uart init failed:", e)
        return None


def send_x_packet(port, x_offset_px, sequence, detected):
    value = int(round(x_offset_px))
    value = max(-UART_OFFSET_LIMIT_PX, min(UART_OFFSET_LIMIT_PX, value))

    if USE_CALIBRATED_MM_0P1:
        payload = value  # MaixCAM already encoded the position in 0.1 mm.
        flags = UART_FLAG_BALL_VALID | UART_FLAG_POSITION_MM_0P1
    else:
        payload = value  # Legacy signed pixel offset; ESP32 converts to mm.
        flags = UART_FLAG_BALL_VALID if detected else 0

    position = payload & 0xFFFF
    packet = [
        UART_FRAME_START,
        UART_FRAME_TYPE,
        flags,
        sequence & 0xFF,
        position & 0xFF,
        (position >> 8) & 0xFF,
    ]
    checksum = sum(packet) & 0xFF

    if port is not None:
        try:
            port.write(bytes(packet + [checksum]))
        except Exception as e:
            print("uart write failed:", e)

    return value


model_path = find_model_path()
detector = nn.YOLOv5(model=model_path)
cam = camera.Camera(CAMERA_WIDTH, CAMERA_HEIGHT, detector.input_format(), buff_num=2)
dis = display.Display()
serial0 = init_uart_safe()
stream = init_stream_safe()

crop_height = CROP_TOP_HEIGHT + CROP_BOTTOM_HEIGHT
crop_y = cam.height() // 2 - CROP_TOP_HEIGHT - 30
crop_y = max(0, min(cam.height() - crop_height, crop_y))
crop_y_in_model = (detector.input_height() - crop_height) // 2

# The YOLOv5 model takes 448x448. Keep the 40-pixel track ROI at its original
# size and place it in the vertical center; the surrounding image stays black.
img_ai = image.Image(
    detector.input_width(),
    detector.input_height(),
    detector.input_format(),
)
img_ai.draw_rect(
    0,
    0,
    detector.input_width(),
    detector.input_height(),
    color=image.Color.from_rgb(0, 0, 0),
    thickness=-1,
)

kalman_x = SimpleKalman(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE)
kalman_y = SimpleKalman(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE)
kalman_w = SimpleKalman(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE)
kalman_h = SimpleKalman(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE)
missed_frames = 0
display_frame_count = 0
stream_frame_count = 0
fps_frame_count = 0
fps_start_ms = time.ticks_ms()
frame_id = 0
uart_sequence = 0

print("model:", model_path)
print("camera: {}x{} crop y={} h={}".format(cam.width(), cam.height(), crop_y, crop_height))
print("model input: {}x{}".format(detector.input_width(), detector.input_height()))

try:
    while not app.need_exit():
        frame_id += 1
        display_frame_count += 1
        stream_frame_count += 1
        show_frame = display_frame_count >= DISPLAY_INTERVAL
        stream_frame = stream_frame_count >= STREAM_INTERVAL

        img = cam.read()
        img_crop = img.crop(0, crop_y, img.width(), crop_height)
        img_ai.draw_image(0, crop_y_in_model, img_crop)

        objs = detector.detect(img_ai, conf_th=DETECTION_CONFIDENCE, iou_th=IOU_TH)
        mapped_objs = map_objs_to_crop(
            objs,
            img_crop.width(),
            img_crop.height(),
            detector.input_width(),
            crop_y_in_model,
        )
        x_offset_px = 0
        ball_box = None
        if mapped_objs:
            x, y, w, h, class_id, score = max(mapped_objs, key=lambda item: item[5])
            center_x = kalman_x.update(x + w * 0.5)
            center_y = kalman_y.update(y + h * 0.5)
            smooth_w = max(1, int(kalman_w.update(w) + 0.5))
            smooth_h = max(1, int(kalman_h.update(h) + 0.5))
            smooth_x = int(center_x - smooth_w * 0.5 + 0.5)
            smooth_y = int(center_y - smooth_h * 0.5 + 0.5)
            smooth_x = max(0, min(img_crop.width() - smooth_w, smooth_x))
            smooth_y = max(0, min(img_crop.height() - smooth_h, smooth_y))
            output_x = smooth_x + smooth_w // 2
            x_offset_px = output_x - img_crop.width() // 2
            ball_box = (smooth_x, smooth_y, smooth_w, smooth_h)
            missed_frames = 0
        else:
            missed_frames += 1
            if missed_frames >= KALMAN_RESET_FRAMES:
                kalman_x.reset()
                kalman_y.reset()
                kalman_w.reset()
                kalman_h.reset()

        detected = ball_box is not None
        sent_x_offset = send_x_packet(serial0, x_offset_px * X_OFFSET_SIGN,
                                      uart_sequence, detected)
        uart_sequence = (uart_sequence + 1) & 0xFF

        if show_frame or stream_frame:
            draw_preview(img, crop_y, crop_height, ball_box)

        if show_frame:
            dis.show(img, fit=image.Fit.FIT_FILL)
            display_frame_count = 0

        if stream_frame:
            stream_write_safe(stream, img)
            stream_frame_count = 0

        fps_frame_count += 1
        now_ms = time.ticks_ms()
        elapsed_ms = now_ms - fps_start_ms
        if elapsed_ms >= FPS_PRINT_INTERVAL_MS:
            fps = fps_frame_count * 1000.0 / elapsed_ms
            print(
                "FPS: {:.1f} detected={} x_offset_px={} sent={}".format(
                    fps,
                    int(detected),
                    x_offset_px,
                    sent_x_offset,
                )
            )
            fps_frame_count = 0
            fps_start_ms = now_ms

        if frame_id % 300 == 0:
            gc.collect()
finally:
    stream = None
    serial0 = None
    dis = None
    cam = None
    detector = None
    gc.collect()
