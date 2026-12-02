"""检查车载比赛配置。尺寸和端口必须来自实际组装。"""

import json
import math
from pathlib import Path

from chassis_test import BAUD_RATE, BUSINESS_BAUD_RATES
from run_course import STATIONS


EXAMPLE = Path(__file__).with_name("competition.example.json")


def load(path):
    path = Path(path).expanduser().resolve()
    with path.open(encoding="utf-8-sig") as stream:
        data = json.load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"{path.name} 根节点须为 JSON 对象")
    return data


def measurement(value, name, minimum, maximum):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or not minimum <= value <= maximum):
        raise ValueError(f"{name} 须是 {minimum} 至 {maximum} 的实测或设定数值")
    return value


def chassis_baud(io):
    value = io.get("chassis_baud", BAUD_RATE)
    if type(value) is not int or value not in BUSINESS_BAUD_RATES:
        raise ValueError("底盘 USART1 的 chassis_baud 须为 115200 或 500000")
    return value


def validate(config, live=False):
    if config.get("schema") != 1 or type(config.get("start_zone")) is not int or config["start_zone"] not in (1, 2):
        raise ValueError("配置版本为 1，启停区须为 1 或 2")
    course = config["navigation"]
    measurement(course["body_mm"], "收拢状态车体外接正方形边长", 1, 300)
    measurement(course["clearance_mm"], "通道余量 mm", 1, 40)
    measurement(course["yaw_tolerance_deg"], "行驶航向误差 °", 1, 8)
    measurement(course["station_tolerance_mm"], "到站误差 mm", 1, 10)
    measurement(course["linear_mm_s"], "线速度 mm/s", 10, 800)
    measurement(course["angular_deg_s"], "角速度 °/s", 5, 180)
    for name in STATIONS:
        x, y, angle = course["stations"][name]
        measurement(x, name + " X", 1, 2399)
        measurement(y, name + " Y", 1, 2399)
        if angle not in (0, 90, 180, 270):
            raise ValueError(name + " 朝向须为 0、90、180、270 度")
        if name.startswith("start") and (x, y) != STATIONS[name]:
            raise ValueError("启停区坐标须为题图中心，实车放置与之对齐")
    if not live:
        return
    if config.get("field_validated") is not True:
        raise ValueError("现场车道、底盘坐标、停位和安全余量尚未实测确认")
    io = config["io"]
    chassis_baud(io)
    if io.get("display_verified_12mm") is not True:
        raise ValueError("须实测车载显示字体高度达到 12 mm 并确认全程可见")
    for key in ("start_gpio", "estop_gpio", "display_font_px"):
        if type(io.get(key)) is not int:
            raise ValueError(f"缺少实接的 {key}")
    if (not 0 <= io["start_gpio"] <= 27 or not 0 <= io["estop_gpio"] <= 27
            or io["start_gpio"] == io["estop_gpio"] or io["display_font_px"] < 16):
        raise ValueError("GPIO 编号须不同且有效，屏幕字高像素须有效")
    use_maix = io.get("vision_port") is not None
    vision_keys = ("vision_port",) if use_maix else ("vision_directory", "perception_file")
    for key in ("chassis_port", "radar_port", "arm_file", *vision_keys):
        if not isinstance(io.get(key), str) or not io[key].strip():
            raise ValueError(f"缺少现场配置 {key}")
    validate_radar(config["radar"], (1, 2))
    ports = [io["chassis_port"], io["radar_port"]]
    if use_maix:
        ports.append(io["vision_port"])
    elif io.get("scanner_port"):
        ports.append(io["scanner_port"])
    if len({str(Path(port).resolve()) for port in ports}) != len(ports):
        raise ValueError("各串口设备的物理端口必须独立")


def validate_radar(radar, zones, *, require_coverage=True):
    if require_coverage and radar.get("scan_validated") is not True:
        raise ValueError("雷达须在所用启停区完成坐标、遮挡和障碍覆盖验证")
    if type(radar["node"]) is not int or not 1 <= radar["node"] <= 254:
        raise ValueError("雷达节点 ID 需在 1–254 范围")
    a, b, tx, c, d, ty = radar["field_transform"]
    if (any(type(v) is not int or v not in (-1, 0, 1) for v in (a, b, c, d))
            or abs(a * d - b * c) != 1 or a * c + b * d):
        raise ValueError("雷达坐标转换须为正交轴交换/翻转及现场平移")
    measurement(tx, "雷达到场地图 X 平移", -3000, 3000)
    measurement(ty, "雷达到场地图 Y 平移", -3000, 3000)
    measurement(radar["obstacle_pad_mm"], "障碍定位误差余量 mm", 1, 60)
    count = radar.get("expected_obstacle_count")
    if count is not None and (type(count) is not int or not 0 <= count <= 27):
        raise ValueError("已核对的障碍数量须是 0 至 27 的整数，未知时使用 null")
    for number in zones:
        zone = str(number)
        pose = radar["expected_pose"][zone]
        if not isinstance(pose, (list, tuple)) or len(pose) != 3:
            raise ValueError(f"雷达区 {zone} 缺少上位机回读的 [X, Y, 航向]")
        x, y, heading = pose
        measurement(x, f"雷达区 {zone} X", -200, 500)
        measurement(y, f"雷达区 {zone} Y", 1900 if zone == "1" else -200, 2600 if zone == "1" else 500)
        measurement(heading, f"雷达区 {zone} 航向", 0, 360)
