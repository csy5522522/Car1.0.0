import time
import cv2
import numpy as np
from .settings import finite_number


def points_array(points, minimum=4):
    value = np.asarray(points, dtype=np.float64)
    if value.ndim != 2 or value.shape[1] != 2 or len(value) < minimum:
        raise ValueError("坐标必须是至少%d个[x,y]点" % minimum)
    if not np.isfinite(value).all():
        raise ValueError("坐标含无效数")
    return value


def apply_homography(matrix, points):
    p = points_array(points, 1)
    h = np.asarray(matrix, dtype=np.float64)
    homogeneous = np.column_stack((p, np.ones(len(p)))) @ h.T
    if np.any(np.abs(homogeneous[:, 2]) < 1e-8):
        raise ValueError("点靠近透视映射奇点")
    return homogeneous[:, :2] / homogeneous[:, 2:3]


def fit_plane(src, dst, image_size, intrinsics_id=None):
    src, dst = points_array(src), points_array(dst)
    if len(src) != len(dst):
        raise ValueError("像素点与毫米点数量不一致")
    width, height = image_size
    if np.any(src < 0) or np.any(src[:, 0] >= width) or np.any(src[:, 1] >= height):
        raise ValueError("像素坐标超出图像")
    src_hull = cv2.convexHull(src.astype(np.float32))
    dst_hull = cv2.convexHull(dst.astype(np.float32))
    if cv2.contourArea(src_hull) < 400 or cv2.contourArea(dst_hull) < 25:
        raise ValueError("标定区域过小或点近似共线")
    if len(src) == 4:
        # Both quadrilaterals must follow corresponding perimeter order.
        if not cv2.isContourConvex(src.astype(np.float32)) or not cv2.isContourConvex(dst.astype(np.float32)):
            raise ValueError("四个点必须按对应的顺时针边界顺序选择，不能交叉")
    h, inliers = cv2.findHomography(src, dst, 0)
    if h is None or not np.isfinite(h).all() or abs(np.linalg.det(h)) < 1e-12:
        raise ValueError("无法求解平面映射")
    fit_error = np.linalg.norm(apply_homography(h, src) - dst, axis=1)
    return {"h": h.tolist(), "src": src.tolist(), "dst": dst.tolist(),
            "image_size": [int(width), int(height)], "intrinsics_id": intrinsics_id,
            "fit_error_mm": float(fit_error.max()), "validated": False,
            "validation": None, "frame": "user_defined_plane",
            "created_at": time.time()}


def validate_plane(model, pixels, expected, limit_mm=2.0):
    pixels, expected = points_array(pixels, 3), points_array(expected, 3)
    if len(pixels) != len(expected):
        raise ValueError("验证点数量不一致")
    training = np.asarray(model["src"])
    if np.any(np.linalg.norm(pixels[:, None] - training[None], axis=2).min(axis=1) < 3):
        raise ValueError("验证点必须独立于拟合点，请选新的已知位置")
    if not all(point_in_domain(model, p) for p in pixels):
        raise ValueError("验证点必须位于标定区域内")
    errors = np.linalg.norm(apply_homography(model["h"], pixels) - expected, axis=1)
    limit_mm = finite_number(limit_mm, "误差限", .1, 20)
    return {"pixels": pixels.tolist(), "expected_mm": expected.tolist(),
            "errors_mm": errors.tolist(), "max_error_mm": float(errors.max()),
            "rms_mm": float(np.sqrt(np.mean(errors ** 2))), "limit_mm": limit_mm,
            "passed": bool(errors.max() <= limit_mm), "checked_at": time.time()}


def point_in_domain(model, point):
    hull = cv2.convexHull(np.asarray(model["src"], dtype=np.float32))
    return cv2.pointPolygonTest(hull, tuple(map(float, point)), False) >= 0


def project_point(model, point, image_size, intrinsics_id):
    if not model:
        return None, "未建立当前平面映射"
    if list(image_size) != model["image_size"]:
        return None, "图像分辨率与标定不一致"
    if model.get("intrinsics_id") != intrinsics_id:
        return None, "内参变化，必须重新标定平面"
    if not point_in_domain(model, point):
        return None, "目标超出标定覆盖区域"
    result = apply_homography(model["h"], [point])[0].tolist()
    return result, "" if model.get("validated") else "毫米结果仅预览，尚未独立验证"


class IntrinsicCalibration:
    def __init__(self):
        self.samples = []
        self.image_size = None
        self.board = None

    def capture(self, image, board):
        cols, rows = int(board["cols"]), int(board["rows"])
        if not (3 <= cols <= 20 and 3 <= rows <= 20):
            raise ValueError("棋盘格内角点数量需在3到20之间")
        finite_number(board["square_mm"], "方格尺寸", 1, 100)
        size = (image.shape[1], image.shape[0])
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            raise ValueError("未找到完整棋盘格；请确认内角点数量，并让棋盘全部入镜")
        corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1),
                                  (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
        signature = (cols, rows, float(board["square_mm"]))
        if self.samples and (size != self.image_size or signature != self.board):
            raise ValueError("棋盘或分辨率变化，请先清空采样")
        if self.samples and min(float(np.sqrt(np.mean((corners - old) ** 2)))
                                for old in self.samples) < 8:
            raise ValueError("与已有样本太相似，请改变棋盘位置、距离或倾角")
        self.samples.append(corners)
        self.image_size, self.board = size, signature
        return len(self.samples)

    def solve(self):
        if len(self.samples) < 10:
            raise ValueError("至少需要10张不同姿态的有效棋盘图，建议15到25张")
        cols, rows, square = self.board
        obj = np.zeros((rows * cols, 3), np.float32)
        obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
        rms, k, dist, rv, tv = cv2.calibrateCamera(
            [obj.copy() for _ in self.samples], self.samples, self.image_size, None, None)
        if not np.isfinite(k).all() or not np.isfinite(dist).all() or rms > 1.5:
            raise ValueError("重投影误差过大，请补充清晰、覆盖画面边缘的样本")
        return {"id": str(time.time_ns()), "k": k.tolist(), "dist": dist.tolist(),
                "image_size": list(self.image_size), "rms_px": float(rms),
                "sample_count": len(self.samples), "board": list(self.board)}


def calibration_target_svg():
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">',
             '<rect width="210" height="297" fill="white"/>',
             '<g font-family="sans-serif" fill="black" font-size="4">',
             '<text x="7" y="10">CAR VISION / Print at 100% actual size. No fit-to-page.</text>',
             '<text x="7" y="17">Chessboard: 9 x 6 inner corners. Square: 20.00 mm.</text>',
             '<text x="7" y="24">Plane target: A(0,0), B(100,0), C(100,60), D(0,60).</text></g>']
    for y in range(7):
        for x in range(10):
            if (x + y) % 2 == 0:
                parts.append('<rect x="%d" y="%d" width="20" height="20" fill="black"/>' %
                             (5 + 20 * x, 35 + 20 * y))
    parts += ['<path d="M55 210H155V270H55Z" fill="none" stroke="black" stroke-width=".2"/>',
              '<g font-family="sans-serif" font-size="4" fill="black">']
    for x, y, label in [(55, 210, 'A'), (155, 210, 'B'), (155, 270, 'C'), (55, 270, 'D'),
                        (80, 225, 'E(25,15)'), (130, 225, 'F(75,15)'), (105, 255, 'G(50,45)')]:
        parts.append('<circle cx="%s" cy="%s" r="1" fill="black"/><text x="%s" y="%s">%s</text>' %
                     (x, y, x + 2, y - 2, label))
    parts += ['</g><path d="M55 285H155M55 282V288M155 282V288" stroke="black" stroke-width=".3"/>',
              '<text x="85" y="293" font-family="sans-serif" font-size="4">Check: 100 mm</text></svg>']
    return ''.join(parts)
