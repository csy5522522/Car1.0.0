"""Local YOLO instance segmentation; never substitute color blobs for a failed model."""
from pathlib import Path
import time

import numpy as np


def model_path(value):
    path = Path(str(value)).expanduser()
    return path.resolve() if path.is_absolute() else (Path(__file__).parent / path).resolve()


def check_model_path(value, imgsz=None):
    path = model_path(value)
    if path.is_dir():
        if not all((path / name).is_file() for name in ("model.ncnn.param", "model.ncnn.bin", "metadata.yaml")):
            raise ValueError("NCNN模型目录缺少param、bin或metadata.yaml")
        import yaml
        metadata = yaml.safe_load((path / "metadata.yaml").read_text(encoding="utf-8"))
        if not isinstance(metadata, dict) or metadata.get("task") != "segment":
            raise ValueError("NCNN目录不是实例分割模型")
        exported_size = metadata.get("imgsz")
        if imgsz is not None and exported_size != [int(imgsz), int(imgsz)]:
            raise ValueError("NCNN固定输入尺寸与设置不同，请使用匹配尺寸或重新导出模型")
    elif not path.is_file() or path.suffix.lower() not in {".pt", ".onnx"}:
        raise ValueError("请选择已存在的YOLO分割权重（.pt、.onnx或NCNN目录）")
    return path


class YoloSegmenter:
    def __init__(self, factory=None):
        self.factory = factory
        self.model = None
        self.signature = None
        self.status = {"backend": "yolo", "ready": False, "model": "", "inference_ms": None}

    def segment(self, image, options):
        started = time.monotonic()
        self.status.update(model=str(options["model"]), error="")
        try:
            path = check_model_path(options["model"], options["imgsz"])
            marker = path / "metadata.yaml" if path.is_dir() else path
            signature = (str(path), marker.stat().st_mtime_ns)
            if signature != self.signature:
                self.status["ready"] = False
                self.model = None
                if self.factory is None:
                    # Dependencies and weights are installed by setup, not by a camera thread.
                    import os
                    os.environ["YOLO_AUTOINSTALL"] = "false"
                    try:
                        from ultralytics import YOLO
                    except ImportError as error:
                        raise ValueError("YOLO环境未安装，请使用requirements-yolo.txt配置独立环境") from error
                    factory = YOLO
                else:
                    factory = self.factory
                candidate = factory(str(path), task="segment")
                if candidate.task != "segment":
                    raise ValueError("该模型是检测/分类模型；轮廓识别必须使用-seg分割权重")
                self.model, self.signature = candidate, signature
            results = self.model.predict(source=image, imgsz=int(options["imgsz"]),
                                         conf=float(options["confidence"]), iou=float(options["iou"]),
                                         max_det=int(options["max_det"]), device="cpu",
                                         retina_masks=True, rect=False, verbose=False, save=False)
            instances = []
            for result in results:
                boxes = result.boxes
                if boxes is None or len(boxes) == 0:
                    continue
                if result.masks is None:
                    raise ValueError("模型返回了目标框但没有分割掩膜，请检查分割模型和导出格式")
                masks = result.masks.data.cpu().numpy()
                classes = boxes.cls.cpu().numpy()
                scores = boxes.conf.cpu().numpy()
                if len(masks) != len(classes) or len(scores) != len(classes):
                    raise ValueError("模型掩膜与目标数量不一致")
                for mask, category, score in zip(masks, classes, scores):
                    if mask.shape != image.shape[:2]:
                        raise ValueError("模型掩膜未对齐原始画面，拒绝输出错误像素定位")
                    if not np.isfinite(mask).all() or not np.isfinite([category, score]).all():
                        raise ValueError("模型输出包含无效数值")
                    category = int(category)
                    names = result.names
                    name = names.get(category, str(category)) if isinstance(names, dict) else names[category]
                    instances.append({"mask": (mask > .5).astype(np.uint8), "class_id": category,
                                      "class_name": str(name), "confidence": round(float(score), 4)})
            self.status.update(ready=True, inference_ms=round((time.monotonic()-started)*1000, 1),
                               instances=len(instances))
            return instances
        except Exception as error:
            self.status.update(ready=False, error=str(error), instances=0)
            raise
