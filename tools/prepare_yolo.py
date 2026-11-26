"""Download an official YOLO11 segmentation demo and optionally export for ARM CPUs.

Run with the dependencies in vision_robot/requirements-yolo.txt installed.
The COCO model is a pipeline demo, not a trained competition-material model.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", default="yolo11n-seg.pt", help="Official checkpoint name or local custom checkpoint")
    parser.add_argument("--format", choices=["pt", "ncnn"], default="ncnn")
    parser.add_argument("--imgsz", type=int, choices=[192, 256, 320, 416, 640], default=320)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[1] / "源码" / "vision_robot" / "models")
    args = parser.parse_args()
    args.output = args.output.expanduser().resolve()
    from ultralytics import YOLO
    args.output.mkdir(parents=True, exist_ok=True)
    weights = Path(args.weights)
    target = args.output / weights.name
    if weights.is_file() and weights.resolve() != target.resolve():
        shutil.copy2(weights, target)
    elif not target.exists():
        if args.weights != "yolo11n-seg.pt":
            parser.error("Custom weights must be an existing local file")
        # Ultralytics resolves this official asset from its release repository.
        model = YOLO(str(target), task="segment")
        if not target.is_file():
            checkpoint = Path(model.ckpt_path)
            if checkpoint.resolve() != target.resolve():
                shutil.copy2(checkpoint, target)
    model = YOLO(str(target), task="segment")
    if model.task != "segment":
        parser.error("A segmentation checkpoint is required")
    output = target
    if args.format == "ncnn":
        # TorchScript/pnnx can mishandle non-ASCII Windows paths. Export in a
        # temporary ASCII path, then copy the complete model directory back.
        with tempfile.TemporaryDirectory(prefix="car-yolo-export-") as folder:
            staged = Path(folder) / target.name
            shutil.copy2(target, staged)
            export_model = YOLO(str(staged), task="segment")
            spec = importlib.util.find_spec('pnnx')
            binary_name = 'pnnx.exe' if os.name == 'nt' else 'pnnx'
            binary = Path(spec.origin).parent / binary_name if spec else None
            if binary is None or not binary.is_file():
                parser.error('Install the pnnx package before exporting NCNN')
            shutil.copy2(binary, Path(folder) / binary_name)
            previous = Path.cwd()
            try:
                os.chdir(folder)
                exported = Path(export_model.export(format="ncnn", imgsz=args.imgsz, device="cpu", batch=1))
            finally:
                os.chdir(previous)
            output = args.output / exported.name
            shutil.copytree(exported, output, dirs_exist_ok=True)
    files = [target, *output.rglob('*')] if output.is_dir() else [output]
    manifest = {"weights": target.name, "format": args.format, "imgsz": args.imgsz,
                "description": "COCO demo unless replaced with a separately trained custom checkpoint",
                "files": {path.relative_to(args.output).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                          for path in files if path.is_file()}}
    (args.output / 'model-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(output)


if __name__ == '__main__':
    main()
