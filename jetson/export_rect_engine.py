"""Export a separate fixed-shape FP16 engine without overwriting existing models."""

import argparse
from pathlib import Path
import shutil
import tempfile

from inference_config import image_size


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, default=root / "mode/7/best.pt")
    parser.add_argument("--output", type=Path, default=root / "mode/7/best_480x640_fp16.engine")
    parser.add_argument("--imgsz", type=int, nargs=2, default=[480, 640], metavar=("HEIGHT", "WIDTH"))
    parser.add_argument("--device", default="0")
    parser.add_argument("--workspace", type=float, default=1.0, help="TensorRT workspace GiB")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("输出已存在，请指定新的 --output；原模型不会被覆盖")
    if not args.weights.is_file():
        parser.error(f"权重不存在: {args.weights}")
    if not 0 < args.workspace < float("inf"):
        parser.error("workspace 必须是正的有限数")
    try:
        size = image_size(args.imgsz)
    except ValueError as exc:
        parser.error(str(exc))
    from ultralytics import YOLO

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="drone-export-", dir=args.output.parent) as directory:
        weights = Path(directory) / "model.pt"
        shutil.copy2(args.weights, weights)
        exported = YOLO(str(weights), task="detect").export(
            format="engine", imgsz=size, half=True, batch=1, dynamic=False,
            simplify=False, nms=False, device=args.device, workspace=args.workspace)
        # Exclusive creation also protects against another export finishing first.
        with Path(exported).open("rb") as source, args.output.open("xb") as target:
            shutil.copyfileobj(source, target)
    print(f"已导出独立引擎: {args.output}，输入（高 宽）: {size}")


if __name__ == "__main__":
    main()
