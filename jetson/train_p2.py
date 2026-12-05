"""Check YOLO11n-P2 now; train a separate model when field data is available."""

import argparse
import json
import os
from pathlib import Path
import tempfile


ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="仅 CPU 结构/权重兼容检查，不训练、不保存模型")
    parser.add_argument("--config", type=Path, default=ROOT / "models/yolo11n-p2.yaml")
    parser.add_argument("--weights", type=Path, default=ROOT / "mode/7/best.pt")
    parser.add_argument("--data", type=Path, help="现场数据集 YAML，正式训练时必须显式指定")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--device", default="0")
    parser.add_argument("--project", type=Path, default=ROOT / "runs/p2")
    parser.add_argument("--name", default="drone_p2")
    parser.add_argument("--report", type=Path, help="结构检查 JSON 报告，拒绝覆盖")
    args = parser.parse_args()
    if not args.config.is_file() or not args.weights.is_file():
        parser.error("模型配置或本地预训练权重不存在")
    if min(args.epochs, args.imgsz, args.batch) < 1 or args.workers < 0 or args.imgsz % 32:
        parser.error("epochs/imgsz/batch 必须为正，imgsz 为 32 倍数，workers 非负")
    if args.report and args.report.exists():
        parser.error("报告已存在，请选择新的 --report")
    if not args.check:
        if args.data is None or not args.data.is_file():
            parser.error("正式训练需要 --data 指定已准备好的现场数据集 YAML")
        import yaml
        with args.data.open(encoding="utf-8") as source:
            dataset = yaml.safe_load(source)
        names = dataset.get("names", {}) if isinstance(dataset, dict) else {}
        names = list(names.values()) if isinstance(names, dict) else names
        if (not isinstance(names, (list, tuple)) or len(names) != 1
                or str(names[0]).lower() not in {"drone", "uav", "无人机"}
                or dataset.get("nc", 1) != 1):
            parser.error("P2 入口需要单类别 drone/uav/无人机 数据集，保持当前推理接口兼容")
        if Path(args.name).name != args.name or args.name in {"", ".", ".."}:
            parser.error("name 只能为单个目录名")
        if (args.project / args.name).exists():
            parser.error("训练目录已存在，请指定新的 --name；已有权重不会覆盖")
    os.environ.setdefault("YOLO_CONFIG_DIR", str(Path(tempfile.gettempdir()) / "drone-p2-ultralytics"))
    os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "drone-p2-matplotlib"))
    from ultralytics import YOLO

    if args.check:
        import torch
        torch.set_num_threads(2)

    model = YOLO(str(args.config), task="detect")
    model.load(str(args.weights))
    if args.check:
        import torch
        network = model.model.float().cpu().eval()
        check_size = min(128, args.imgsz)
        with torch.inference_mode():
            outputs = network(torch.zeros(1, 3, check_size, check_size))
        prediction = outputs[0] if isinstance(outputs, (tuple, list)) else outputs
        strides = [int(v) for v in network.stride.tolist()]
        if strides != [4, 8, 16, 32] or prediction.shape[1] != 5:
            raise RuntimeError(f"P2 检测结构不符合预期: stride={strides}, output={prediction.shape}")
        source = model.ckpt["model"].state_dict()
        target = network.state_dict()
        compatible = sum(key in target and value.shape == target[key].shape for key, value in source.items())
        report = dict(config=str(args.config), pretrained=str(args.weights), strides=strides,
                      parameters=sum(p.numel() for p in network.parameters()),
                      check_input=[1, 3, check_size, check_size], check_output=list(prediction.shape),
                      compatible_state_entries=compatible, target_state_entries=len(target),
                      expected_candidates=sum((args.imgsz // stride) ** 2 for stride in strides),
                      deployment_ready=False, trained=False,
                      note="仅验证结构和兼容权重加载；新增检测头尚未训练，不可用于评估识别精度。")
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            with args.report.open("x", encoding="utf-8") as output:
                json.dump(report, output, ensure_ascii=False, indent=2)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return
    # A fresh directory is reserved before training; no existing run is reused.
    (args.project / args.name).mkdir(parents=True, exist_ok=False)
    model.train(data=str(args.data.resolve()), epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                workers=args.workers, device=args.device, project=str(args.project.resolve()),
                name=args.name, exist_ok=True, seed=0, deterministic=True, close_mosaic=10)


if __name__ == "__main__":
    main()
