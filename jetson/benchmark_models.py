"""Compare fixed TensorRT engines on identical, interleaved validation images."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np

from inference_config import resolve_image_size
from performance import PerformanceSummary


def match_boxes(predicted, truth, threshold=0.5):
    """Greedy, descending-IoU, one-to-one matching; coordinates are xyxy."""
    if not len(predicted) or not len(truth):
        return []
    intersection = np.prod(np.maximum(0, np.minimum(predicted[:, None, 2:4], truth[None, :, 2:4])
                                      - np.maximum(predicted[:, None, :2], truth[None, :, :2])), axis=2)
    areas_a = np.prod(predicted[:, 2:4] - predicted[:, :2], axis=1)
    areas_b = np.prod(truth[:, 2:4] - truth[:, :2], axis=1)
    ious = intersection / np.maximum(areas_a[:, None] + areas_b[None, :] - intersection, 1e-9)
    pairs = np.argwhere(ious >= threshold)
    pairs = sorted(pairs, key=lambda pair: ious[tuple(pair)], reverse=True)
    used_a, used_b, matches = set(), set(), []
    for a, b in pairs:
        if a not in used_a and b not in used_b:
            used_a.add(a)
            used_b.add(b)
            matches.append((int(a), int(b), float(ious[a, b])))
    return matches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, nargs="+", required=True)
    parser.add_argument("--backends", choices=("ultralytics", "tensorrt"), nargs="+", default=["ultralytics"])
    parser.add_argument("--images", type=Path, default=Path("../data/yahboom_data/drone1_data/val/images"))
    parser.add_argument("--samples", type=int, default=153)
    parser.add_argument("--frame-size", type=int, nargs=2, default=[480, 640], metavar=("HEIGHT", "WIDTH"))
    parser.add_argument("--warmup", type=int, default=20)
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--output", type=Path, default=Path("output/model_comparison.json"))
    parser.add_argument("--pipeline-source", type=Path, help="额外测量同一离线视频的完整处理链")
    parser.add_argument("--pipeline-frames", type=int, default=180)
    parser.add_argument("--pipeline-video", action="store_true", help="额外比较开启录像时的处理链")
    parser.add_argument("--pipeline-trackers", choices=("simple", "bytetrack"), nargs="+", default=["simple"])
    parser.add_argument("--pipeline-tracking-defaults", action="store_true",
                        help="使用运行时默认的保留/确认/续跟参数，而非模型速度对照参数")
    parser.add_argument("--baseline-entry", type=Path, help="可选的改造前 dete.py 副本，用第一个模型对照")
    args = parser.parse_args()
    if args.samples < 1 or args.warmup < 0 or not 0 < args.conf <= 1:
        parser.error("samples/conf 必须为正，warmup 必须非负，conf 不超过 1")
    if args.pipeline_frames < 2:
        parser.error("pipeline-frames 必须至少为 2")
    if min(args.frame_size) < 1:
        parser.error("frame-size 必须为正")
    if args.output.exists():
        parser.error("输出已存在，请指定新的 --output")
    files = sorted(p for p in args.images.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"})
    if not files:
        parser.error("未找到验证图片")
    files = [files[i] for i in np.linspace(0, len(files)-1, min(args.samples, len(files)), dtype=int)]
    os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "drone-benchmark-mpl"))
    os.environ.setdefault("YOLO_CONFIG_DIR", str(Path(tempfile.gettempdir()) / "drone-benchmark-ultralytics"))
    import cv2
    from ultralytics import YOLO

    frames, truths, small_masks = [], [], []
    for path in files:
        image = cv2.imread(str(path))
        if image is None:
            parser.error(f"无法读取图片: {path}")
        dimensions = [args.frame_size[1], args.frame_size[0]]
        frames.append(cv2.resize(image, tuple(dimensions)))
        label = args.images.parent / "labels" / (path.stem + ".txt")
        if not label.is_file():
            parser.error(f"标注不存在: {label}")
        rows = [list(map(float, line.split())) for line in label.read_text().splitlines() if line.strip()]
        rows = np.asarray(rows).reshape(-1, 5)
        rows = rows[rows[:, 0] == 0]
        centers, sizes = rows[:, 1:3] * dimensions, rows[:, 3:5] * dimensions
        truths.append(np.column_stack((centers-sizes/2, centers+sizes/2)))
        small_masks.append(np.min(sizes, axis=1) < 16)

    models, options, results, model_cases = [], [], [], []
    for backend in args.backends:
        model_cases.extend((path, backend) for path in args.models)
    for path, backend in model_cases:
        if backend == "tensorrt":
            from tensorrt_detector import TensorRTDetector
            model = TensorRTDetector(path)
        else:
            model = YOLO(str(path), task="detect")
        option = dict(imgsz=resolve_image_size(path, None), conf=args.conf, iou=0.45,
                      classes=[0], max_det=50, verbose=False, device=0)
        warm = model.predict(frames[0], **option)[0]
        if len(warm.names) != 1 and str(warm.names[0]).lower() not in {"drone", "uav", "无人机", "target"}:
            parser.error("此对比工具仅支持单类或类别 0 为无人机的检测模型")
        for i in range(args.warmup):
            model.predict(frames[i % len(frames)], **option)
        models.append(model)
        options.append(option)
        results.append(dict(model=str(path), backend=backend, imgsz=option["imgsz"], timings={}, tp=0, fp=0, fn=0,
                            small_tp=0, small_gt=0, predictions=0, reference_matched=0, reference_total=0,
                            matched_ious=[], same_engine_matched=0, same_engine_reference_total=0,
                            same_engine_ious=[], same_engine_max_confidence_difference=0.0))

    for index, (frame, truth, small) in enumerate(zip(frames, truths, small_masks)):
        predictions = {}
        # Alternate which engine runs first to reduce order/clock bias.
        for model_index in (range(len(models)) if index % 2 == 0 else reversed(range(len(models)))):
            start = time.perf_counter_ns()
            result = models[model_index].predict(frame, **options[model_index])[0]
            elapsed = (time.perf_counter_ns() - start) / 1e6
            data = result.boxes.data.cpu().numpy() if result.boxes is not None else np.empty((0, 6))
            boxes = data[:, :4]
            predictions[model_index] = data
            report = results[model_index]
            values = dict(model_call_ms=elapsed, **{f"{k}_ms": v for k, v in result.speed.items()})
            for key, value in values.items():
                report["timings"].setdefault(key, []).append(value)
            matches = match_boxes(boxes, truth)
            report["tp"] += len(matches)
            report["fp"] += len(boxes) - len(matches)
            report["fn"] += len(truth) - len(matches)
            report["small_tp"] += sum(bool(small[b]) for _, b, _ in matches)
            report["small_gt"] += int(small.sum())
            report["predictions"] += len(boxes)
        for model_index, report in enumerate(results):
            matches = match_boxes(predictions[model_index], predictions[0])
            report["reference_matched"] += len(matches)
            report["reference_total"] += len(predictions[0])
            report["matched_ious"].extend(iou for _, _, iou in matches)
            same_reference = next((i for i, (path, backend) in enumerate(model_cases)
                                   if path == model_cases[model_index][0] and backend == "ultralytics"), None)
            if same_reference is not None:
                same_matches = match_boxes(predictions[model_index], predictions[same_reference])
                report["same_engine_matched"] += len(same_matches)
                report["same_engine_reference_total"] += len(predictions[same_reference])
                report["same_engine_ious"].extend(iou for _, _, iou in same_matches)
                for a, b, _ in same_matches:
                    difference = abs(float(predictions[model_index][a, 4]) - float(predictions[same_reference][b, 4]))
                    report["same_engine_max_confidence_difference"] = max(
                        difference, report["same_engine_max_confidence_difference"])

    for report in results:
        report["timings"] = {key: dict(p50=round(float(np.median(values)), 3),
                                           p95=round(float(np.percentile(values, 95)), 3))
                               for key, values in report["timings"].items()}
        report["precision_at_threshold"] = round(report["tp"] / max(1, report["tp"] + report["fp"]), 4)
        report["recall_at_threshold"] = round(report["tp"] / max(1, report["tp"] + report["fn"]), 4)
        report["small_recall_at_threshold"] = (round(report["small_tp"] / report["small_gt"], 4)
                                          if report["small_gt"] else None)
        ious = report.pop("matched_ious")
        report["reference_iou_median"] = round(float(np.median(ious)), 4) if ious else None
        report["reference_iou_min"] = round(float(np.min(ious)), 6) if ious else None
        same = report.pop("same_engine_ious")
        report["same_engine_iou_min"] = round(float(np.min(same)), 6) if same else None
    report = dict(samples=len(files), sample_files=[p.name for p in files], conf=args.conf,
                  iou=0.45, match_iou=0.5, image_size=args.frame_size, warmup=args.warmup,
                  note="离线图片模型调用对比；召回率为固定阈值的标注匹配结果，不是 mAP 或现场跟踪精度。",
                  models=results)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.pipeline_source:
        entry = Path(__file__).resolve().parent / "dete.py"
        cases = [(f"current_{index}_{backend}_{tracker}", entry, path, backend, tracker)
                 for index, (path, backend) in enumerate(model_cases) for tracker in args.pipeline_trackers]
        if args.baseline_entry:
            cases.insert(0, ("before", args.baseline_entry, args.models[0], "ultralytics", "simple"))
        pipeline_results = []
        for name, script, path, backend, tracker in cases:
            for video in ([False, True] if args.pipeline_video else [False]):
                label = name + ("_video" if video else "_headless")
                log = args.output.with_name(args.output.stem + "_" + label + ".jsonl")
                output = log.with_suffix(".mp4")
                if log.exists() or (video and output.exists()):
                    parser.error(f"基准输出已存在: {log}")
                command = [sys.executable, str(script.resolve()), "--source", str(args.pipeline_source.resolve()),
                           "--model", str(path.resolve()), "--no-serial", "--no-display",
                           "--conf", str(args.conf), "--max-frames", str(args.pipeline_frames),
                           "--log", str(log.resolve())]
                if not args.pipeline_tracking_defaults:
                    command += ["--hold-ms", "0", "--smooth-ms", "0"]
                if script == entry:
                    command += ["--backend", backend, "--tracker", tracker]
                    if not args.pipeline_tracking_defaults:
                        command += ["--track-conf", str(args.conf), "--confirm-frames", "1", "--scale-gate", "0"]
                if video:
                    command += ["--output", str(output.resolve())]
                print(f"完整链路基准: {label}", flush=True)
                completed = subprocess.run(command, text=True, capture_output=True)
                if completed.returncode:
                    raise RuntimeError(f"{label} 失败:\n{completed.stdout}\n{completed.stderr}")
                summary = PerformanceSummary(skip=30)
                with log.open(encoding="utf-8") as source:
                    for line in source:
                        summary.add(json.loads(line))
                pipeline_results.append(dict(name=label, model=str(path), backend=backend, tracker=tracker,
                                             tracking_defaults=args.pipeline_tracking_defaults, log=str(log),
                                             command=command, **summary.result()))
        report["pipeline_results"] = pipeline_results
    with args.output.open("x", encoding="utf-8") as target:
        json.dump(report, target, ensure_ascii=False, indent=2)
    print(f"对比完成：{len(files)} 张图片，报告 {args.output}")
    for result in results:
        timing = result["timings"]["model_call_ms"]
        print(f"  {result['backend']} {result['model']}: P50={timing['p50']:.3f} ms，"
              f"P95={timing['p95']:.3f} ms，TP/FP/FN={result['tp']}/{result['fp']}/{result['fn']}，"
              f"相对首模型匹配 {result['reference_matched']}/{result['reference_total']}")
    for result in report.get("pipeline_results", []):
        print(f"  {result['name']}: {result['processed_fps']:.2f} FPS，"
              f"age P95={result['timings_ms']['age_ms']['p95']:.3f} ms")


if __name__ == "__main__":
    main()
