"""Deterministic synthetic tracking comparison; no camera, GPU or motor access."""

import argparse
import json
from pathlib import Path
import time

import numpy as np

from byte_tracking import ByteTrackDroneTracker
from tracking_core import DroneTracker


def box(cx, cy=0.5, width=0.04, height=0.05, score=0.7):
    return [cx-width/2, cy-height/2, cx+width/2, cy+height/2, score]


def scenarios():
    samples = []
    for frame in range(61):
        a, b = 0.2 + frame*0.01, 0.8 - frame*0.01
        rows = [box(b, score=0.8 if frame < 2 else 0.99)]
        if frame not in {20, 21, 22}:
            rows.append(box(a, score=0.95 if frame < 2 else 0.7))
        if frame == 30:
            rows = rows[:1]
        samples.append((frame*0.04, rows, (a, 0.5), (b, 0.5)))
    yield "crossing_and_short_miss", samples
    samples = []
    timestamp = 0
    for frame in range(70):
        timestamp += [0.016, 0.025, 0.05, 0.02][frame % 4]
        a = 0.15 + timestamp*0.3
        rows = [box(0.85, 0.7, score=0.6)]
        if frame not in {30, 31, 32}:
            rows.append(box(a, width=10/640, height=10/480,
                            score=0.15 if 15 <= frame < 25 else 0.95))
        samples.append((timestamp, rows, (a, 0.5), (0.85, 0.7)))
    yield "tiny_target_variable_dt", samples
    samples = []
    for frame in range(70):
        a = 0.2 + min(frame, 70-frame)*0.008
        cy = 0.5 + 0.02*np.sin(frame/10)
        samples.append((frame*0.03, [box(a, cy, score=0.95), box(0.85, 0.75, score=0.7)],
                        (a, cy), (0.85, 0.75)))
    yield "motion_reversal", samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/tracker_comparison.json"))
    parser.add_argument("--repetitions", type=int, default=5)
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("repetitions 必须为正")
    if args.output.exists():
        parser.error("输出已存在，请指定新的 --output")
    results = []
    for scenario, samples in scenarios():
        for name, tracker_type in [("simple", DroneTracker), ("bytetrack", ByteTrackDroneTracker)]:
            latencies, quality = [], None
            for repetition in range(args.repetitions):
                tracker = tracker_type(confirm_frames=2)
                valid = wrong = changes = 0
                previous_id = None
                for timestamp, detections, intended, distractor in samples:
                    start = time.perf_counter_ns()
                    observation = tracker.update(detections, timestamp)
                    latencies.append((time.perf_counter_ns() - start) / 1e6)
                    if observation.valid:
                        valid += 1
                        center = np.array(observation.raw_center)
                        if (np.linalg.norm(np.array(intended) - distractor) > 0.001
                                and np.linalg.norm(center - intended) > np.linalg.norm(center - distractor)):
                            wrong += 1
                        if previous_id is not None and previous_id != observation.track_id:
                            changes += 1
                        previous_id = observation.track_id
                if repetition == 0:
                    quality = dict(frames=len(samples), valid_frames=valid,
                                   invalid_frames=len(samples)-valid,
                                   wrong_target_observations=wrong, lock_id_changes=changes)
            result = dict(scenario=scenario, tracker=name, **quality,
                          update_ms=dict(p50=round(float(np.median(latencies)), 4),
                                         p95=round(float(np.percentile(latencies, 95)), 4)))
            results.append(result)
            print(f"{scenario} / {name}: valid={valid}/{len(samples)}, wrong={wrong}, "
                  f"update P95={result['update_ms']['p95']:.3f} ms")
    report = dict(note="固定合成轨迹，只验证这些条件下的行为和 CPU 开销，不代表实飞精度或检测帧率。",
                  repetitions=args.repetitions, results=results)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as target:
        json.dump(report, target, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    main()
