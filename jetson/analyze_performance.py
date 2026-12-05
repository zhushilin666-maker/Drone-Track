"""Summarize the JSONL produced by dete.py; accepts older logs too."""

import argparse
import json
from pathlib import Path

from performance import PerformanceSummary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--skip", type=int, default=30, help="跳过前多少条预热记录")
    args = parser.parse_args()
    if args.skip < 0:
        parser.error("skip 必须非负")
    summary = PerformanceSummary(skip=args.skip)
    with args.log.open(encoding="utf-8") as source:
        for number, line in enumerate(source, 1):
            if line.strip():
                try:
                    summary.add(json.loads(line))
                except (ValueError, TypeError) as exc:
                    parser.error(f"第 {number} 行日志无效: {exc}")
    print(json.dumps(summary.result(), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
