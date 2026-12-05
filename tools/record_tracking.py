"""Record F407 tracking diagnostics as timestamped JSON lines.

Example: python tools/record_tracking.py --port COM33 --output tracking.jsonl
"""
import argparse
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="F407 USART6 serial port")
    parser.add_argument("--output", required=True, type=Path, help="new JSONL output file")
    parser.add_argument("--duration", type=float, default=30.0, help="recording time in seconds")
    parser.add_argument("--interval", type=float, default=0.25, help="interval between requests in seconds")
    args = parser.parse_args()
    if args.duration <= 0 or args.interval < 0.2:
        parser.error("duration must be positive and interval must be at least 0.2 seconds")

    with args.output.open("x", encoding="utf-8") as output:
        with serial.Serial(port=None, baudrate=115200, timeout=0.02, write_timeout=0.5) as port:
            port.port = args.port
            port.dtr = False
            port.rts = False
            port.open()
            started = time.monotonic()
            deadline = started + args.duration
            index = 0
            while time.monotonic() < deadline:
                request_at = time.monotonic()
                port.reset_input_buffer()
                port.write(b"TRACKSTAT\r\n")
                response = bytearray()
                response_deadline = request_at + 1.0
                complete = False
                while time.monotonic() < response_deadline:
                    response.extend(port.read(port.in_waiting or 1))
                    if re.search(rb"^GYRO_mdps=[^\n]*\n", response, re.MULTILINE):
                        complete = True
                        break
                finished_at = time.monotonic()
                record = {
                    "sample": index,
                    "utc": datetime.now(timezone.utc).isoformat(),
                    "request_elapsed_ms": round((request_at - started) * 1000),
                    "response_elapsed_ms": round((finished_at - started) * 1000),
                    "complete": complete,
                    "response": response.decode("ascii", errors="replace"),
                }
                output.write(json.dumps(record, ensure_ascii=False) + "\n")
                output.flush()
                index += 1
                remaining = request_at + args.interval - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
            print(f"Recorded {index} samples to {args.output}")


if __name__ == "__main__":
    main()
