"""保留原 USB 摄像头 + 串口入口，运行无人机检测与跟踪。"""

from drone_tracking import main


if __name__ == "__main__":
    raise SystemExit(main(default_source="0"))
