"""USB drone observations for a moving gimbal, with explicit validity, timing and IMU GMC."""

import argparse
from collections import deque
from contextlib import ExitStack
from pathlib import Path
import sys
import time

import numpy as np

from async_outputs import AsyncJSONLog, AsyncVideoWriter
from drone_protocol import encode_observation
from imu_protocol import F407SerialReceiver
from inference_config import image_size, resolve_image_size
from latest_frame import Frame, LatestFrameReader
from motion_compensation import MotionCompensator
from performance import PerformanceSummary
from tracking_core import DroneTracker, Status, Track, clean_detections, pick_detection

ROOT = Path(__file__).resolve().parent
WINDOW = "Drone Tracking"
DIFF_WINDOW = "Aligned Frame Diff (IMU GMC)"


def _default_model():
    for candidate in (
        ROOT / "mode/7/best_480x640_fp16.engine",
        ROOT / "mode/7/best_fp16.engine",
        ROOT / "mode/7/best.engine",
        ROOT / "best.engine",
    ):
        if candidate.is_file():
            return candidate
    return ROOT / "best.engine"


def parser(default_source="0"):
    p = argparse.ArgumentParser(description="USB 无人机视觉：q 退出，r 重新自动选取，鼠标左键指定目标")
    p.add_argument("--model", type=Path, default=_default_model(),
                   help="默认优先使用 480x640 矩形 FP16 引擎，其次 best_fp16.engine / best.engine")
    p.add_argument("--source", default=default_source, help="USB 编号、视频路径、流地址或 csi")
    p.add_argument("--sensor-id", type=int, default=0)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=float, default=120 if default_source != "csi" else 30, help="请求的相机帧率 / 视频备用帧率")
    p.add_argument("--imgsz", type=int, nargs="+", help="推理尺寸：一个边长或 高 宽；默认读取引擎元数据")
    p.add_argument("--conf", type=float, default=0.25, help="新目标锁定置信度")
    p.add_argument("--track-conf", type=float, default=0.1, help="已锁定目标续跟最低置信度，不高于 conf")
    p.add_argument("--tracker", choices=("simple", "bytetrack"), default="simple",
                   help="simple 为原关联；bytetrack 为按真实时间更新的多目标关联（支持 IMU GMC）")
    p.add_argument("--track-buffer-ms", type=float, default=1000,
                   help="ByteTrack 轨迹池保留时间，下限为 hold-ms；不延长有效控制观测")
    p.add_argument("--iou", type=float, default=0.45)
    p.add_argument("--class-id", type=int, help="默认查找 drone/uav 类别")
    p.add_argument("--hold-ms", type=float, default=250, help="漏检身份保留时间；0 表示立即允许重选")
    p.add_argument("--confirm-frames", type=int, default=2, help="新目标连续确认帧数；鼠标指定立即锁定")
    p.add_argument("--reacquire", choices=("auto", "manual"), default="auto", help="超时自动重选，或等待鼠标/r")
    p.add_argument("--smooth-ms", type=float, default=15, help="位置平滑时间常数，0 表示原始观测")
    p.add_argument("--gate", type=float, default=0.18, help="归一化中心关联距离上限")
    p.add_argument("--scale-gate", type=float, default=2.5, help="按框对角线限制关联距离的倍数，0 关闭")
    p.add_argument("--ambiguity", type=float, default=0.015, help="两个候选评分过近时放弃本帧关联，0 关闭")
    p.add_argument("--max-age-ms", type=float, default=150, help="主机取帧到发送前的最大有效时长")
    p.add_argument("--device", help="推理设备，例如 0 或 cpu")
    p.add_argument("--backend", choices=("auto", "ultralytics", "tensorrt"), default="auto",
                   help="默认 engine 直接 TensorRT，其他格式 Ultralytics；可显式切换")
    p.add_argument("--serial-port", default="/dev/ttyTHS1")
    p.add_argument("--no-serial", action="store_true")
    p.add_argument("--baudrate", type=int, default=460800, help="F407 USART1 波特率，v1 协议默认 460800")
    # Route C: IMU Homography GMC & aligned frame-diff options
    p.add_argument("--no-imu-gmc", action="store_true", help="禁用 IMU 旋转单应性运动补偿")
    p.add_argument("--cam-delay-ms", type=float, default=15.0, help="相机曝光到主机读帧的固定延迟估计 (ms)")
    p.add_argument("--fx", type=float, help="相机水平焦距像素值（默认取图像宽度）")
    p.add_argument("--fy", type=float, help="相机垂直焦距像素值（默认等于 fx）")
    p.add_argument("--cx", type=float, help="相机光心 X 像素坐标（默认宽度/2）")
    p.add_argument("--cy", type=float, help="相机光心 Y 像素坐标（默认高度/2）")
    p.add_argument("--imu-axes", default="+x,+y,+z", help="IMU 到相机光学坐标轴映射，如 '-y,-x,+z'")
    p.add_argument("--show-diff", action="store_true", help="调试窗口：显示 IMU 对齐后的帧差图验证对齐精度")
    p.add_argument("--diff-filter-conf", type=float, default=0.0,
                   help="低于此置信度的候选框需满足帧差运动能量阈值才保留；0 表示关闭")
    p.add_argument("--diff-threshold", type=float, default=12.0, help="帧差运动能量阈值 (0-255)")
    p.add_argument("--output", type=Path, help="标注视频路径")
    p.add_argument("--log", type=Path, help="逐帧 JSONL 日志路径")
    p.add_argument("--log-detections", action="store_true", help="日志额外记录全部候选框")
    p.add_argument("--stats-skip", type=int, default=30, help="性能统计跳过的初始帧数，不影响检测和日志")
    p.add_argument("--no-display", action="store_true")
    p.add_argument("--display-fps", type=float, default=30, help="预览刷新上限，独立于检测帧率")
    p.add_argument("--max-frames", type=int)
    return p


def resolve_class(names, requested):
    names = {int(k): v for k, v in names.items()} if isinstance(names, dict) else dict(enumerate(names))
    if requested is not None:
        if requested not in names:
            raise ValueError(f"模型不存在类别 {requested}: {names}")
        return requested
    ids = [i for i, name in names.items() if str(name).lower() in {"drone", "uav", "无人机", "target"}]
    if len(ids) == 1:
        return ids[0]
    if len(names) == 1:
        return next(iter(names))
    raise ValueError(f"无法唯一确定无人机类别 {names}，请指定无人机模型或 --class-id")


class MouseSelection:
    def __init__(self):
        self.detections = []
        self.width = self.height = 1
        self.timestamp = 0.0
        self.pending = None

    def callback(self, event, x, y, flags, userdata):
        if event == 1:  # OpenCV EVENT_LBUTTONDOWN
            detection = pick_detection(self.detections, (x / self.width, y / self.height))
            if detection is not None:
                self.pending = detection, self.timestamp


def annotate(cv2, frame, detections, track, metrics, range_label="Range: -- m (no data)"):
    height, width = frame.shape[:2]
    for detection in detections:
        x1, y1, x2, y2 = (detection[:4] * [width, height, width, height]).astype(int)
        cv2.rectangle(frame, (x1, y1), (x2, y2), (150, 150, 150), 1)
    cv2.drawMarker(frame, (width // 2, height // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    color = (0, 220, 0) if track.valid else (0, 180, 255)
    if track.valid:
        x1, y1, x2, y2 = (np.array(track.box) * [width, height, width, height]).astype(int)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        center = tuple((np.array(track.center) * [width, height]).astype(int))
        raw = tuple((np.array(track.raw_center) * [width, height]).astype(int))
        cv2.circle(frame, center, 4, color, -1)
        cv2.drawMarker(frame, raw, (255, 0, 255), cv2.MARKER_CROSS, 10, 1)
    ex, ey = track.error
    imu_win = metrics.get("imu_window_ms")
    imu_text = f"IMU:ok win={imu_win:.1f}ms" if imu_win is not None else "IMU:--"
    lines = [
        f"{track.status.name} ID:{track.track_id} T:{metrics.get('association_track_id', 0)} valid:{int(track.valid)} conf:{track.confidence:.2f}",
        f"LOOP FPS:{metrics['loop_fps']:.1f} infer:{metrics['inference_ms']:.1f}ms age:{metrics['age_ms']:.1f}ms",
        f"error x:{ex:+.3f} y:{ey:+.3f} skipped:{metrics['skipped_frames']} {imu_text}",
        "r: reselect  click: select box  q: quit",
    ]
    for index, text in enumerate(lines):
        cv2.putText(frame, text, (10, 54 + 23 * index), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = min(0.6, max(0.25, (width - 20) / max(1, cv2.getTextSize(range_label, font, 1, 1)[0][0])))
    (text_width, text_height), baseline = cv2.getTextSize(range_label, font, scale, 1)
    x = max(5, width - text_width - 10)
    y = 24
    cv2.rectangle(frame, (x - 5, y - text_height - 5), (width - 5, y + baseline + 5), (0, 0, 0), -1)
    cv2.putText(frame, range_label, (x, y), font, scale, (0, 255, 255), 1, cv2.LINE_AA)


def run(args):
    import cv2

    if not args.model.is_file():
        raise FileNotFoundError(f"模型文件不存在: {args.model}")
    imgsz = resolve_image_size(args.model, args.imgsz)
    started_ns = time.monotonic_ns()
    backend = ("tensorrt" if args.model.suffix == ".engine" else "ultralytics") if args.backend == "auto" else args.backend
    if backend == "tensorrt":
        if args.model.suffix != ".engine":
            raise ValueError("--backend tensorrt 需要 .engine；PT 模型使用 --backend ultralytics")
        from tensorrt_detector import TensorRTDetector
        model = TensorRTDetector(args.model, device=args.device or "0")
    else:
        from ultralytics import YOLO
        model = YOLO(str(args.model), task="detect")
    options = dict(conf=args.track_conf, iou=args.iou, imgsz=imgsz, max_det=50, verbose=False)
    if args.device is not None:
        options["device"] = args.device
    warmup = model.predict(np.zeros((args.height, args.width, 3), dtype=np.uint8), **options)[0]
    class_id = resolve_class(warmup.names, args.class_id)
    options["classes"] = [class_id]
    print(f"模型: {args.model}，路径: {backend}，类别: {warmup.names[class_id]}；跟踪期间请保持焦距固定")
    tracker_class = DroneTracker
    tracker_options = {}
    if args.tracker == "bytetrack":
        from byte_tracking import ByteTrackDroneTracker
        tracker_class = ByteTrackDroneTracker
        tracker_options["buffer_seconds"] = args.track_buffer_ms / 1000
    tracker = tracker_class(args.hold_ms / 1000, args.gate, args.smooth_ms / 1000, args.ambiguity,
                            acquire_confidence=args.conf, track_confidence=args.track_conf,
                            confirm_frames=args.confirm_frames, scale_gate=args.scale_gate,
                            auto_reacquire=args.reacquire == "auto", **tracker_options)
    print(f"跟踪: {args.tracker}，身份保留 {args.hold_ms:g} ms，新目标确认 {args.confirm_frames} 帧")
    stats = PerformanceSummary(skip=args.stats_skip)
    periods = deque(maxlen=30)
    mouse = MouseSelection()
    frames = sequence = last_frame_id = skipped_total = 0
    last_loop_start = last_host_ns = None
    last_display_ns = 0
    writer = None
    serial_port = None
    f407_rx = None
    compensator = None

    def send(track, sample=None):
        nonlocal sequence
        now_ns = time.monotonic_ns()
        host_ns = sample.host_ns if sample is not None else now_ns
        age_ms = max(0.0, (now_ns - host_ns) / 1e6)
        if track.valid and age_ms > args.max_age_ms:
            track = Track(Status.STALE, track_id=track.track_id)
        packet = encode_observation(track, sequence, sample.frame_id if sample else 0,
                                    (host_ns - started_ns) // 1_000_000, int(age_ms))
        write_start = time.monotonic_ns()
        if serial_port is not None:
            if f407_rx is not None:
                f407_rx.record_dtrk_tx(sequence, (write_start - started_ns) / 1e6, len(packet))
                written = f407_rx.write_packet(packet)
            else:
                written = serial_port.write(packet)
            if written != len(packet):
                raise RuntimeError("串口未完整发送观测报文")
        sent_sequence = sequence
        sequence = (sequence + 1) & 0xFFFFFFFF
        return track, age_ms, sent_sequence, (time.monotonic_ns() - write_start) / 1e6

    with ExitStack() as resources:
        if not args.no_serial:
            import serial
            # Short read timeout (5ms) lets the dedicated RX thread timestamp T4 accurately without CPU spin.
            serial_port = serial.Serial(args.serial_port, args.baudrate, timeout=0.005, write_timeout=0.05)
            resources.callback(serial_port.close)
            f407_rx = F407SerialReceiver(serial_port, started_ns, baudrate=args.baudrate)
            resources.callback(f407_rx.close)
        try:
            send(Track())
            camera = None
            if args.source == "csi":
                fps = int(round(args.fps))
                max_exp_ns = min(444_401_000, max(100_000, int(1e9 / fps) - 500_000))
                if args.width <= 960 and args.height <= 600:
                    sensor_mode, cap_w, cap_h = 1, 960, 600
                else:
                    sensor_mode, cap_w, cap_h = 0, 1920, 1200
                gst = (
                    f"nvarguscamerasrc sensor-id={args.sensor_id} sensor-mode={sensor_mode} "
                    f'exposuretimerange="14000 {max_exp_ns}" gainrange="1.7 16" ! '
                    f"video/x-raw(memory:NVMM), width={cap_w}, height={cap_h}, format=NV12, framerate={fps}/1 ! "
                    f"nvvidconv ! video/x-raw, width={args.width}, height={args.height}, format=BGRx ! "
                    f"videoconvert ! video/x-raw, format=BGR ! "
                    f"appsink drop=true max-buffers=1 sync=false"
                )
                capture = cv2.VideoCapture(gst, cv2.CAP_GSTREAMER)
                if not capture.isOpened():
                    capture.release()
                    raise RuntimeError(f"无法打开 CSI 摄像头 (sensor-id={args.sensor_id})")
            else:
                source = int(args.source) if args.source.isdecimal() else args.source
                usb = isinstance(source, int) or args.source.startswith("/dev/video")
                capture = cv2.VideoCapture(source, cv2.CAP_V4L2) if usb else cv2.VideoCapture(source)
                if not capture.isOpened():
                    capture.release()
                    raise RuntimeError(f"无法打开视频源: {args.source}")
                if usb:
                    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
                    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
                    capture.set(cv2.CAP_PROP_FPS, args.fps)
                    capture.set(cv2.CAP_PROP_BUFFERSIZE, 2)
            source_fps = capture.get(cv2.CAP_PROP_FPS)
            source_fps = source_fps if np.isfinite(source_fps) and source_fps > 0 else args.fps
            reported_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) or args.width
            reported_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)) or args.height
            print(f"输入: {args.source}，设备报告 {reported_width}x{reported_height} @ {source_fps:.1f} FPS")
            is_file = args.source != "csi" and Path(args.source).is_file()
            need_diff = args.show_diff or args.diff_filter_conf > 0
            use_gmc = (not args.no_imu_gmc) and (not is_file) and (f407_rx is not None) and (
                args.tracker == "bytetrack" or need_diff
            )
            if use_gmc or need_diff:
                compensator = MotionCompensator(
                    reported_width, reported_height,
                    fx=args.fx, fy=args.fy, cx=args.cx, cy=args.cy,
                    imu_axes=args.imu_axes, use_gpu=(args.device != "cpu"),
                )
            reader = None
            if is_file:
                resources.callback(capture.release)
            else:
                read = (lambda: (True, camera.read())) if camera is not None else capture.read
                reader = LatestFrameReader(read, capture.release)
                resources.callback(reader.close)
            log = None
            if args.log:
                log = AsyncJSONLog(args.log)
                resources.callback(log.close)
            if args.output:
                def render_video(job):
                    image, candidates, observation, values, label = job
                    annotated = image.copy()
                    annotate(cv2, annotated, candidates, observation, values, label)
                    return annotated

                writer = AsyncVideoWriter(cv2, args.output, source_fps, render_video)
                resources.callback(writer.close)
            if not args.no_display:
                cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
                if args.show_diff:
                    cv2.namedWindow(DIFF_WINDOW, cv2.WINDOW_AUTOSIZE)
                resources.callback(cv2.destroyAllWindows)
                cv2.setMouseCallback(WINDOW, mouse.callback)
            while args.max_frames is None or frames < args.max_frames:
                loop_start = time.monotonic_ns()
                for sink in (log, writer):
                    if sink is not None:
                        sink.check()
                if last_loop_start is not None:
                    periods.append((loop_start - last_loop_start) / 1e9)
                last_loop_start = loop_start
                capture_start = time.monotonic_ns()
                if reader is not None:
                    sample = reader.read(after=last_frame_id)
                else:
                    success, frame = capture.read()
                    if not success:
                        if frames == 0:
                            raise RuntimeError("输入视频没有可读取的帧")
                        break
                    sample = Frame(frame, last_frame_id + 1, time.monotonic_ns())
                capture_wait_ms = (time.monotonic_ns() - capture_start) / 1e6
                skipped_total += max(0, sample.frame_id - last_frame_id - 1)
                last_frame_id = sample.frame_id
                timestamp = (sample.frame_id - 1) / source_fps if is_file else (sample.host_ns - started_ns) / 1e9
                if mouse.pending is not None:
                    detection, selected_time = mouse.pending
                    mouse.pending = None
                    if timestamp - selected_time <= max(0.5, args.hold_ms / 1000):
                        tracker.select(detection, selected_time)
                inference_start = time.monotonic_ns()
                result = model.predict(sample.image, **options)[0]
                inference_ms = (time.monotonic_ns() - inference_start) / 1e6
                copy_start = time.monotonic_ns()
                detections = np.empty((0, 5))
                boxes = result.boxes
                height, width = sample.image.shape[:2]
                if boxes is not None and len(boxes):
                    data = boxes.data.cpu().numpy()
                    data = data[data[:, -1].astype(int) == class_id]
                    coords = data[:, :4] / np.array([width, height, width, height], dtype=np.float32)
                    detections = clean_detections(np.column_stack((coords, data[:, -2])))
                result_copy_ms = (time.monotonic_ns() - copy_start) / 1e6

                # IMU Homography GMC & optional aligned frame diff
                H = None
                imu_samples_used = 0
                diff_gray = None
                if compensator is not None and f407_rx is not None and last_host_ns is not None:
                    t_prev_ms = (last_host_ns - started_ns) / 1e6 - args.cam_delay_ms
                    t_curr_ms = (sample.host_ns - started_ns) / 1e6 - args.cam_delay_ms
                    d_theta, imu_samples_used = f407_rx.integrate_gyro(t_prev_ms, t_curr_ms)
                    if d_theta is not None:
                        H = compensator.compute_homography(d_theta, cv2)
                if compensator is not None and need_diff:
                    diff_gray = compensator.aligned_frame_diff(sample.image, H, cv2)
                    if args.diff_filter_conf > 0 and len(detections):
                        kept = []
                        for row in detections:
                            if row[4] >= args.diff_filter_conf:
                                kept.append(row)
                            elif compensator.box_motion_energy(diff_gray, row[:4]) >= args.diff_threshold:
                                kept.append(row)
                        detections = np.asarray(kept, dtype=float).reshape(-1, 5) if kept else np.empty((0, 5))

                age_ms = (time.monotonic_ns() - sample.host_ns) / 1e6
                fresh = age_ms <= args.max_age_ms
                tracking_start = time.monotonic_ns()
                if not fresh:
                    track = Track(Status.STALE, track_id=tracker.track_id)
                elif args.tracker == "bytetrack":
                    track = tracker.update(detections, timestamp,
                                           homography=H, frame_size=(width, height))
                else:
                    track = tracker.update(detections, timestamp)
                tracking_ms = (time.monotonic_ns() - tracking_start) / 1e6
                track, age_ms, sent_sequence, serial_write_ms = send(track, sample)
                imu_info = f407_rx.imu_status() if f407_rx is not None else {}
                if imu_info.get("error") is not None:
                    raise RuntimeError(f"F407 串口接收线程异常: {imu_info['error']}")
                speed = getattr(result, "speed", None) or {}
                metrics = dict(loop_fps=len(periods) / sum(periods) if periods else 0.0,
                               association_track_id=getattr(tracker, "selected_id", None) or 0,
                               inference_ms=inference_ms, age_ms=age_ms, skipped_frames=skipped_total,
                               capture_wait_ms=capture_wait_ms, result_copy_ms=result_copy_ms,
                               preprocess_ms=speed.get("preprocess"), network_ms=speed.get("inference"),
                               postprocess_ms=speed.get("postprocess"), tracking_ms=tracking_ms,
                               serial_write_ms=serial_write_ms,
                               loop_period_ms=periods[-1] * 1000 if periods else None,
                               range_poll_ms=0.0,
                               imu_window_ms=imu_info.get("window_ms"),
                               imu_samples=imu_samples_used,
                               gmc_active=int(H is not None),
                               render_ms=0.0, display_ms=0.0, output_enqueue_ms=0.0,
                               host_frame_interval_ms=(sample.host_ns - last_host_ns) / 1e6 if last_host_ns else 0.0)
                last_host_ns = sample.host_ns
                display_now = not args.no_display and time.monotonic_ns() - last_display_ns >= 1e9 / args.display_fps
                range_label = (f407_rx.range_label() if f407_rx is not None else "Range: -- m (no serial)") if (display_now or writer is not None) else ""
                if display_now:
                    render_start = time.monotonic_ns()
                    annotated = sample.image.copy()
                    annotate(cv2, annotated, detections, track, metrics, range_label)
                    metrics["render_ms"] = (time.monotonic_ns() - render_start) / 1e6
                if writer is not None:
                    enqueue_start = time.monotonic_ns()
                    writer.submit((sample.image, detections, track, metrics.copy(), range_label), block=is_file)
                    metrics["output_enqueue_ms"] = (time.monotonic_ns() - enqueue_start) / 1e6
                quit_requested = False
                if not args.no_display:
                    display_start = time.monotonic_ns()
                    if display_now:
                        mouse.detections = detections if track.status != Status.STALE else []
                        mouse.height, mouse.width = annotated.shape[:2]
                        mouse.timestamp = timestamp
                        cv2.imshow(WINDOW, annotated)
                        if args.show_diff and diff_gray is not None:
                            cv2.imshow(DIFF_WINDOW, diff_gray)
                        last_display_ns = time.monotonic_ns()
                        key = cv2.waitKey(1) & 0xFF
                        quit_requested = key == ord("q")
                        if key == ord("r"):
                            tracker.reset()
                            mouse.pending = None
                    metrics["display_ms"] = (time.monotonic_ns() - display_start) / 1e6
                metrics["loop_ms"] = (time.monotonic_ns() - loop_start) / 1e6
                metrics["video_dropped"] = writer.dropped if writer else 0
                metrics["log_dropped"] = log.dropped if log else 0
                record = dict(seq=sent_sequence, frame_id=sample.frame_id,
                              host_ms=(sample.host_ns - started_ns) // 1_000_000,
                              media_ms=(sample.frame_id - 1) / source_fps * 1000 if is_file else None,
                              valid=track.valid, status_name=track.status.name,
                              tracker=args.tracker,
                              detection_count=len(detections),
                              association_reason=tracker.reason, status=int(track.status),
                              box=track.box, raw_box=track.raw_box, confidence=track.confidence,
                              track_id=track.track_id, **metrics)
                stats.add(record)
                if log:
                    if args.log_detections:
                        record["detections"] = detections.tolist()
                        if args.tracker == "bytetrack":
                            record["trajectories"] = [
                                dict(id=trajectory.identity, observed=trajectory.observed,
                                     confirmed=trajectory.confirmed, lost=trajectory.lost,
                                     raw_box=trajectory.raw_box.tolist(), confidence=trajectory.confidence)
                                for trajectory in tracker.pool.tracks.values()]
                    log.submit(record, block=is_file)
                frames += 1
                if quit_requested:
                    break
            print(f"已处理 {frames} 帧；主动跳过 {skipped_total} 个旧相机帧")
        finally:
            try:
                send(Track(Status.STOPPED))
            except Exception as exc:
                print(f"退出状态发送失败: {exc}", file=sys.stderr)
    summary = stats.result()
    print(f"性能统计：跳过前 {summary['skipped_warmup']} 帧，耗时窗口 {summary['timing_window']} 帧")
    if summary["processed_fps"] is not None:
        valid_fps = summary["valid_observation_fps"]
        valid_text = f"{valid_fps:.2f} 次/秒" if valid_fps is not None else "N/A"
        print(f"  处理吞吐: {summary['processed_fps']:.2f} FPS，有效观测: {valid_text}")
    for key in ("inference_ms", "network_ms", "loop_period_ms", "age_ms"):
        if key in summary["timings_ms"]:
            values = summary["timings_ms"][key]
            print(f"  {key}: P50={values['p50']:.2f} ms，P95={values['p95']:.2f} ms")
    print(f"后台输出丢弃：录像 {writer.dropped if writer else 0} 帧，日志 {log.dropped if log else 0} 条")


def main(default_source="0"):
    p = parser(default_source)
    args = p.parse_args()
    finite_values = (args.fps, args.conf, args.track_conf, args.iou, args.gate, args.hold_ms, args.smooth_ms,
                     args.ambiguity, args.max_age_ms, args.display_fps, args.scale_gate, args.track_buffer_ms,
                     args.cam_delay_ms, args.diff_filter_conf, args.diff_threshold)
    if not all(np.isfinite(value) for value in finite_values):
        p.error("数值参数必须是有限数")
    try:
        if args.imgsz is not None:
            args.imgsz = image_size(args.imgsz)
    except ValueError as exc:
        p.error(str(exc))
    if min(args.width, args.height, args.fps, args.baudrate, args.max_age_ms, args.display_fps, args.track_buffer_ms) <= 0:
        p.error("分辨率、帧率、imgsz、波特率和 max-age-ms 必须大于零")
    if not 0 < args.conf <= 1 or not 0 < args.iou <= 1 or not 0 < args.gate <= 2:
        p.error("conf/iou 必须在 (0,1]，gate 必须在 (0,2]")
    if not 0 < args.track_conf <= args.conf:
        p.error("track-conf 必须在 (0, conf]，确保续跟阈值不高于新目标锁定阈值")
    if min(args.hold_ms, args.smooth_ms, args.ambiguity, args.scale_gate, args.stats_skip,
           args.cam_delay_ms, args.diff_filter_conf, args.diff_threshold) < 0:
        p.error("hold-ms、smooth-ms、ambiguity、scale-gate、stats-skip 和 GMC 参数必须非负")
    if args.confirm_frames < 1:
        p.error("confirm-frames 必须大于零")
    if args.max_frames is not None and args.max_frames <= 0:
        p.error("max-frames 必须为正")
    try:
        run(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        print(f"无人机跟踪启动/运行失败: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())