"""Fixed batch-1, single-class YOLO TensorRT runner with GPU preprocessing and pre-filtering.

GPU preprocessing, inference and filtered result download share one CUDA stream.
No predictions are manufactured on a miss.
"""

import json
from pathlib import Path
import struct
import time
from types import SimpleNamespace

import numpy as np

from inference_config import image_size


def letterbox(image, size, cv2):
    height, width = image.shape[:2]
    gain = min(size[0] / height, size[1] / width)
    resized = round(width * gain), round(height * gain)
    dw, dh = (size[1] - resized[0]) / 2, (size[0] - resized[1]) / 2
    if resized != (width, height):
        image = cv2.resize(image, resized, interpolation=cv2.INTER_LINEAR)
    return cv2.copyMakeBorder(image, round(dh - 0.1), round(dh + 0.1),
                              round(dw - 0.1), round(dw + 0.1), cv2.BORDER_CONSTANT,
                              value=(114, 114, 114))


def decode_selected(selected, original_shape, size, conf, iou, max_det, cv2):
    """Run CPU NMS and map pre-filtered (K, 5) [cx, cy, w, h, conf] rows to original xyxy."""
    if not len(selected):
        return np.empty((0, 6), dtype=np.float32)
    xywh = selected[:, :4].copy()
    xywh[:, :2] -= xywh[:, 2:4] / 2
    indices = cv2.dnn.NMSBoxes(xywh.tolist(), selected[:, 4].tolist(), conf, iou)
    indices = np.asarray(indices, dtype=int).reshape(-1)[:max_det]
    if not len(indices):
        return np.empty((0, 6), dtype=np.float32)
    xywh = xywh[indices]
    boxes = np.column_stack((xywh[:, :2], xywh[:, :2] + xywh[:, 2:4]))
    if original_shape[0] != size[0] or original_shape[1] != size[1]:
        gain = min(size[0] / original_shape[0], size[1] / original_shape[1])
        pad_x = round((size[1] - original_shape[1] * gain) / 2 - 0.1)
        pad_y = round((size[0] - original_shape[0] * gain) / 2 - 0.1)
        boxes -= np.array([pad_x, pad_y, pad_x, pad_y], dtype=np.float32)
        boxes /= gain
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, original_shape[1])
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, original_shape[0])
    return np.column_stack((boxes, selected[indices, 4], np.zeros(len(indices), dtype=np.float32)))


def decode_output(prediction, original_shape, size, conf, iou, max_det, cv2):
    """Single-class YOLO BCN output to original-image xyxy/conf/class rows (kept for tests)."""
    prediction = np.asarray(prediction, dtype=np.float32)
    keep = (prediction[4] > conf) & np.isfinite(prediction).all(axis=0)
    selected = prediction[:, keep].T
    return decode_selected(selected, original_shape, size, conf, iou, max_det, cv2)


class CPUData:
    def __init__(self, values):
        self.values = values

    def cpu(self):
        return self

    def numpy(self):
        return self.values


class CPUBoxes:
    def __init__(self, values):
        self.data = CPUData(values)

    def __len__(self):
        return len(self.data.values)


class TensorRTDetector:
    def __init__(self, path, device="0"):
        import cv2
        import torch
        import tensorrt as trt

        self.cv2, self.torch = cv2, torch
        device = str(device)
        if device.isdecimal():
            device = "cuda:" + device
        self.device = torch.device(device)
        if self.device.type != "cuda":
            raise ValueError("直接 TensorRT 路径需要 CUDA；CPU/PT 模型请使用 --backend ultralytics")
        torch.cuda.set_device(self.device)
        with Path(path).open("rb") as source:
            header = source.read(4)
            if len(header) != 4:
                raise ValueError("引擎缺少 Ultralytics 元数据")
            length = struct.unpack("<I", header)[0]
            if not 0 < length < 100000:
                raise ValueError("引擎元数据无效")
            metadata = json.loads(source.read(length))
            serialized = source.read()
        names = metadata.get("names", {})
        self.names = {int(k): v for k, v in names.items()} if isinstance(names, dict) else dict(enumerate(names))
        if set(self.names) != {0} or metadata.get("task") != "detect":
            raise ValueError("直接 TensorRT 路径仅支持单类别检测模型；请使用 --backend ultralytics")
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(serialized)
        if self.engine is None:
            raise RuntimeError("TensorRT 引擎反序列化失败")
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError("TensorRT 执行上下文创建失败")
        inputs, outputs = [], []
        for index in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(index)
            (inputs if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT else outputs).append(name)
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError("直接 TensorRT 路径仅支持一个输入和一个 BCN 输出")
        input_name, output_name = inputs[0], outputs[0]
        shape = tuple(self.engine.get_tensor_shape(input_name))
        output_shape = tuple(self.engine.get_tensor_shape(output_name))
        if (len(shape) != 4 or shape[:2] != (1, 3) or min(shape) <= 0
                or len(output_shape) != 3 or output_shape[:2] != (1, 5) or min(output_shape) <= 0):
            raise ValueError("直接 TensorRT 路径需要固定 batch=1、三通道输入、单类 BCN 输出")
        self.size = list(shape[2:])
        hwc_shape = (shape[2], shape[3], 3)
        input_dtype = torch.from_numpy(np.empty((), dtype=trt.nptype(self.engine.get_tensor_dtype(input_name)))).dtype
        output_dtype = torch.from_numpy(np.empty((), dtype=trt.nptype(self.engine.get_tensor_dtype(output_name)))).dtype
        if input_dtype not in (torch.float16, torch.float32) or output_dtype not in (torch.float16, torch.float32):
            raise ValueError("直接 TensorRT 路径目前支持 FP16/FP32 输入输出")
        self.input = torch.empty(shape, dtype=input_dtype, device=self.device)
        self.output = torch.empty(output_shape, dtype=output_dtype, device=self.device)
        # Pinned HWC buffer for fast contiguous memcpy from OpenCV BGR frames.
        self.host_pixels = torch.empty(hwc_shape, dtype=torch.uint8, pin_memory=True)
        self.device_pixels = torch.empty(hwc_shape, dtype=torch.uint8, device=self.device)
        self.host_array = self.host_pixels.numpy()
        self.stream = torch.cuda.Stream(device=self.device)
        self.stream.wait_stream(torch.cuda.current_stream(self.device))
        for tensor in (self.input, self.output, self.device_pixels):
            tensor.record_stream(self.stream)
        if (not self.context.set_tensor_address(input_name, self.input.data_ptr())
                or not self.context.set_tensor_address(output_name, self.output.data_ptr())):
            raise RuntimeError("无法设置 TensorRT 输入输出地址")
        self.start_event = torch.cuda.Event(enable_timing=True)
        self.preprocess_event = torch.cuda.Event(enable_timing=True)
        self.inference_event = torch.cuda.Event(enable_timing=True)
        self.download_event = torch.cuda.Event(enable_timing=True)

    def predict(self, image, conf=0.25, iou=0.45, imgsz=None, max_det=50,
                verbose=False, classes=None, device=None):
        if imgsz is not None and image_size(imgsz) != self.size:
            raise ValueError(f"引擎输入为 {self.size}，请求尺寸不一致")
        if classes is not None and list(classes) != [0]:
            raise ValueError("直接 TensorRT 路径仅支持类别 0")
        started = time.perf_counter_ns()
        if image.shape[0] == self.size[0] and image.shape[1] == self.size[1]:
            prepared = image
        else:
            prepared = letterbox(image, self.size, self.cv2)
        np.copyto(self.host_array, prepared)
        cpu_preprocess_ms = (time.perf_counter_ns() - started) / 1e6
        with self.torch.cuda.stream(self.stream):
            self.start_event.record(self.stream)
            self.device_pixels.copy_(self.host_pixels, non_blocking=True)
            # GPU-side BGR->RGB, HWC->CHW, uint8->float and /255.0 normalization.
            self.input[0].copy_(self.device_pixels.flip(-1).permute(2, 0, 1))
            self.input.mul_(1.0 / 255.0)
            self.preprocess_event.record(self.stream)
            if not self.context.execute_async_v3(stream_handle=self.stream.cuda_stream):
                raise RuntimeError("TensorRT 执行失败")
            self.inference_event.record(self.stream)
            # GPU-side confidence pre-filtering to avoid full D2H tensor download.
            out = self.output[0]
            keep = (out[4] > conf) & self.torch.isfinite(out).all(dim=0)
            selected = out[:, keep].transpose(0, 1).float().cpu().numpy()
            self.download_event.record(self.stream)
        self.stream.synchronize()
        post_start = time.perf_counter_ns()
        boxes = decode_selected(selected, image.shape[:2], self.size,
                                conf, iou, max_det, self.cv2)
        postprocess_ms = ((time.perf_counter_ns() - post_start) / 1e6
                          + self.inference_event.elapsed_time(self.download_event))
        network_ms = self.preprocess_event.elapsed_time(self.inference_event)
        speed = dict(preprocess=cpu_preprocess_ms + self.start_event.elapsed_time(self.preprocess_event),
                     inference=network_ms, postprocess=postprocess_ms)
        return [SimpleNamespace(names=self.names, boxes=CPUBoxes(boxes), speed=speed)]
