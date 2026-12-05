"""Validate image sizes against fixed TensorRT export metadata before GPU startup."""

import json
import struct


def image_size(values):
    values = [values] if isinstance(values, int) else list(values)
    if len(values) == 1:
        values *= 2
    if len(values) != 2 or any(not isinstance(v, int) or v <= 0 or v % 32 for v in values):
        raise ValueError("imgsz 需为一个或两个正整数（高 宽），且均为 32 的倍数")
    return values


def resolve_image_size(model_path, requested):
    metadata = None
    if model_path.suffix == ".engine":
        with model_path.open("rb") as source:
            header = source.read(4)
            if len(header) != 4:
                raise ValueError("TensorRT 引擎缺少 Ultralytics 元数据")
            length = struct.unpack("<I", header)[0]
            if not 0 < length < 100000:
                raise ValueError("TensorRT 引擎缺少有效的 Ultralytics 元数据")
            metadata = json.loads(source.read(length))
    expected = image_size(metadata["imgsz"]) if metadata and "imgsz" in metadata else None
    chosen = image_size(requested) if requested is not None else expected or [640, 640]
    if expected and not metadata.get("args", {}).get("dynamic", False) and chosen != expected:
        raise ValueError(f"固定 TensorRT 引擎输入为 {expected}（高 宽），请求为 {chosen}；"
                         "请重新导出对应引擎，或省略 --imgsz 自动读取")
    return chosen
