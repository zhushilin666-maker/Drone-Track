"""Build a separate FP16 TensorRT engine from the existing ONNX, preserving FP32 IO."""

import argparse
import json
from pathlib import Path
import struct


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--onnx', type=Path, default=root / 'mode/7/best.onnx')
    parser.add_argument('--metadata-engine', type=Path, default=root / 'mode/7/best.engine')
    parser.add_argument('--output', type=Path, default=root / 'mode/7/best_fp16.engine')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; choose a new --output path')
    import tensorrt as trt
    with args.metadata_engine.open('rb') as source:
        length = struct.unpack('<I', source.read(4))[0]
        if not 0 < length < 100000:
            raise ValueError('Invalid Ultralytics engine metadata')
        metadata = json.loads(source.read(length))
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    if not builder.platform_has_fast_fp16:
        raise RuntimeError('Device does not report fast FP16 support')
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    onnx_parser = trt.OnnxParser(network, logger)
    if not onnx_parser.parse_from_file(str(args.onnx)):
        raise RuntimeError('\n'.join(str(onnx_parser.get_error(i)) for i in range(onnx_parser.num_errors)))
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
    config.set_flag(trt.BuilderFlag.FP16)
    print('Building FP16 engine from', args.onnx, flush=True)
    engine = builder.build_serialized_network(network, config)
    if engine is None:
        raise RuntimeError('TensorRT engine build failed')
    metadata.setdefault('args', {})['half'] = True
    metadata['precision_note'] = 'FP16 internal layers, original ONNX IO types retained'
    encoded = json.dumps(metadata).encode('utf-8')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation ensures the original engine can never be overwritten.
    with args.output.open('xb') as target:
        target.write(struct.pack('<I', len(encoded)))
        target.write(encoded)
        target.write(bytes(engine))
    print('Saved:', args.output, flush=True)


if __name__ == '__main__':
    main()
