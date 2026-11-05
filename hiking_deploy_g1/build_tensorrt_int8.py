"""Build a calibrated INT8/FP16 engine with FP32 I/O on TensorRT 8.5."""
import argparse
import ctypes as ct
from pathlib import Path

import numpy as np
import tensorrt as trt


class NpzCalibrator(trt.IInt8EntropyCalibrator2):
    def __init__(self, network, path):
        super().__init__()
        self.data = {}
        with np.load(path, allow_pickle=False) as archive:
            for index in range(network.num_inputs):
                tensor = network.get_input(index)
                shape = tuple(tensor.shape)
                if tensor.dtype != trt.float32 or shape[0] != 1 or any(d <= 0 for d in shape):
                    raise ValueError(f"Expected fixed batch-one FP32 input: {tensor.name} {shape}")
                values = np.asarray(archive[tensor.name], dtype=np.float32)
                if values.ndim == len(shape) and values.shape[1:] == shape[1:]:
                    values = values[:, None]
                if values.shape[1:] != shape or len(values) == 0 or not np.isfinite(values).all():
                    raise ValueError(f"{tensor.name}: expected [N, {shape}], got {values.shape}; values must be finite")
                self.data[tensor.name] = np.ascontiguousarray(values)
        lengths = {len(values) for values in self.data.values()}
        if len(lengths) != 1:
            raise ValueError("All calibration inputs must contain the same number of samples")
        self.count = lengths.pop()
        self.index = 0
        self.error = None
        self.cuda = ct.CDLL("libcudart.so.11.0")
        self.cuda.cudaMalloc.argtypes = [ct.POINTER(ct.c_void_p), ct.c_size_t]
        self.cuda.cudaMemcpy.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int]
        self.cuda.cudaFree.argtypes = [ct.c_void_p]
        self.cuda.cudaGetErrorString.argtypes = [ct.c_int]
        self.cuda.cudaGetErrorString.restype = ct.c_char_p
        self.buffers = {}
        try:
            for name, values in self.data.items():
                pointer = ct.c_void_p()
                self.check(self.cuda.cudaMalloc(ct.byref(pointer), values[0].nbytes))
                self.buffers[name] = pointer
        except Exception:
            self.close()
            raise
        print(f"Calibration: {path}, {self.count} samples", flush=True)

    def check(self, status):
        if status:
            raise RuntimeError(self.cuda.cudaGetErrorString(status).decode())

    def get_batch_size(self):
        return 1

    def get_batch(self, names):
        if self.index == self.count:
            return None
        try:
            for name in names:
                values = self.data[name][self.index]
                self.check(self.cuda.cudaMemcpy(self.buffers[name], ct.c_void_p(values.ctypes.data), values.nbytes, 1))
            self.index += 1
            return [self.buffers[name].value for name in names]
        except Exception as exc:
            self.error = exc
            return None

    def read_calibration_cache(self):
        return None

    def write_calibration_cache(self, cache):
        pass

    def close(self):
        for pointer in self.buffers.values():
            self.check(self.cuda.cudaFree(pointer))
        self.buffers.clear()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("onnx", type=Path)
    parser.add_argument("engine", type=Path)
    parser.add_argument("calibration", type=Path)
    args = parser.parse_args()
    logger = trt.Logger(trt.Logger.INFO)
    trt.init_libnvinfer_plugins(logger, "")
    builder = trt.Builder(logger)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    onnx_parser = trt.OnnxParser(network, logger)
    if not onnx_parser.parse_from_file(str(args.onnx)):
        raise RuntimeError("\n".join(str(onnx_parser.get_error(i)) for i in range(onnx_parser.num_errors)))
    for index in range(network.num_inputs):
        tensor = network.get_input(index)
        shape = tuple(tensor.shape)
        if shape and shape[0] == -1:
            tensor.shape = (1, *shape[1:])
    config = builder.create_builder_config()
    config.clear_flag(trt.BuilderFlag.TF32)
    config.set_flag(trt.BuilderFlag.INT8)
    config.set_flag(trt.BuilderFlag.FP16)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
    calibrator = NpzCalibrator(network, args.calibration)
    config.int8_calibrator = calibrator
    try:
        engine = builder.build_serialized_network(network, config)
        if calibrator.error is not None:
            raise calibrator.error
        if engine is None:
            raise RuntimeError("INT8 engine build failed")
        if calibrator.index != calibrator.count:
            raise RuntimeError(f"Calibration incomplete: {calibrator.index}/{calibrator.count} samples")
        args.engine.parent.mkdir(parents=True, exist_ok=True)
        args.engine.write_bytes(bytes(engine))
        print(f"INT8 engine saved: {args.engine}", flush=True)
    finally:
        calibrator.close()


if __name__ == "__main__":
    main()
