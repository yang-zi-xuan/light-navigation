"""Fixed-shape FP32 TensorRT inference with reusable CUDA buffers."""

import ctypes as ct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import tensorrt as trt


class TensorRTSession:
    def __init__(self, engine_path):
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(Path(engine_path).read_bytes())
        if self.engine is None:
            raise RuntimeError(f"Cannot load TensorRT engine: {engine_path}")
        self.context = self.engine.create_execution_context()
        self.cuda = ct.CDLL("libcudart.so.11.0")
        signatures = {
            "cudaMalloc": [ct.POINTER(ct.c_void_p), ct.c_size_t],
            "cudaMallocHost": [ct.POINTER(ct.c_void_p), ct.c_size_t],
            "cudaFree": [ct.c_void_p],
            "cudaFreeHost": [ct.c_void_p],
            "cudaStreamCreate": [ct.POINTER(ct.c_void_p)],
            "cudaStreamDestroy": [ct.c_void_p],
            "cudaStreamSynchronize": [ct.c_void_p],
            "cudaMemcpyAsync": [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int, ct.c_void_p],
        }
        for name, args in signatures.items():
            function = getattr(self.cuda, name)
            function.argtypes = args
            function.restype = ct.c_int
        self.cuda.cudaGetErrorString.argtypes = [ct.c_int]
        self.cuda.cudaGetErrorString.restype = ct.c_char_p
        self.stream = ct.c_void_p()
        self.host_allocations = []
        self.device_allocations = []
        self.buffers = {}
        self.inputs = []
        self.outputs = []
        try:
            self._call("cudaStreamCreate", ct.byref(self.stream))
            for index in range(self.engine.num_bindings):
                name = self.engine.get_binding_name(index)
                shape = tuple(self.engine.get_binding_shape(index))
                if self.engine.get_binding_dtype(index) != trt.float32 or any(dim <= 0 for dim in shape):
                    raise ValueError(f"TensorRT requires fixed FP32 bindings: {name} {shape}")
                size = int(np.prod(shape))
                host, device = ct.c_void_p(), ct.c_void_p()
                self._call("cudaMallocHost", ct.byref(host), size * 4)
                self.host_allocations.append(host)
                self._call("cudaMalloc", ct.byref(device), size * 4)
                self.device_allocations.append(device)
                array = np.ctypeslib.as_array((ct.c_float * size).from_address(host.value)).reshape(shape)
                self.buffers[name] = (array, host, device)
                values = self.inputs if self.engine.binding_is_input(index) else self.outputs
                values.append(SimpleNamespace(name=name, shape=shape))
        except Exception:
            self.close()
            raise
        self.bindings = [pointer.value for pointer in self.device_allocations]

    def _call(self, name, *args):
        status = getattr(self.cuda, name)(*args)
        if status:
            raise RuntimeError(f"{name}: {self.cuda.cudaGetErrorString(status).decode()}")

    def get_inputs(self):
        return self.inputs

    def get_outputs(self):
        return self.outputs

    def run(self, output_names, inputs):
        for value in self.inputs:
            array, host, device = self.buffers[value.name]
            np.copyto(array, inputs[value.name], casting="no")
            self._call("cudaMemcpyAsync", device, host, array.nbytes, 1, self.stream)
        if not self.context.execute_async_v2(self.bindings, self.stream.value):
            raise RuntimeError("TensorRT execution failed")
        for value in self.outputs:
            array, host, device = self.buffers[value.name]
            self._call("cudaMemcpyAsync", host, device, array.nbytes, 2, self.stream)
        self._call("cudaStreamSynchronize", self.stream)
        return [self.buffers[name][0].copy() for name in (output_names or [v.name for v in self.outputs])]

    def close(self):
        if self.stream.value:
            self._call("cudaStreamSynchronize", self.stream)
        self.context = None
        for pointer in self.device_allocations:
            self._call("cudaFree", pointer)
        self.device_allocations.clear()
        self.buffers.clear()
        for pointer in self.host_allocations:
            self._call("cudaFreeHost", pointer)
        self.host_allocations.clear()
        if self.stream.value:
            self._call("cudaStreamDestroy", self.stream)
            self.stream = ct.c_void_p()
        self.engine = None
        self.runtime = None
