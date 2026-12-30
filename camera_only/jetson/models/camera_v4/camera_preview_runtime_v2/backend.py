"""Inference adapters for static camera models in the preview notebook."""

from contextlib import contextmanager
import importlib.util

import cv2
import numpy as np

from .camera_lane import LaneMaskModel
from .camera_signs import SignDetector, _letterbox, decode_boxes


class TensorRTEngine:
    def __init__(self, path, runtime, cuda, trt):
        self.engine = runtime.deserialize_cuda_engine(path.read_bytes())
        if self.engine is None:
            raise RuntimeError("Không nạp được engine TensorRT: {}".format(path))
        self.context = self.engine.create_execution_context()
        if self.context is None or self.engine.num_bindings != 2:
            raise RuntimeError("Engine cần đúng một đầu vào ảnh và một đầu ra")
        self.bindings = []
        self.cuda = cuda
        try:
            for index in range(self.engine.num_bindings):
                shape = tuple(self.engine.get_binding_shape(index))
                dtype = np.dtype(trt.nptype(self.engine.get_binding_dtype(index)))
                if not shape or any(n <= 0 for n in shape) or dtype != np.dtype("float32"):
                    raise RuntimeError("Engine yêu cầu kích thước tĩnh và dữ liệu float32")
                memory = cuda.mem_alloc(int(np.prod(shape)) * dtype.itemsize)
                self.bindings.append(memory)
                if self.engine.binding_is_input(index):
                    self.input_index, self.input_shape = index, shape
                else:
                    self.output_index, self.output = index, np.empty(shape, dtype=dtype)
        except Exception:
            self.close()
            raise

    def infer(self, image):
        image = np.ascontiguousarray(image, dtype="float32")
        if image.shape != self.input_shape:
            raise ValueError("Expected {}, got {}".format(self.input_shape, image.shape))
        self.cuda.memcpy_htod(self.bindings[self.input_index], image)
        if not self.context.execute_v2([int(memory) for memory in self.bindings]):
            raise RuntimeError("TensorRT inference failed")
        self.cuda.memcpy_dtoh(self.output, self.bindings[self.output_index])
        return self.output

    def close(self):
        self.context = None
        for memory in self.bindings:
            memory.free()
        self.bindings.clear()
        self.engine = None


@contextmanager
def open_preview_models(folder, confidence):
    engines_exist = all((folder / (name + ".engine")).is_file() for name in ("ego_lane", "traffic_signs"))
    if not engines_exist:
        if importlib.util.find_spec("onnxruntime") is None:
            raise RuntimeError("Chưa có engine TensorRT hoặc ONNX Runtime. Hãy kiểm tra log tạo engine.")
        lane = LaneMaskModel(folder / "ego_lane.onnx")
        sign = SignDetector(folder / "traffic_signs.onnx", confidence)
        yield lane.mask, sign.detect, "ONNX Runtime"
        return

    try:
        import pycuda.driver as cuda
    except ModuleNotFoundError as error:
        if error.name not in ("pycuda", "pycuda.driver"):
            raise
        from .cuda_driver import Driver
        cuda = Driver()
    import tensorrt as trt

    cuda.init()
    cuda_context = cuda.Device(0).make_context()
    engines = []
    try:
        logger = trt.Logger(trt.Logger.ERROR)
        runtime = trt.Runtime(logger)
        lane = TensorRTEngine(folder / "ego_lane.engine", runtime, cuda, trt)
        engines.append(lane)
        sign = TensorRTEngine(folder / "traffic_signs.engine", runtime, cuda, trt)
        engines.append(sign)
        if lane.input_shape[:2] != (1, 3) or sign.input_shape[:2] != (1, 3):
            raise RuntimeError("Expected NCHW RGB inputs")
        class_names = ["straight_only", "turn_left_only", "turn_right_only", "no_entry"]

        def lane_mask(frame):
            height, width = lane.input_shape[2:]
            rgb = cv2.dnn.blobFromImage(frame, 1.0 / 255.0, (width, height), swapRB=True)
            logits = lane.infer(rgb)[0, 0]
            if not np.isfinite(logits).all():
                raise RuntimeError("Lane output contains non-finite values")
            return cv2.resize((logits > 0).astype(np.uint8),
                              (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST)

        def signs(frame):
            height, width = sign.input_shape[2:]
            rgb, transform = _letterbox(frame, width, height)
            return decode_boxes(sign.infer(rgb), class_names, transform, frame.shape, confidence)

        yield lane_mask, signs, "TensorRT"
    finally:
        try:
            for runner in reversed(engines):
                runner.close()
        finally:
            cuda_context.pop()
            cuda_context.detach()
