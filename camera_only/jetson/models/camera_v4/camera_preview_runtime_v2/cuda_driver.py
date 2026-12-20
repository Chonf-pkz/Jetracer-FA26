"""CUDA Driver API adapter for the Camera v2 TensorRT preview."""

import ctypes as C

_DEVICE_PTR = C.c_uint64
_CONTEXT = C.c_void_p


class Driver:
    def __init__(self, library=None):
        self.library = C.CDLL("libcuda.so.1") if library is None else library
        signatures = {
            "cuInit": (C.c_uint,),
            "cuDeviceGet": (C.POINTER(C.c_int), C.c_int),
            "cuCtxCreate_v2": (C.POINTER(_CONTEXT), C.c_uint, C.c_int),
            "cuCtxPopCurrent_v2": (C.POINTER(_CONTEXT),),
            "cuCtxDestroy_v2": (_CONTEXT,),
            "cuMemAlloc_v2": (C.POINTER(_DEVICE_PTR), C.c_size_t),
            "cuMemFree_v2": (_DEVICE_PTR,),
            "cuMemcpyHtoD_v2": (_DEVICE_PTR, C.c_void_p, C.c_size_t),
            "cuMemcpyDtoH_v2": (C.c_void_p, _DEVICE_PTR, C.c_size_t),
        }
        for name, argtypes in signatures.items():
            function = getattr(self.library, name)
            function.argtypes = argtypes
            function.restype = C.c_int

    def _call(self, name, *args):
        status = getattr(self.library, name)(*args)
        if status != 0:
            raise RuntimeError("{} failed with CUDA status {}".format(name, status))

    def init(self):
        self._call("cuInit", 0)

    def Device(self, ordinal):
        return _Device(self, ordinal)

    def mem_alloc(self, nbytes):
        return _Buffer(self, nbytes)

    def memcpy_htod(self, buffer, array):
        self._check_copy(buffer, array)
        self._call("cuMemcpyHtoD_v2", int(buffer), array.ctypes.data, array.nbytes)

    def memcpy_dtoh(self, array, buffer):
        self._check_copy(buffer, array)
        if not array.flags.writeable:
            raise ValueError("CUDA output array must be writable")
        self._call("cuMemcpyDtoH_v2", array.ctypes.data, int(buffer), array.nbytes)

    @staticmethod
    def _check_copy(buffer, array):
        if array.nbytes != buffer.nbytes or not array.flags.c_contiguous:
            raise ValueError("CUDA copy requires a contiguous array matching its buffer")


class _Device:
    def __init__(self, driver, ordinal):
        self._driver = driver
        self._device = C.c_int()
        driver._call("cuDeviceGet", C.byref(self._device), ordinal)

    def make_context(self):
        return _Context(self._driver, self._device)


class _Context:
    def __init__(self, driver, device):
        self._driver = driver
        self._context = _CONTEXT()
        driver._call("cuCtxCreate_v2", C.byref(self._context), 0, device)

    def pop(self):
        popped = _CONTEXT()
        self._driver._call("cuCtxPopCurrent_v2", C.byref(popped))
        if popped.value != self._context.value:
            raise RuntimeError("An unexpected CUDA context was active during cleanup")

    def detach(self):
        if self._context.value:
            self._driver._call("cuCtxDestroy_v2", self._context)
            self._context = _CONTEXT()


class _Buffer:
    def __init__(self, driver, nbytes):
        self._driver = driver
        self.nbytes = nbytes
        self._pointer = _DEVICE_PTR()
        driver._call("cuMemAlloc_v2", C.byref(self._pointer), nbytes)

    def __int__(self):
        if not self._pointer.value:
            raise RuntimeError("CUDA buffer has already been freed")
        return self._pointer.value

    def free(self):
        if self._pointer.value:
            self._driver._call("cuMemFree_v2", self._pointer)
            self._pointer = _DEVICE_PTR()
