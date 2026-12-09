import ctypes
import os
import subprocess
from ctypes import POINTER, byref, c_bool, c_float, c_int, c_uint32

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIB = os.path.join(ROOT, "build", "libziegler_sim.so")

os.makedirs(os.path.dirname(LIB), exist_ok=True)
subprocess.check_call([
    "cc", "-shared", "-fPIC", "-O2", "-I", os.path.join(ROOT, "include"),
    os.path.join(ROOT, "src", "pid.c"), os.path.join(ROOT, "src", "tune.c"),
    "-o", LIB, "-lm",
])
lib = ctypes.CDLL(LIB)

RUNNING, DONE, FAILED = 0, 1, 2
ZN, ZN_PI, TYREUS_LUYBEN, NO_OVERSHOOT = 0, 1, 2, 3
NAMES = ["Ziegler-Nichols", "Z-N PI", "Tyreus-Luyben", "Z-N no overshoot"]


class Pid(ctypes.Structure):
    _fields_ = [(n, c_float) for n in
                ("kp", "ki", "kd", "out_min", "out_max", "d_filter", "integral", "last_pv", "d")]
    _fields_ += [("started", c_bool)]

    def __init__(self, kp, ki, kd, lo, hi, d_filter=0.0):
        lib.zg_pid_init(byref(self), kp, ki, kd, lo, hi)
        self.d_filter = d_filter

    def update(self, sp, pv, dt):
        return lib.zg_pid_update(byref(self), sp, pv, dt)


class Tune(ctypes.Structure):
    _fields_ = [(n, c_float) for n in
                ("sp", "center", "step", "hyst", "timeout", "ku", "tu")]
    _fields_ += [(n, c_uint32) for n in
                 ("ticks", "last_switch", "sum_period", "shortest", "longest")]
    _fields_ += [("min", c_float), ("max", c_float), ("sum_amp", c_float)]
    _fields_ += [("cycles", c_int), ("state", c_int), ("high", c_bool)]

    def __init__(self, sp, center, step, hyst, timeout):
        lib.zg_tune_start(byref(self), sp, center, step, hyst, timeout)
        self._out = c_float(center)

    def update(self, pv, dt):
        r = lib.zg_tune_update(byref(self), pv, dt, byref(self._out))
        return r, self._out.value

    def apply(self, rule, pid):
        self.rule = rule
        return lib.zg_tune_apply(byref(self), rule, byref(pid))


lib.zg_pid_init.argtypes = [POINTER(Pid)] + [c_float] * 5
lib.zg_pid_update.argtypes = [POINTER(Pid), c_float, c_float, c_float]
lib.zg_pid_update.restype = c_float
lib.zg_tune_start.argtypes = [POINTER(Tune)] + [c_float] * 5
lib.zg_tune_update.argtypes = [POINTER(Tune), c_float, c_float, POINTER(c_float)]
lib.zg_tune_update.restype = c_int
lib.zg_tune_apply.argtypes = [POINTER(Tune), c_int, POINTER(Pid)]
lib.zg_tune_apply.restype = c_bool
