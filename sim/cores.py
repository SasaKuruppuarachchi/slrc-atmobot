"""ctypes bindings to the firmware cores (software-in-the-loop).

The same C++ sources that run on the Arduino Megas are compiled for the host
(firmware/CMakeLists.txt -> firmware/build/lib*_core.so).
"""
from __future__ import annotations

import ctypes as C
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(os.path.dirname(HERE), "firmware")
BUILD = os.path.join(FW, "build")


class AutoInputs(C.Structure):
    _fields_ = [("t_ms", C.c_uint32), ("line", C.c_uint16 * 8), ("us_mm", C.c_float),
                ("enc_l", C.c_int32), ("enc_r", C.c_int32), ("button", C.c_uint8), ("start_mode", C.c_uint8)]


class AutoOutputs(C.Structure):
    _fields_ = [("pwm_l", C.c_int16), ("pwm_r", C.c_int16), ("arm_deg", C.c_int16), ("grip_mm", C.c_int16),
                ("led", C.c_uint8), ("state", C.c_uint8), ("node_i", C.c_int16), ("node_j", C.c_int16),
                ("heading", C.c_int8)]


class AutoDebug(C.Structure):
    _fields_ = [("odo_mm", C.c_float), ("yaw_deg", C.c_float), ("node_fix_mm", C.c_float), ("prim", C.c_uint8),
                ("seg_phase", C.c_uint8), ("box_found", C.c_uint8), ("clone2_found", C.c_uint8),
                ("map_valid", C.c_uint8), ("enc_used", C.c_uint8), ("pit_tries", C.c_uint16), ("err_code", C.c_int16),
                ("clone_a_node", C.c_uint8), ("sticker_mask", C.c_uint8),
                ("clone_a_sticker", C.c_uint8), ("clone_b_sticker", C.c_uint8), ("jedi_node", C.c_uint8),
                ("v_ref_l", C.c_float), ("v_ref_r", C.c_float), ("v_enc_l", C.c_float), ("v_enc_r", C.c_float),
                ("pi_l", C.c_int16), ("pi_r", C.c_int16), ("spd_loop", C.c_uint8)]


class ManualInputs(C.Structure):
    _fields_ = [("t_ms", C.c_uint32)]


class ManualOutputs(C.Structure):
    _fields_ = [("pwm_l", C.c_int16), ("pwm_r", C.c_int16), ("lift_deg", C.c_int16), ("claw_mm", C.c_int16),
                ("fly_pwm", C.c_int16), ("feed", C.c_uint8)]


def build():
    """(Re)build the host shared libraries."""
    os.makedirs(BUILD, exist_ok=True)
    subprocess.check_call(["cmake", "-S", FW, "-B", BUILD, "-DCMAKE_BUILD_TYPE=Release"], stdout=subprocess.DEVNULL)
    subprocess.check_call(["cmake", "--build", BUILD, "-j8"], stdout=subprocess.DEVNULL)


def _find(name):
    for root, _, files in os.walk(BUILD):
        if name in files:
            return os.path.join(root, name)
    raise FileNotFoundError(name)


class AutoCore:
    def __init__(self, path=None):
        self.lib = C.CDLL(path or _find("libauto_core.so"))
        L = self.lib
        L.auto_init.restype = None
        L.auto_step.argtypes = [C.POINTER(AutoInputs), C.POINTER(AutoOutputs)]
        L.auto_set_map.argtypes = [C.POINTER(C.c_uint8), C.c_int]
        L.auto_get_map.argtypes = [C.POINTER(C.c_uint8), C.c_int]
        L.auto_get_map.restype = C.c_int
        L.auto_state_name.restype = C.c_char_p
        L.auto_state_name.argtypes = [C.c_uint8]
        self.inp, self.out = AutoInputs(), AutoOutputs()
        L.auto_init()

    def step(self, t_ms, line, us_mm, enc=(0, 0), button=0, mode=0):
        i = self.inp
        i.t_ms = int(t_ms) & 0xFFFFFFFF
        for k in range(8):
            i.line[k] = int(line[k])
        i.us_mm = float(us_mm)
        i.enc_l, i.enc_r = int(enc[0]), int(enc[1])
        i.button, i.start_mode = int(button), int(mode)
        self.lib.auto_step(C.byref(i), C.byref(self.out))
        return self.out

    def debug(self):
        d = AutoDebug()
        self.lib.auto_get_debug(C.byref(d))
        self.lib.auto_prim_name.restype = C.c_char_p
        return d, self.lib.auto_prim_name(d.prim).decode()

    def state_name(self, s=None):
        return self.lib.auto_state_name(self.out.state if s is None else s).decode()

    def get_map(self):
        buf = (C.c_uint8 * 512)()
        n = self.lib.auto_get_map(buf, 512)
        return bytes(buf[:max(0, n)])

    def set_map(self, data: bytes):
        buf = (C.c_uint8 * len(data)).from_buffer_copy(data)
        self.lib.auto_set_map(buf, len(data))

    def get_path(self):
        """Planned path being driven: list of (i, j) junctions from the last junction to the goal."""
        buf = (C.c_uint8 * 96)()
        self.lib.auto_get_path.restype = C.c_int
        n = self.lib.auto_get_path(buf, 96)
        return [(buf[k] % 8, buf[k] // 8) for k in range(max(0, n))]


class ManualCore:
    def __init__(self, path=None):
        self.lib = C.CDLL(path or _find("libmanual_core.so"))
        L = self.lib
        L.manual_rx_byte.argtypes = [C.c_uint8]
        L.manual_step.argtypes = [C.POINTER(ManualInputs), C.POINTER(ManualOutputs)]
        self.inp, self.out = ManualInputs(), ManualOutputs()
        L.manual_init()

    def send(self, line: str):
        for b in (line.strip() + "\n").encode():
            self.lib.manual_rx_byte(b)

    def step(self, t_ms):
        self.inp.t_ms = int(t_ms) & 0xFFFFFFFF
        self.lib.manual_step(C.byref(self.inp), C.byref(self.out))
        return self.out
