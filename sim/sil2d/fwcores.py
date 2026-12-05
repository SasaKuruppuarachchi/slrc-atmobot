"""ctypes bindings for the firmware cores (firmware/build/libauto_core.so, libmanual_core.so).

The struct layouts mirror docs/SPEC.md section 4 exactly (natural x86-64 alignment):

AutoInputs  (36 bytes): t_ms u32 @0, line u16[8] @4, us_mm f32 @20, enc_l i32 @24, enc_r i32 @28,
                        button u8 @32, start_mode u8 @33 (+2 pad)
AutoOutputs (16 bytes): pwm_l i16 @0, pwm_r i16 @2, arm_deg i16 @4, grip_mm i16 @6, led u8 @8,
                        state u8 @9, node_i i16 @10, node_j i16 @12, heading i8 @14 (+1 pad)
ManualInputs (4 bytes): t_ms u32
ManualOutputs(12 bytes): pwm_l i16, pwm_r i16, lift_deg i16, claw_mm i16, fly_pwm i16, feed u8 (+1 pad)
"""
from __future__ import annotations

import ctypes as C
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
FW = os.path.join(REPO, "firmware")
BUILD = os.path.join(FW, "build")
AUTO_LIB = os.path.join(BUILD, "libauto_core.so")
MANUAL_LIB = os.path.join(BUILD, "libmanual_core.so")


class AutoInputs(C.Structure):
    _fields_ = [("t_ms", C.c_uint32), ("line", C.c_uint16 * 8), ("us_mm", C.c_float),
                ("enc_l", C.c_int32), ("enc_r", C.c_int32), ("button", C.c_uint8),
                ("start_mode", C.c_uint8)]


class AutoOutputs(C.Structure):
    _fields_ = [("pwm_l", C.c_int16), ("pwm_r", C.c_int16), ("arm_deg", C.c_int16),
                ("grip_mm", C.c_int16), ("led", C.c_uint8), ("state", C.c_uint8),
                ("node_i", C.c_int16), ("node_j", C.c_int16), ("heading", C.c_int8)]


class AutoDebug(C.Structure):  # [ext] auto_get_debug
    _fields_ = [("odo_mm", C.c_float), ("yaw_deg", C.c_float), ("node_fix_mm", C.c_float),
                ("prim", C.c_uint8), ("seg_phase", C.c_uint8), ("box_found", C.c_uint8),
                ("clone2_found", C.c_uint8), ("map_valid", C.c_uint8), ("enc_used", C.c_uint8),
                ("pit_tries", C.c_uint16), ("err_code", C.c_int16), ("clone_a_node", C.c_uint8),
                ("sticker_mask", C.c_uint8),
                ("clone_a_sticker", C.c_uint8), ("clone_b_sticker", C.c_uint8), ("jedi_node", C.c_uint8),
                ("v_ref_l", C.c_float), ("v_ref_r", C.c_float), ("v_enc_l", C.c_float), ("v_enc_r", C.c_float),
                ("pi_l", C.c_int16), ("pi_r", C.c_int16), ("spd_loop", C.c_uint8)]


class ManualInputs(C.Structure):
    _fields_ = [("t_ms", C.c_uint32)]


class ManualOutputs(C.Structure):
    _fields_ = [("pwm_l", C.c_int16), ("pwm_r", C.c_int16), ("lift_deg", C.c_int16),
                ("claw_mm", C.c_int16), ("fly_pwm", C.c_int16), ("feed", C.c_uint8)]


class ManualDebug(C.Structure):  # [ext] manual_get_debug
    _fields_ = [("cmd_count", C.c_uint32), ("err_count", C.c_uint32), ("watchdog", C.c_uint8),
                ("feed_queue", C.c_uint8), ("last_cmd", C.c_char), ("target_l", C.c_int16),
                ("target_r", C.c_int16)]


assert C.sizeof(AutoInputs) == 36 and C.sizeof(AutoOutputs) == 16
assert C.sizeof(ManualInputs) == 4 and C.sizeof(ManualOutputs) == 12

MAP_BYTES = 80


def build():
    """(Re)build the shared libraries with the firmware Makefile."""
    subprocess.run(["make", "-s", "-C", FW, "all"], check=True)


def load_auto(path: str = AUTO_LIB):
    lib = C.CDLL(path)
    lib.auto_init.restype = None
    lib.auto_set_map.argtypes = [C.POINTER(C.c_uint8), C.c_int]
    lib.auto_set_map.restype = None
    lib.auto_get_map.argtypes = [C.POINTER(C.c_uint8), C.c_int]
    lib.auto_get_map.restype = C.c_int
    lib.auto_step.argtypes = [C.POINTER(AutoInputs), C.POINTER(AutoOutputs)]
    lib.auto_step.restype = None
    lib.auto_state_name.argtypes = [C.c_uint8]
    lib.auto_state_name.restype = C.c_char_p
    lib.auto_get_debug.argtypes = [C.POINTER(AutoDebug)]
    lib.auto_get_debug.restype = None
    lib.auto_prim_name.argtypes = [C.c_uint8]
    lib.auto_prim_name.restype = C.c_char_p
    return lib


def load_manual(path: str = MANUAL_LIB):
    lib = C.CDLL(path)
    lib.manual_init.restype = None
    lib.manual_rx_byte.argtypes = [C.c_uint8]
    lib.manual_rx_byte.restype = None
    lib.manual_step.argtypes = [C.POINTER(ManualInputs), C.POINTER(ManualOutputs)]
    lib.manual_step.restype = None
    lib.manual_get_debug.argtypes = [C.POINTER(ManualDebug)]
    lib.manual_get_debug.restype = None
    return lib


def get_map(lib) -> bytes:
    buf = (C.c_uint8 * MAP_BYTES)()
    n = lib.auto_get_map(buf, MAP_BYTES)
    assert n == MAP_BYTES, n
    return bytes(buf)


def set_map(lib, data: bytes):
    buf = (C.c_uint8 * MAP_BYTES).from_buffer_copy(data[:MAP_BYTES])
    lib.auto_set_map(buf, MAP_BYTES)


def map_segments(data: bytes, nx: int = 8, ny: int = 10):
    """Decode a map image into a set of ((i0,j0),(i1,j1)) segments (sorted endpoints)."""
    segs = set()
    for j in range(ny):
        for i in range(nx):
            b = data[j * nx + i]
            if b & 1 and j + 1 < ny:
                segs.add(((i, j), (i, j + 1)))
            if b & 2 and i + 1 < nx:
                segs.add(((i, j), (i + 1, j)))
            if b & 4 and j - 1 >= 0:
                segs.add(((i, j - 1), (i, j)))
            if b & 8 and i - 1 >= 0:
                segs.add(((i - 1, j), (i, j)))
    return segs
