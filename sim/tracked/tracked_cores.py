"""ctypes binding of the TRACKED bot firmware core (firmware/tracked_bot/src -> firmware/build/libtracked_core.so).

Struct layouts mirror firmware/tracked_bot/src/tracked_core.h (static_asserts there pin them):
TrackedInputs  (32 B): t_ms u32 @0, enc_l i32 @4, enc_r i32 @8, range_mm f32 @12, pitch f32 @16, roll f32 @20,
                       yaw_rate f32 @24, vbat_mv u16 @28, imu_ok u8 @30, button u8 @31
TrackedOutputs (16 B): pwm_l i16, pwm_r i16, state u8, mode u8, led u8, buzzer u8, v_ref_l i16, v_ref_r i16,
                       arm_ddeg i16 (0.1 deg), gap_dmm i16 (0.1 mm)
"""
from __future__ import annotations

import ctypes as C
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FW = os.path.join(REPO, "firmware", "tracked_bot")
LIB = os.path.join(REPO, "firmware", "build", "libtracked_core.so")


class TrackedInputs(C.Structure):
    _fields_ = [("t_ms", C.c_uint32), ("enc_l", C.c_int32), ("enc_r", C.c_int32), ("range_mm", C.c_float),
                ("pitch_deg", C.c_float), ("roll_deg", C.c_float), ("yaw_rate_dps", C.c_float),
                ("vbat_mv", C.c_uint16), ("imu_ok", C.c_uint8), ("button", C.c_uint8)]


class TrackedOutputs(C.Structure):
    _fields_ = [("pwm_l", C.c_int16), ("pwm_r", C.c_int16), ("state", C.c_uint8), ("mode", C.c_uint8),
                ("led", C.c_uint8), ("buzzer", C.c_uint8), ("v_ref_l", C.c_int16), ("v_ref_r", C.c_int16),
                ("arm_ddeg", C.c_int16), ("gap_dmm", C.c_int16)]


class TrackedDebug(C.Structure):
    _fields_ = [("v_l", C.c_float), ("v_r", C.c_float), ("x_mm", C.c_float), ("y_mm", C.c_float),
                ("yaw_deg", C.c_float), ("range_f", C.c_float), ("vbat_f", C.c_float), ("i_l", C.c_float),
                ("i_r", C.c_float), ("yaw_goal_deg", C.c_float), ("cmd_count", C.c_uint32),
                ("err_count", C.c_uint32), ("scans", C.c_uint16), ("backups", C.c_uint16), ("stalls", C.c_uint16),
                ("tilt_events", C.c_uint16), ("watchdog", C.c_uint8), ("low_warn", C.c_uint8),
                ("last_reason", C.c_uint8), ("grip_seq", C.c_uint8), ("arm_target", C.c_float),
                ("gap_target", C.c_float)]


STATES = ["IDLE", "MANUAL", "CRUISE", "SCAN_LEFT", "SCAN_RIGHT", "TURN", "BACKUP", "TILT_RECOVER", "TILT_FAULT",
          "LOW_BATT"]
REASONS = ["NONE", "OBSTACLE", "STALL", "PITCH", "ROLL", "BLOCKED", "NO_PROGRESS"]

# drive constants shared with firmware/tracked_bot/src/tracked_config.h (the plant must match the firmware's
# assumptions only where the real hardware does: belt travel per encoder tick)
TICKS_PER_REV = 2800.0     # 4 x 7 PPR x 100:1 (Olimex MG-12V-1:100-DE)
MM_PER_REV = 113.33        # Pololu 30T: 12 teeth x 9.44 mm (estimate)


def build():
    subprocess.check_call(["make", "-s", "-C", FW], stdout=subprocess.DEVNULL)


class TrackedCore:
    def __init__(self, path=None):
        self.lib = C.CDLL(path or LIB)
        L = self.lib
        L.tracked_init.restype = None
        L.tracked_rx_byte.argtypes = [C.c_uint8]
        L.tracked_step.argtypes = [C.POINTER(TrackedInputs), C.POINTER(TrackedOutputs)]
        L.tracked_tx_pop.argtypes = [C.c_char_p, C.c_int]
        L.tracked_tx_pop.restype = C.c_int
        L.tracked_state_name.argtypes = [C.c_uint8]
        L.tracked_state_name.restype = C.c_char_p
        L.tracked_get_debug.argtypes = [C.POINTER(TrackedDebug)]
        assert C.sizeof(TrackedInputs) == 32 and C.sizeof(TrackedOutputs) == 16
        self.inp, self.out = TrackedInputs(), TrackedOutputs()
        self._buf = C.create_string_buffer(200)
        self.log = []
        L.tracked_init()

    def send(self, line: str):
        for b in (line if line.endswith("\n") else line + "\n").encode():
            self.lib.tracked_rx_byte(b)

    def step(self, t_ms, enc=(0, 0), range_mm=-1.0, pitch=0.0, roll=0.0, yaw_rate=0.0, vbat_mv=11800, imu_ok=1,
             button=0):
        i = self.inp
        i.t_ms = int(t_ms) & 0xFFFFFFFF
        i.enc_l, i.enc_r = int(enc[0]), int(enc[1])
        i.range_mm = float(range_mm)
        i.pitch_deg, i.roll_deg, i.yaw_rate_dps = float(pitch), float(roll), float(yaw_rate)
        i.vbat_mv = int(max(0, min(65535, vbat_mv)))
        i.imu_ok, i.button = int(imu_ok), int(button)
        self.lib.tracked_step(C.byref(self.inp), C.byref(self.out))
        while True:
            n = self.lib.tracked_tx_pop(self._buf, 200)
            if n <= 0:
                break
            self.log.append(self._buf.value.decode(errors="replace").rstrip("\n"))
        return self.out

    def debug(self):
        d = TrackedDebug()
        self.lib.tracked_get_debug(C.byref(d))
        return d

    def state_name(self):
        return STATES[self.out.state] if self.out.state < len(STATES) else "?"
