#!/usr/bin/env python3
"""API-level unit tests of the AUTO core (libauto_core.so): map I/O, idle/abort behaviour, names.

  python3 sim/sil2d/test_auto_core.py
"""
from __future__ import annotations

import ctypes as C
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import arena_spec as A  # noqa: E402
import fwcores as cores  # noqa: E402


def arena_map_bytes():
    m = bytearray(80)
    for (a, b) in A.all_segments():
        (i0, j0), (i1, j1) = a, b
        if i1 == i0 + 1:
            m[j0 * 8 + i0] |= 2
            m[j1 * 8 + i1] |= 8
        else:
            m[j0 * 8 + i0] |= 1
            m[j1 * 8 + i1] |= 4
    return bytes(m)


class AutoCoreTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if "--no-build" not in sys.argv:
            cores.build()
        cls.lib = cores.load_auto()

    def setUp(self):
        self.lib.auto_init()
        self.inp, self.out = cores.AutoInputs(), cores.AutoOutputs()
        self.t = 0
        for k in range(8):
            self.inp.line[k] = 1000
        self.inp.us_mm = -1.0

    def step(self, n=1, button=0, mode=0):
        for _ in range(n):
            self.inp.t_ms = self.t
            self.inp.button = button
            self.inp.start_mode = mode
            self.lib.auto_step(self.inp, self.out)
            self.t += 10
        return self.out

    def test_struct_sizes(self):
        self.assertEqual(C.sizeof(cores.AutoInputs), 36)
        self.assertEqual(C.sizeof(cores.AutoOutputs), 16)
        self.assertEqual(cores.AutoInputs.us_mm.offset, 20)
        self.assertEqual(cores.AutoOutputs.node_i.offset, 10)

    def test_default_map_is_full_grid(self):
        segs = cores.map_segments(cores.get_map(self.lib))
        self.assertEqual(len(segs), 7 * 10 + 8 * 9)

    def test_map_roundtrip_and_blank_ignored(self):
        m = arena_map_bytes()
        cores.set_map(self.lib, m)
        self.assertEqual(cores.map_segments(cores.get_map(self.lib)), set(A.all_segments()))
        cores.set_map(self.lib, bytes(80))          # blank EEPROM image: ignored
        self.assertEqual(cores.map_segments(cores.get_map(self.lib)), set(A.all_segments()))
        buf = (C.c_uint8 * 10)()
        self.assertEqual(self.lib.auto_get_map(buf, 10), -1)

    def test_half_edges_are_merged(self):
        m = bytearray(80)
        m[0] = 2                                    # (0,0) -> E only on one endpoint
        cores.set_map(self.lib, bytes(m))
        out = cores.get_map(self.lib)
        self.assertEqual(out[0] & 2, 2)
        self.assertEqual(out[1] & 8, 8)

    def test_idle_until_button_then_abort(self):
        o = self.step(50)
        self.assertEqual(self.lib.auto_state_name(o.state), b"IDLE")
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))
        self.assertEqual((o.arm_deg, o.grip_mm), (90, 117))
        self.step(1, button=1)
        o = self.step(5)
        self.assertEqual(self.lib.auto_state_name(o.state), b"LEAVE_START")
        self.assertGreater(o.pwm_l, 0)
        self.step(1, button=1)
        o = self.step(5)
        self.assertEqual(self.lib.auto_state_name(o.state), b"ABORTED")
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))

    def test_line_lost_on_start_stub_is_an_error(self):
        self.step(1, button=1)
        o = self.step(300)                          # all-black floor: no stub line at all
        self.assertEqual(self.lib.auto_state_name(o.state), b"ERROR")
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))

    def test_state_names(self):
        names = [self.lib.auto_state_name(s).decode() for s in range(28)]
        self.assertEqual(names[0], "IDLE")
        self.assertEqual(names[5], "DRY_DONE")
        self.assertEqual(names[14], "PIT_PROBE")
        self.assertEqual(names[23], "DONE")
        self.assertNotIn("?", names)
        self.assertEqual(len(set(names)), 28)
        for n in ("GOTO_HANDOVER", "HANDOVER", "DROP_BOX", "WAIT_PICKUP", "PUSH_GATE", "GOTO_PIT",
                  "GOTO_CLONE2", "CLONE2_APPROACH", "GRAB_CLONE2", "CLONE2_BACK", "GOTO_JEDI", "PLACE_JEDI"):
            self.assertIn(n, names)
        self.assertEqual(self.lib.auto_state_name(28), b"?")
        self.assertEqual(self.lib.auto_state_name(200), b"?")

    def test_debug_struct_defaults(self):
        d = cores.AutoDebug()
        self.lib.auto_get_debug(d)
        self.assertEqual(C.sizeof(cores.AutoDebug), 28)
        self.assertEqual(d.clone_a_node, 255)        # no clone grabbed yet
        self.assertEqual(d.sticker_mask, 0)
        self.assertEqual((d.clone_a_sticker, d.clone_b_sticker, d.jedi_node), (255, 255, 255))
        self.step(1, button=1)                       # main run: the lane gate starts closed
        self.step(2)
        self.lib.auto_get_debug(d)
        self.assertEqual(d.sticker_mask & 4, 4)
        # no marks in the map: row-sweep fallback for clone A, configured clone B / Jedi junctions
        self.assertEqual((d.clone_a_sticker, d.clone_b_sticker, d.jedi_node), (255, 3 * 8 + 7, 3 * 8 + 5))

    def test_marks_from_map(self):
        # sticker bits north of the pit = clone A, south of it = clone B; Jedi bit; flags survive a reload
        m = bytearray(cores.get_map(self.lib))
        m[6 * 8 + 2] |= 0x20          # sticker on (2,6)
        m[1 * 8 + 6] |= 0x20          # sticker on (6,1)
        m[0 * 8 + 3] |= 0x40          # Jedi on (3,0)
        cores.set_map(self.lib, bytes(m))
        self.assertEqual(bytes(cores.get_map(self.lib)), bytes(m))
        self.step(1, button=1)
        self.step(2)
        d = cores.AutoDebug()
        self.lib.auto_get_debug(d)
        self.assertEqual((d.clone_a_sticker, d.clone_b_sticker, d.jedi_node), (6 * 8 + 2, 1 * 8 + 6, 0 * 8 + 3))


if __name__ == "__main__":
    argv = [a for a in sys.argv if a != "--no-build"]
    unittest.main(argv=argv, verbosity=2)
