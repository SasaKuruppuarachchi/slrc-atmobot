"""Smoke test: build scene, drive both robots briefly, save frames."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import simapp

app = simapp.boot(headless=True)

import cv2
import numpy as np
import omni.timeline
from isaacsim.core.experimental.prims import Articulation, RigidPrim

import arena_spec as A
import scene

stage = simapp.new_stage()
scene.build_all(stage, use_cad="--cad" in sys.argv)
cam = simapp.Camera(stage, "/World/Cams/Overview", (1.05, -1.9, 2.6), (1.05, 1.3, 0.0), focal=14)
cam2 = simapp.Camera(stage, "/World/Cams/Close", (1.2, 2.3, 0.6), (1.75, 3.0, 0.05), focal=18)
for _ in range(5):
    app.update()
tl = omni.timeline.get_timeline_interface()
tl.play()
for _ in range(3):
    app.update()

auto = Articulation("/World/AutoBot")
man = Articulation("/World/ManualBot")
box = RigidPrim("/World/Box")
print("AUTO dofs", auto.dof_names, "MAN dofs", man.dof_names)
out = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(out, exist_ok=True)
t0 = time.time()
from isaacsim.core.simulation_manager import SimulationManager
st0 = SimulationManager.get_simulation_time()
N = 240
for k in range(N):
    w = 0.2 / 0.033  # rad/s forward
    ia = auto.get_dof_indices(["wheel_l", "wheel_r"]).numpy()
    auto.set_dof_velocity_targets(np.array([[w, w]]), dof_indices=ia)
    im = man.get_dof_indices(["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]).numpy()
    wm = 0.25 / 0.0425
    man.set_dof_velocity_targets(np.array([[wm, wm, wm, wm]]), dof_indices=im)
    app.update()
    if k in (0, 120, 239):
        for c, n in ((cam, "ov"), (cam2, "close")):
            img = c.grab()
            if img is not None:
                cv2.imwrite(os.path.join(out, f"smoke_{n}_{k}.jpg"), img)
st1 = SimulationManager.get_simulation_time()
p, q = auto.get_world_poses()
pm, qm = man.get_world_poses()
print("sim dt per update", (st1 - st0) / N, "wall", (time.time() - t0) / N)
print("AUTO pose", p.numpy(), simapp.yaw_from_quat(q.numpy()[0]))
print("MAN pose", pm.numpy(), simapp.yaw_from_quat(qm.numpy()[0]))
print("dof pos auto", auto.get_dof_positions().numpy())
tl.stop()
app.close()
