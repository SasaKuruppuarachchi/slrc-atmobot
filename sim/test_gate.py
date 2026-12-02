"""Physics check: AUTO bot driving (0,4)->(0,5) facing N pushes the gate's east half; latch releases; gate swings open."""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import simapp
app = simapp.boot(headless=True)
import numpy as np, omni.timeline
import arena_spec as A, runtime as R, scene
stage = simapp.new_stage()
scene.build_all(stage, use_cad=True)
REC = "--rec" in sys.argv
cam = simapp.Camera(stage, "/World/Cams/G", (0.35, 0.75, 0.9), (-0.2, 1.45, 0.0), focal=16) if REC else None
tl = omni.timeline.get_timeline_interface(); tl.play(); app.update()
world = R.World(stage); auto = R.AutoBotRT(stage, world); man = R.ManualBotRT(stage, world)
x, y = A.junction_xy(0, 4)
auto.art.set_world_poses(positions=np.array([[x, y - 0.05, 0.0005]]), orientations=np.array([[math.cos(math.pi/4), 0, 0, math.sin(math.pi/4)]]))
for _ in range(20): app.update()
t = 0.0
for k in range(int(6 / (1 / 60))):
    p, yaw = auto.pose()
    pwm = 80 if p[1] < 1.50 else 0
    e = (x - p[0]) * 300                     # crude line keeping on x = 0
    auto.actuate(pwm - e * 0, pwm + 0, 90, 140, 1 / 60)
    man.actuate(0, 0, 30, 150, 0, 0, 1 / 60)
    app.update(); t += 1 / 60
    if world.update_gate_latch():
        print(f"t={t:.2f} LATCH RELEASED angle={world.gate_angle():.1f} auto=({p[0]:.3f},{p[1]:.3f})", flush=True)
    if k % 30 == 0:
        print(f"t={t:.2f} gate={world.gate_angle():6.1f} auto=({p[0]:.3f},{p[1]:.3f},{math.degrees(yaw):.1f})", flush=True)
        if REC:
            import cv2
            img = cam.grab()
            if img is not None: cv2.imwrite(os.path.join(os.path.dirname(__file__), "out", f"gate_{k:04d}.jpg"), img)
print("FINAL gate angle", round(world.gate_angle(), 1), "auto", auto.pose()[0][:2].round(3))
tl.stop(); app.close()
