import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import simapp
app = simapp.boot(headless=True)
import numpy as np, omni.timeline
import scene, runtime as R, usdkit as K
mu = float(os.environ.get("MU", "0.85")); comb = os.environ.get("COMB", "average")
stage = simapp.new_stage()
scene.build_all(stage, use_cad=False)
p = stage.GetPrimAtPath("/World/PhysicsMaterials/Rubber")
from pxr import UsdPhysics, PhysxSchema
UsdPhysics.MaterialAPI(p).GetStaticFrictionAttr().Set(mu); UsdPhysics.MaterialAPI(p).GetDynamicFrictionAttr().Set(mu*0.9)
PhysxSchema.PhysxMaterialAPI(p).GetFrictionCombineModeAttr().Set(comb)
ks=float(os.environ.get("KS","0"))
if ks>0:
    pm=PhysxSchema.PhysxMaterialAPI(p); pm.CreateCompliantContactStiffnessAttr(ks); pm.CreateCompliantContactDampingAttr(float(os.environ.get("KD","20")))
sc = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath("/World/PhysicsScene"))
if os.environ.get("FRIC"): sc.CreateFrictionTypeAttr(os.environ["FRIC"])
if os.environ.get("SOLVER"): sc.GetSolverTypeAttr().Set(os.environ["SOLVER"])
tl = omni.timeline.get_timeline_interface(); tl.play(); app.update()
world = R.World(stage); man = R.ManualBotRT(stage, world)
man.art.set_world_poses(positions=np.array([[1.0, 1.5, 0.0005]]))
for _ in range(30): man.actuate(0,0,30,150,0,0,1/60); app.update()
p0, y0 = man.pose(); tot = 0; prev = y0
for pwm in (118, 60):
    for k in range(int(4.0*60)):
        man.actuate(-pwm, pwm, 30, 150, 0, 0, 1/60); app.update()
        p, y = man.pose(); tot += (y - prev + math.pi) % (2*math.pi) - math.pi; prev = y
    for k in range(30): man.actuate(0,0,30,150,0,0,1/60); app.update()
    p, y = man.pose()
    print(f"RESULT fric={os.environ.get('FRIC')} solver={os.environ.get('SOLVER')} ks={os.environ.get('KS')} mu={mu} {comb} pwm={pwm} turned={math.degrees(tot):.0f}deg drift={np.linalg.norm(p[:2]-p0[:2])*100:.1f}cm", flush=True)
    p0 = p; tot = 0; prev = y
tl.stop(); app.close()
