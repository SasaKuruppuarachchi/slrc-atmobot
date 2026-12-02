"""Isaac Sim runtime helpers: app boot, stage, cameras, frame capture, robot handles."""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def boot(headless=True, width=1280, height=720):
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": headless, "width": width, "height": height,
                         "renderer": "RaytracedLighting", "anti_aliasing": 3})
    return app


def new_stage():
    import omni.usd
    omni.usd.get_context().new_stage()
    return omni.usd.get_context().get_stage()


def look_at_quat(eye, target, up=(0, 0, 1)):
    """Quaternion (w,x,y,z) for a USD camera at eye looking at target (camera looks down -Z, up +Y)."""
    import numpy as np
    eye, target, up = map(lambda v: np.array(v, float), (eye, target, up))
    f = target - eye
    f /= np.linalg.norm(f)
    z = -f
    x = np.cross(up, z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z], axis=1)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, qx, qy, qz = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, qx, qy, qz = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, qx, qy, qz = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, qx, qy, qz = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return (w, qx, qy, qz)


class Camera:
    def __init__(self, stage, path, eye, target, focal=18.0, res=(1280, 720)):
        from pxr import UsdGeom, Gf
        import usdkit as K
        self.stage, self.path = stage, path
        cam = UsdGeom.Camera.Define(stage, path)
        cam.CreateFocalLengthAttr(focal)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(20.955 * res[1] / res[0])
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100))
        self.cam = cam
        self.set(eye, target)
        import omni.replicator.core as rep
        self.rp = rep.create.render_product(path, res)
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach([self.rp])

    def set(self, eye, target, focal=None):
        import usdkit as K
        K.set_pose(self.cam.GetPrim(), eye, quat=look_at_quat(eye, target))
        if focal:
            self.cam.GetFocalLengthAttr().Set(focal)

    def grab(self):
        import numpy as np
        d = self.ann.get_data()
        if d is None or getattr(d, "size", 0) == 0:
            return None
        return np.asarray(d)[:, :, :3][:, :, ::-1].copy()  # BGR for cv2


def yaw_from_quat(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
