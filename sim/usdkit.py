"""Small helpers to author USD + UsdPhysics content directly (Isaac Sim 6 / Kit).

Kept independent of the Isaac 'core' wrappers so the scene is plain USD that
also opens in any USD viewer.
"""
from __future__ import annotations

import math
import os
import struct

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt, PhysxSchema


# ---------------------------------------------------------------- materials
_MAT_CACHE: dict[str, str] = {}


def material(stage, name, color, roughness=0.6, metallic=0.0, texture=None, emissive=None, opacity=None):
    path = f"/World/Looks/{name}"
    if path in _MAT_CACHE.values() and stage.GetPrimAtPath(path):
        return UsdShade.Material(stage.GetPrimAtPath(path))
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/PBR")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    if emissive is not None:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    if opacity is not None:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    if texture:
        st = UsdShade.Shader.Define(stage, path + "/stReader")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex = UsdShade.Shader.Define(stage, path + "/Tex")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(texture)
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    else:
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    _MAT_CACHE[name] = path
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def physics_material(stage, name, static_f, dynamic_f, restitution=0.0, combine="average"):
    path = f"/World/PhysicsMaterials/{name}"
    if stage.GetPrimAtPath(path):
        return UsdShade.Material(stage.GetPrimAtPath(path))
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    px.CreateFrictionCombineModeAttr(combine)
    px.CreateRestitutionCombineModeAttr("max" if restitution > 0 else "average")
    return mat


def bind_physics_material(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


# ---------------------------------------------------------------- xform
def xform(stage, path, pos=(0, 0, 0), rot_deg_z=0.0, quat=None):
    x = UsdGeom.Xform.Define(stage, path)
    set_pose(x.GetPrim(), pos, rot_deg_z, quat)
    return x


def set_pose(prim, pos=(0, 0, 0), rot_deg_z=0.0, quat=None, scale=None):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, pos)))
    if quat is None:
        h = math.radians(rot_deg_z) / 2
        quat = (math.cos(h), 0.0, 0.0, math.sin(h))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(float(quat[0]), Gf.Vec3d(*map(float, quat[1:]))))
    if scale is not None:
        xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*scale))


def quat_axis_angle(axis, deg):
    h = math.radians(deg) / 2
    n = math.sqrt(sum(a * a for a in axis))
    return (math.cos(h),) + tuple(math.sin(h) * a / n for a in axis)


# ---------------------------------------------------------------- geometry
def box(stage, path, size, pos=(0, 0, 0), color=None, mat=None, collide=True, rot_deg_z=0.0, quat=None, visible=True):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    set_pose(c.GetPrim(), pos, rot_deg_z, quat, scale=size)
    if color is not None:
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if mat is not None:
        bind(c.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    if not visible:
        UsdGeom.Imageable(c.GetPrim()).MakeInvisible()
    return c.GetPrim()


def cylinder(stage, path, radius, height, pos=(0, 0, 0), axis="Z", color=None, mat=None, collide=False, quat=None):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr(axis)
    set_pose(c.GetPrim(), pos, 0.0, quat)
    if color is not None:
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if mat is not None:
        bind(c.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c.GetPrim()


def cone(stage, path, radius, height, pos=(0, 0, 0), color=None, mat=None, collide=False):
    c = UsdGeom.Cone.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr("Z")
    set_pose(c.GetPrim(), pos)
    if mat is not None:
        bind(c.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c.GetPrim()


def sphere(stage, path, radius, pos=(0, 0, 0), color=None, mat=None, collide=True, visible=True):
    s = UsdGeom.Sphere.Define(stage, path)
    s.CreateRadiusAttr(radius)
    set_pose(s.GetPrim(), pos)
    if color is not None:
        s.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if mat is not None:
        bind(s.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(s.GetPrim())
    if not visible:
        UsdGeom.Imageable(s.GetPrim()).MakeInvisible()
    return s.GetPrim()


def mesh(stage, path, points, faces, pos=(0, 0, 0), quat=None, mat=None, collide=False, approx="convexHull",
         uvs=None, normals_flat=True):
    """faces: list of triangles (i, j, k)."""
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in points]))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(faces)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray([i for f in faces for i in f]))
    m.CreateSubdivisionSchemeAttr("none")
    if uvs is not None:
        pv = UsdGeom.PrimvarsAPI(m.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                             UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec2fArray([Gf.Vec2f(*uv) for uv in uvs]))
    set_pose(m.GetPrim(), pos, 0.0, quat)
    if mat is not None:
        bind(m.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(approx)
    return m.GetPrim()


def read_stl(path):
    """Returns (points, faces) with vertices de-duplicated. Binary or ASCII STL."""
    with open(path, "rb") as f:
        data = f.read()
    tris = []
    if data[:5].lower() == b"solid" and b"facet" in data[:1000]:
        verts = []
        for line in data.decode(errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                verts.append(tuple(float(v) for v in line.split()[1:4]))
                if len(verts) == 3:
                    tris.append(verts)
                    verts = []
    else:
        n = struct.unpack_from("<I", data, 80)[0]
        off = 84
        for _ in range(n):
            v = struct.unpack_from("<12f", data, off)
            tris.append([v[3:6], v[6:9], v[9:12]])
            off += 50
    idx: dict = {}
    pts = []
    faces = []
    for t in tris:
        f = []
        for v in t:
            k = (round(v[0], 4), round(v[1], 4), round(v[2], 4))
            if k not in idx:
                idx[k] = len(pts)
                pts.append(k)
            f.append(idx[k])
        faces.append(tuple(f))
    return pts, faces


def stl_mesh(stage, path, stl_file, scale=0.001, offset=(0, 0, 0), mat=None, pos=(0, 0, 0), quat=None):
    """Visual mesh from STL (mm by default). offset is subtracted (in metres) after scaling."""
    pts, faces = read_stl(stl_file)
    pts = [((p[0]) * scale - offset[0], (p[1]) * scale - offset[1], (p[2]) * scale - offset[2]) for p in pts]
    return mesh(stage, path, pts, faces, pos=pos, quat=quat, mat=mat)


# ---------------------------------------------------------------- physics
def rigid(prim, mass=None, kinematic=False, com=None):
    UsdPhysics.RigidBodyAPI.Apply(prim)
    if kinematic:
        prim.GetAttribute("physics:kinematicEnabled").Set(True)
    if mass is not None:
        m = UsdPhysics.MassAPI.Apply(prim)
        m.CreateMassAttr(mass)
        if com is not None:
            m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
    return prim


def revolute(stage, path, body0, body1, local0, local1=(0, 0, 0), axis="Y", rot0=None, rot1=None,
             drive=None, lower=None, upper=None):
    j = UsdPhysics.RevoluteJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([body0])
    j.CreateBody1Rel().SetTargets([body1])
    j.CreateAxisAttr(axis)
    j.CreateLocalPos0Attr(Gf.Vec3f(*local0))
    j.CreateLocalPos1Attr(Gf.Vec3f(*local1))
    if rot0:
        j.CreateLocalRot0Attr(Gf.Quatf(rot0[0], Gf.Vec3f(*rot0[1:])))
    if rot1:
        j.CreateLocalRot1Attr(Gf.Quatf(rot1[0], Gf.Vec3f(*rot1[1:])))
    if lower is not None:
        j.CreateLowerLimitAttr(lower)
        j.CreateUpperLimitAttr(upper)
    if drive:
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(drive.get("stiffness", 0.0))
        d.CreateDampingAttr(drive.get("damping", 0.0))
        d.CreateMaxForceAttr(drive.get("max_force", 1e6))
        d.CreateTargetPositionAttr(drive.get("target_pos", 0.0))
        d.CreateTargetVelocityAttr(drive.get("target_vel", 0.0))
    return j.GetPrim()


def prismatic(stage, path, body0, body1, local0, local1=(0, 0, 0), axis="Y", drive=None, lower=None, upper=None):
    j = UsdPhysics.PrismaticJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([body0])
    j.CreateBody1Rel().SetTargets([body1])
    j.CreateAxisAttr(axis)
    j.CreateLocalPos0Attr(Gf.Vec3f(*local0))
    j.CreateLocalPos1Attr(Gf.Vec3f(*local1))
    if lower is not None:
        j.CreateLowerLimitAttr(lower)
        j.CreateUpperLimitAttr(upper)
    if drive:
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(drive.get("stiffness", 0.0))
        d.CreateDampingAttr(drive.get("damping", 0.0))
        d.CreateMaxForceAttr(drive.get("max_force", 1e6))
        d.CreateTargetPositionAttr(drive.get("target_pos", 0.0))
    return j.GetPrim()


def fixed_joint(stage, path, body0, body1, local0=(0, 0, 0), rot0=(1, 0, 0, 0), local1=(0, 0, 0), rot1=(1, 0, 0, 0)):
    j = UsdPhysics.FixedJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([body0])
    j.CreateBody1Rel().SetTargets([body1])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, local0)))
    j.CreateLocalRot0Attr(Gf.Quatf(rot0[0], Gf.Vec3f(*rot0[1:])))
    j.CreateLocalPos1Attr(Gf.Vec3f(*map(float, local1)))
    j.CreateLocalRot1Attr(Gf.Quatf(rot1[0], Gf.Vec3f(*rot1[1:])))
    return j.GetPrim()
