"""Decimate every raw SolidCraft STL in SRC into DST (same file names).

SolidCraft 0.44 has no coarse tessellation option (its "standard" quality
already subdivides flat faces heavily: a plain box comes out as ~150 triangles),
so the raw exports are 0.5-11 MB. This keeps vertices on the original mesh
(planar faces and box corners exact) and coarsens curved faces until the QEM
error exceeds ERR (mm^2, default 0.02 -> < ~0.1 mm chordal deviation).

usage: python3 process_stl.py SRC DST [ERR] [LABEL]
"""
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from decimate import bbox, decimate, read_stl, signed_volume, write_stl  # noqa: E402

src, dst = sys.argv[1], sys.argv[2]
err = float(sys.argv[3]) if len(sys.argv) > 3 else 0.02
label = sys.argv[4] if len(sys.argv) > 4 else 'mm robot-frame Z-up'
os.makedirs(dst, exist_ok=True)
for p in sorted(glob.glob(os.path.join(src, '*.stl'))):
    t = read_stl(p)
    d = decimate(t, err)
    name = os.path.basename(p)
    out = os.path.join(dst, name)
    write_stl(out, d, ('SLRC2016 ' + name[:-4] + ' ' + label).encode())
    mn, mx = bbox(d)
    v0, v1 = signed_volume(t), signed_volume(d)
    print(f"{name:22s} {len(t):7d}->{len(d):6d} tris  {os.path.getsize(out) / 1024:7.1f} KB  "
          f"vol {v0:10.0f}->{v1:10.0f} ({(v1 - v0) / v0 * 100:+.3f}%)  "
          f"bbox {[round(a, 2) for a in mn]} {[round(a, 2) for a in mx]}")
