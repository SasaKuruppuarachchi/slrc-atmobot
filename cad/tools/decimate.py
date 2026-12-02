"""Pure-python QEM (half-edge collapse) decimator for closed STL bodies.

Vertices only ever move onto existing vertices, so sharp box corners and
planar faces are reproduced exactly; curved faces are coarsened until the
quadric error exceeds `max_err` (mm^2, ~ sum of squared plane distances).
"""
import heapq
import math
import struct


def read_stl(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    tris = []
    for i in range(n):
        v = struct.unpack('<12f', d[84 + 50 * i:84 + 50 * i + 48])
        tris.append((v[3:6], v[6:9], v[9:12]))
    return tris


def write_stl(path, tris, name=b'solidcraft'):
    out = bytearray(name[:80].ljust(80, b' '))
    out += struct.pack('<I', len(tris))
    for a, b, c in tris:
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        l = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        out += struct.pack('<12fH', nx / l, ny / l, nz / l, *a, *b, *c, 0)
    open(path, 'wb').write(bytes(out))


def _normal(p, q, r):
    ux, uy, uz = q[0] - p[0], q[1] - p[1], q[2] - p[2]
    vx, vy, vz = r[0] - p[0], r[1] - p[1], r[2] - p[2]
    return (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)


def decimate(tris, max_err=0.02, min_dot=0.3):
    idx = {}
    V = []
    F = []
    for t in tris:
        f = []
        for v in t:
            k = idx.get(v)
            if k is None:
                k = idx[v] = len(V)
                V.append(v)
            f.append(k)
        if len(set(f)) == 3:
            F.append(f)
    nv = len(V)
    vf = [set() for _ in range(nv)]
    for fi, f in enumerate(F):
        for k in f:
            vf[k].add(fi)
    # edge -> face count; lock vertices on boundary / non-manifold edges
    ec = {}
    for f in F:
        for i in range(3):
            a, b = f[i], f[(i + 1) % 3]
            e = (a, b) if a < b else (b, a)
            ec[e] = ec.get(e, 0) + 1
    locked = [False] * nv
    for (a, b), c in ec.items():
        if c != 2:
            locked[a] = locked[b] = True
    # quadrics
    Q = [[0.0] * 10 for _ in range(nv)]
    for f in F:
        p, q, r = V[f[0]], V[f[1]], V[f[2]]
        n = _normal(p, q, r)
        l = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2)
        if l == 0:
            continue
        a, b, c = n[0] / l, n[1] / l, n[2] / l
        d = -(a * p[0] + b * p[1] + c * p[2])
        k = (a * a, a * b, a * c, a * d, b * b, b * c, b * d, c * c, c * d, d * d)
        for vi in f:
            qq = Q[vi]
            for i in range(10):
                qq[i] += k[i]

    def qerr(q, v):
        x, y, z = v
        return (q[0] * x * x + 2 * q[1] * x * y + 2 * q[2] * x * z + 2 * q[3] * x
                + q[4] * y * y + 2 * q[5] * y * z + 2 * q[6] * y
                + q[7] * z * z + 2 * q[8] * z + q[9])

    stamp = [0] * nv
    alive = [True] * nv
    heap = []

    def neighbours(u):
        s = set()
        for fi in vf[u]:
            s.update(F[fi])
        s.discard(u)
        return s

    def push(u, v):
        if locked[u] and locked[v]:
            return
        q = [Q[u][i] + Q[v][i] for i in range(10)]
        best = None
        if not locked[u]:  # move u onto v
            best = (qerr(q, V[v]), u, v)
        if not locked[v]:
            c = (qerr(q, V[u]), v, u)
            if best is None or c[0] < best[0]:
                best = c
        heapq.heappush(heap, (best[0], best[1], best[2], stamp[best[1]], stamp[best[2]]))

    for (a, b) in ec:
        push(a, b)

    while heap:
        cost, u, v, su, sv = heapq.heappop(heap)
        if cost > max_err:
            break
        if not (alive[u] and alive[v]) or stamp[u] != su or stamp[v] != sv:
            continue
        shared = vf[u] & vf[v]
        if len(shared) != 2:
            continue
        opp = set()
        for fi in shared:
            opp.update(F[fi])
        opp -= {u, v}
        if neighbours(u) & neighbours(v) != opp:
            continue  # link condition
        ok = True
        pv = V[v]
        for fi in vf[u] - shared:
            f = F[fi]
            pts = [V[k] for k in f]
            n0 = _normal(*pts)
            pts2 = [pv if k == u else V[k] for k in f]
            n1 = _normal(*pts2)
            l0 = math.sqrt(sum(c * c for c in n0))
            l1 = math.sqrt(sum(c * c for c in n1))
            if l1 < 1e-9 or l0 < 1e-12:
                ok = False
                break
            if (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]) / (l0 * l1) < min_dot:
                ok = False
                break
        if not ok:
            continue
        # collapse u -> v
        for fi in shared:
            for k in F[fi]:
                vf[k].discard(fi)
            F[fi] = None
        for fi in list(vf[u]):
            F[fi] = [v if k == u else k for k in F[fi]]
            vf[v].add(fi)
        vf[u] = set()
        alive[u] = False
        Q[v] = [Q[u][i] + Q[v][i] for i in range(10)]
        stamp[v] += 1
        for w in neighbours(v):
            stamp[w] += 0  # costs of w-edges not touching v are unchanged
            push(v, w)
    out = []
    for f in F:
        if f is not None:
            out.append((V[f[0]], V[f[1]], V[f[2]]))
    return out


def signed_volume(tris):
    s = 0.0
    for a, b, c in tris:
        s += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
              + a[2] * (b[0] * c[1] - b[1] * c[0]))
    return s / 6.0


def bbox(tris):
    mn = [min(v[k] for t in tris for v in t) for k in range(3)]
    mx = [max(v[k] for t in tris for v in t) for k in range(3)]
    return mn, mx


if __name__ == '__main__':
    import sys
    t = read_stl(sys.argv[1])
    err = float(sys.argv[2]) if len(sys.argv) > 2 else 0.02
    d = decimate(t, err)
    print(len(t), '->', len(d), 'vol', round(signed_volume(t), 1), '->', round(signed_volume(d), 1), bbox(d))
