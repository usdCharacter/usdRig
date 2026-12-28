"""Wrap: one mesh's points ride another's surface.

``add_wrap`` authors the ``RigExecSurfaceBindingMover`` that ovRig's Wrap
panel authors, from Python: every target point binds to the nearest spot on
the driver's triangles, as barycentric weights and an offset in the frame the
mover's kernel builds there with smooth normals. At rest nothing moves.
"""

from ._mesh import (
    faces, mesh_at, numpy, pieces, rest_points, transform, triangles, world)

_CHUNK = 2048


def _nearest(p, a, b, c):
    """Weights of the corners at the point of each triangle nearest each p.

    Ericson, Real-Time Collision Detection, 5.1.5, over broadcast arrays."""
    np = numpy()

    def dot(u, v):
        return (u * v).sum(-1)

    ab, ac = b - a, c - a
    ap, bp, cp = p - a, p - b, p - c
    d1, d2 = dot(ab, ap), dot(ac, ap)
    d3, d4 = dot(ab, bp), dot(ac, bp)
    d5, d6 = dot(ab, cp), dot(ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        inside = 1.0 / (va + vb + vc)
        v, w = vb * inside, vc * inside
        side_ab = d1 / (d1 - d3)
        side_ac = d2 / (d2 - d6)
        side_bc = (d4 - d3) / ((d4 - d3) + (d5 - d6))
    zero, one = np.zeros_like(d1), np.ones_like(d1)
    # Later rows win, so the first test of the scalar routine comes last.
    out = np.stack([1 - v - w, v, w], -1)
    for where, weights in (
            ((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0),
             (zero, 1 - side_bc, side_bc)),
            ((vb <= 0) & (d2 >= 0) & (d6 <= 0), (1 - side_ac, zero, side_ac)),
            ((d6 >= 0) & (d5 <= d6), (zero, zero, one)),
            ((vc <= 0) & (d1 >= 0) & (d3 <= 0), (1 - side_ab, side_ab, zero)),
            ((d3 >= 0) & (d4 <= d3), (zero, one, zero)),
            ((d1 <= 0) & (d2 <= 0), (one, zero, zero))):
        out = np.where(where[..., None], np.stack(weights, -1), out)
    return out


class _Driver:
    def __init__(self, points, counts, indices):
        np = numpy()
        self.points = points
        self.piece, self.pieces = pieces(len(points), counts, indices)
        # The kernel's smooth normals: Newell face normals, summed at corners.
        start = np.repeat(
            np.concatenate([[0], np.cumsum(counts)[:-1]]), counts)
        corner = np.arange(len(indices)) - start
        after = start + (corner + 1) % np.repeat(counts, counts)
        a, b = points[indices], points[indices[after]]
        term = np.stack([(a[:, 1] - b[:, 1]) * (a[:, 2] + b[:, 2]),
                         (a[:, 2] - b[:, 2]) * (a[:, 0] + b[:, 0]),
                         (a[:, 0] - b[:, 0]) * (a[:, 1] + b[:, 1])], 1)
        face = np.repeat(np.arange(len(counts)), counts)
        newell = np.zeros((len(counts), 3))
        np.add.at(newell, face, term)
        self.normals = np.zeros_like(points)
        np.add.at(self.normals, indices, newell[face])
        length = np.linalg.norm(self.normals, axis=1, keepdims=True)
        self.normals /= np.where(length > 0, length, 1)
        tris = triangles(counts, indices)
        q = points[tris]
        area = np.linalg.norm(
            np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), axis=1)
        self.tris = tris[area > 1e-12]
        if not len(self.tris):
            raise ValueError("the driver has no faces to follow")
        self.tri_piece = self.piece[self.tris[:, 0]]
        self.boxes = [(d, points[self.piece == d].min(0),
                       points[self.piece == d].max(0))
                      for d in np.unique(self.tri_piece)]

    def closest_piece(self, p):
        """The piece whose surface is nearest the points p on average.

        No piece is nearer than its box, so the boxes, nearest first, say when
        to stop measuring."""
        np = numpy()
        least = sorted((float(np.linalg.norm(
            np.maximum(np.maximum(lo - p, p - hi), 0), axis=1).mean()), int(d))
            for d, lo, hi in self.boxes)
        best, found = np.inf, None
        for bound, d in least:
            if bound > best:
                break
            mean = self.find(p, d)[2].mean()
            if found is None or (mean, d) < (best, found):
                best, found = mean, d
        return found

    def find(self, p, piece=None):
        """(triangle, weights, distance) for each point of p."""
        np = numpy()
        pick = (np.arange(len(self.tris)) if piece is None
                else np.flatnonzero(self.tri_piece == piece))
        q = self.points[self.tris[pick]]
        tri = np.empty(len(p), int)
        weights = np.empty((len(p), 3))
        distance = np.empty(len(p))
        step = max(1, _CHUNK * 256 // max(1, len(pick)))
        for i in range(0, len(p), step):
            part = p[i:i + step, None]
            w = _nearest(part, q[None, :, 0], q[None, :, 1], q[None, :, 2])
            d = ((np.einsum("ptk,tkx->ptx", w, q) - part) ** 2).sum(-1)
            best = d.argmin(1)
            rows = np.arange(len(best))
            tri[i:i + step] = pick[best]
            weights[i:i + step] = w[rows, best]
            distance[i:i + step] = np.sqrt(d[rows, best])
        return tri, weights, distance


def bind_wrap(target_points, target_faces, driver_points, driver_faces,
              each_piece=True):
    """The mover's binding arrays, points in one shared space.

    ``*_faces`` are ``(counts, indices)``. With ``each_piece`` every connected
    piece of the target follows, as a whole, the one piece of the driver
    nearest it on average, so two cords lying close never pull on each other.
    Returns a dict of numpy arrays named like the mover's attributes, plus
    ``target_pieces``, ``driver_pieces`` and ``furthest``, the longest
    distance from a target point to the driver."""
    np = numpy()
    p = np.asarray(target_points, float)
    target_faces = [np.asarray(f, int) for f in target_faces]
    driver_faces = [np.asarray(f, int) for f in driver_faces]
    driver = _Driver(np.asarray(driver_points, float), *driver_faces)
    number, count = pieces(len(p), *target_faces)
    tri = np.empty(len(p), int)
    weights = np.empty((len(p), 3))
    distance = np.empty(len(p))
    used = set()
    if each_piece and driver.pieces > 1:
        order = np.argsort(number, kind="stable")
        ends = np.cumsum(np.bincount(number, minlength=count))
        for k in range(count):
            mine = order[ends[k - 1] if k else 0:ends[k]]
            few = p[mine[::max(1, len(mine) // 32)]]
            follow = driver.closest_piece(few)
            used.add(follow)
            tri[mine], weights[mine], distance[mine] = driver.find(
                p[mine], follow)
    else:
        tri, weights, distance = driver.find(p)
        used.update(driver.tri_piece[tri].tolist())
    corners = driver.tris[tri]
    q = driver.points[corners]
    base = np.einsum("pk,pkx->px", weights, q)
    normal = np.einsum("pk,pkx->px", weights, driver.normals[corners])
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    tangent = q[:, 1] - q[:, 0]
    short = (tangent ** 2).sum(1) <= 1e-12
    tangent[short] = (q[:, 2] - q[:, 0])[short]
    tangent -= normal * (tangent * normal).sum(1, keepdims=True)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    frame = np.stack([tangent, np.cross(normal, tangent), normal], 1)
    n = len(p)
    return {
        "vertices": np.arange(n),
        "vertexOffsets": np.arange(n + 1),
        "polygonOffsets": np.arange(n + 1) * 3,
        "pointIndices": corners.reshape(-1),
        "barycentricWeights": weights.reshape(-1),
        "bindingWeights": np.ones(n),
        "offsets": np.einsum("pkx,px->pk", frame, p - base),
        "target_pieces": count,
        "driver_pieces": len(used),
        "furthest": float(distance.max()),
    }


def add_wrap(stage, path, target, driver, each_piece=True):
    """Author a wrap: ``target``'s points ride ``driver``'s surface.

    ``path`` is where the ``RigExecSurfaceBindingMover`` goes, under the rig
    root. ``target`` and ``driver`` are Mesh paths, bound where they rest. The
    driver is read once its own movers have run (read phase ``final``), so the
    wrap may sit anywhere among the movers. Use it to put a dense render mesh
    on a light mesh that a cloth or skin mover drives.

    Returns ``{"path", "target_pieces", "driver_pieces", "furthest"}``."""
    from pxr import Gf, Sdf, Vt

    from . import MoverAPI, schema

    np = numpy()
    mesh, surface = (mesh_at(stage, target, "wrap target"),
                     mesh_at(stage, driver, "wrap driver"))
    if mesh.GetPath() == surface.GetPath():
        raise ValueError("a mesh cannot follow itself")
    to_world, from_surface = world(mesh.GetPrim()), world(surface.GetPrim())
    if abs(to_world.GetDeterminant()) < 1e-12:
        raise ValueError("%s is scaled flat" % mesh.GetPath())
    binding = bind_wrap(
        transform(rest_points(mesh), to_world), faces(mesh),
        transform(rest_points(surface), from_surface), faces(surface),
        each_piece)
    mover = schema.SurfaceBindingMover.define(stage, path)
    MoverAPI.apply(mover, moves=[str(mesh.GetPath()) + ".points"])
    mover.set_relationship("rigExec:surface", [str(surface.GetPath())])
    mover.set_read_phase("rigExec:surface", "final")
    prim = stage.GetPrimAtPath(mover.path)
    for name, kind in (("vertices", Vt.IntArray), ("vertexOffsets", Vt.IntArray),
                       ("polygonOffsets", Vt.IntArray),
                       ("pointIndices", Vt.IntArray),
                       ("barycentricWeights", Vt.FloatArray),
                       ("bindingWeights", Vt.FloatArray),
                       ("offsets", Vt.Vec3fArray)):
        dtype = np.int32 if kind is Vt.IntArray else np.float32
        prim.GetAttribute("rigExec:" + name).Set(
            kind.FromNumpy(np.ascontiguousarray(binding[name], dtype)))
    prim.GetAttribute("rigExec:surfaceRestMatrix").Set(Gf.Matrix4d(1))
    prim.GetAttribute("rigExec:surfaceToBinding").Set(from_surface)
    prim.GetAttribute("rigExec:targetRestMatrix").Set(to_world.GetInverse())
    prim.GetAttribute("rigExec:normalMode").Set("smooth")
    return {"path": str(Sdf.Path(mover.path)),
            "target_pieces": binding["target_pieces"],
            "driver_pieces": binding["driver_pieces"],
            "furthest": binding["furthest"]}


__all__ = ["add_wrap", "bind_wrap"]
