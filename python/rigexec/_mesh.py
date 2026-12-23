"""Mesh reading shared by the authoring helpers and the rig report."""


def numpy():
    """numpy, or an ImportError that says what needs it."""
    try:
        import numpy as np
    except ImportError as error:
        raise ImportError(
            "rigexec's wrap, collider and check helpers need numpy in this "
            "Python (python -m pip install numpy)") from error
    return np


def prim_at(stage, path, what):
    """The prim at a path, handle or prim; ValueError when it is not there."""
    if hasattr(path, "GetPath"):
        path = path.GetPath()
    elif hasattr(path, "path"):
        path = path.path
    prim = stage.GetPrimAtPath(str(path))
    if not prim:
        raise ValueError("%s: no prim at %s" % (what, path))
    return prim


def mesh_at(stage, path, what):
    from pxr import UsdGeom
    prim = prim_at(stage, path, what)
    if not prim.IsA(UsdGeom.Mesh):
        raise ValueError("%s: %s is a %s, not a Mesh" % (
            what, prim.GetPath(), prim.GetTypeName() or "typeless prim"))
    return UsdGeom.Mesh(prim)


def rest_points(mesh):
    """The points as drawn: Default, else the first authored sample."""
    from pxr import Usd
    np = numpy()
    attr = mesh.GetPointsAttr()
    value = attr.Get()
    if value is None:
        value = attr.Get(Usd.TimeCode.EarliestTime())
    if value is None or not len(value):
        raise ValueError("%s has no points" % mesh.GetPath())
    return np.array(value, float)


def faces(mesh):
    """(counts, indices), checked against each other and the point count."""
    from pxr import Usd
    np = numpy()
    first = Usd.TimeCode.EarliestTime()
    counts = np.array(mesh.GetFaceVertexCountsAttr().Get(first) or [], int)
    indices = np.array(mesh.GetFaceVertexIndicesAttr().Get(first) or [], int)
    if not len(counts) or counts.sum() != len(indices) or counts.min() < 3:
        raise ValueError("%s has no usable faces" % mesh.GetPath())
    return counts, indices


def triangles(counts, indices):
    """A fan from each face's first corner."""
    np = numpy()
    start = np.concatenate([[0], np.cumsum(counts)[:-1]])
    out = []
    for k in range(1, int(counts.max()) - 1):
        at = start[counts > k + 1]
        out.append(np.stack(
            [indices[at], indices[at + k], indices[at + k + 1]], 1))
    return np.concatenate(out)


def edges(counts, indices):
    """Every face edge once, lower point first."""
    np = numpy()
    start = np.repeat(np.concatenate([[0], np.cumsum(counts)[:-1]]), counts)
    corner = np.arange(len(indices)) - start
    following = start + (corner + 1) % np.repeat(counts, counts)
    pairs = np.sort(np.stack([indices, indices[following]], 1), 1)
    return np.unique(pairs[pairs[:, 0] != pairs[:, 1]], axis=0)


def pieces(count, counts, indices):
    """(piece number of each point, number of pieces), by face adjacency."""
    np = numpy()
    label = np.arange(count)
    pairs = edges(counts, indices)
    while True:
        low = np.minimum(label[pairs[:, 0]], label[pairs[:, 1]])
        new = label.copy()
        np.minimum.at(new, pairs[:, 0], low)
        np.minimum.at(new, pairs[:, 1], low)
        new = new[new]
        if (new == label).all():
            break
        label = new
    names, number = np.unique(label, return_inverse=True)
    return number.reshape(-1), len(names)


def transform(points, matrix):
    """Points through a USD row-vector matrix."""
    np = numpy()
    m = np.array(matrix, float).reshape(4, 4)
    return points @ m[:3, :3] + m[3, :3]


def world(prim):
    """The prim's local-to-world matrix at Default, before any rig."""
    from pxr import UsdGeom
    return UsdGeom.XformCache().GetLocalToWorldTransform(prim)
