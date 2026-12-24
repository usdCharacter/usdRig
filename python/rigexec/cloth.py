"""Setting up a cloth mover on a moving model, one call per job.

* ``pin_to_part`` fixes some of the cloth's points to a control or joint.
* ``start_cloth`` begins every frame's simulation at the same frame.
* ``add_part_collider`` makes a rigid part of the model something the cloth
  collides with. A cloth mover reads its colliders in the cloth mesh's own
  space, and parts that hang under a moved transform (a robot's forearm, a prop
  on a hand) are not in that space, so they cannot be named in
  ``rigExec:colliders`` as they are. This makes a light closed shell round the
  part and a matrix mover that carries it. The shell is a guide: it collides
  and does not render.
* ``add_floor_collider`` puts a flat square under the cloth.
* ``fit_rest`` makes cables settle at the length they are drawn at.

``docs/guide/hanging-cables.md`` uses all of them.
"""

import math

from ._mesh import faces, mesh_at, numpy, prim_at, rest_points, transform, world


def _cloth(stage, cloth):
    prim = prim_at(stage, cloth, "cloth mover")
    if prim.GetTypeName() != "RigExecClothMover":
        raise ValueError("%s is a %s, not a RigExecClothMover" % (
            prim.GetPath(), prim.GetTypeName()))
    targets = prim.GetRelationship("rigExec:moves").GetTargets()
    if len(targets) != 1:
        raise ValueError("%s moves no single mesh" % prim.GetPath())
    return prim, mesh_at(stage, targets[0].GetPrimPath(), "cloth mesh")


def _rig_root(mover):
    prim = mover
    while prim and prim.GetTypeName() != "RigExecRoot":
        prim = prim.GetParent()
    return prim or mover.GetParent()


def _samples(points, counts, indices, spacing):
    """Points over the faces, close enough together that no slice misses one."""
    from ._mesh import triangles
    np = numpy()
    q = points[triangles(counts, indices)]
    size = np.linalg.norm(q - np.roll(q, 1, 1), axis=2).max(1)
    out = [points]
    for steps in range(1, 9):
        pick = (size > spacing * steps) & (
            (size <= spacing * (steps + 1)) if steps < 8 else True)
        if not pick.any():
            continue
        grid = np.array([(i, j) for i in range(steps + 2)
                         for j in range(steps + 2 - i)], float) / (steps + 1)
        w = np.stack([1 - grid.sum(1), grid[:, 0], grid[:, 1]], 1)
        out.append(np.einsum("gk,tkx->tgx", w, q[pick]).reshape(-1, 3))
    return np.concatenate(out)


def _shell(cloud, axis, rings, sides, keep_clear, margin):
    """(points, face counts, face indices): a closed tube round the cloud."""
    np = numpy()
    axis = axis / np.linalg.norm(axis)
    u = np.cross(axis, np.eye(3)[np.abs(axis).argmin()])
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    along = cloud @ axis
    lo, hi = along.min(), along.max()
    # The middle of the cross-section's box, not the mean of its points: a
    # finely modelled detail on one side must not pull the shell over to it.
    centre = sum(d * (0.5 * ((cloud @ d).min() + (cloud @ d).max()))
                 for d in (u, v))
    x, y = (cloud - centre) @ u, (cloud - centre) @ v
    at = np.linspace(lo, hi, rings)
    ring = np.rint((along - lo) / max(hi - lo, 1e-12) * (rings - 1)).astype(int)
    side = np.rint(np.arctan2(y, x) / (2 * np.pi) * sides).astype(int) % sides
    radius = np.full((rings, sides), np.nan)
    flat = np.full(rings * sides, -np.inf)
    np.maximum.at(flat, ring * sides + side, np.hypot(x, y))
    radius[:] = np.where(np.isfinite(flat), flat, np.nan).reshape(rings, sides)
    # A gap takes the mean of its neighbours round the ring, then along.
    for _ in range(rings + sides):
        empty = np.isnan(radius)
        if not empty.any():
            break
        around = np.stack([np.roll(radius, 1, 1), np.roll(radius, -1, 1)])
        ends = np.pad(radius, ((1, 1), (0, 0)), constant_values=np.nan)
        near = np.concatenate([around, ends[:-2][None], ends[2:][None]])
        known = ~np.isnan(near)
        total = np.where(known, near, 0).sum(0)
        fill = np.where(known.any(0), total / np.maximum(known.sum(0), 1), np.nan)
        radius = np.where(empty, fill, radius)
    if keep_clear is not None and len(keep_clear):
        # Pull the shell in where the cloth already rests closer than margin,
        # so the first frame does not start with a push.
        s = (keep_clear @ axis - lo) / max(hi - lo, 1e-12) * (rings - 1)
        cx, cy = (keep_clear - centre) @ u, (keep_clear - centre) @ v
        turn = np.arctan2(cy, cx) / (2 * np.pi) * sides
        reach = np.hypot(cx, cy) - margin
        for r in range(rings):
            for k in range(sides):
                around = np.abs((turn - k + sides / 2) % sides - sides / 2)
                close = (np.abs(s - r) <= 1) & (around <= 1)
                if close.any():
                    radius[r, k] = min(radius[r, k], reach[close].min())
    radius = np.maximum(radius, 0.02 * (hi - lo))
    turn = np.arange(sides) * 2 * np.pi / sides
    spokes = np.cos(turn)[:, None] * u + np.sin(turn)[:, None] * v
    points = [centre + axis * at[r] + spokes * radius[r][:, None]
              for r in range(rings)]
    points = np.concatenate(points + [
        (centre + axis * lo)[None], (centre + axis * hi)[None]])
    counts, indices = [], []
    for r in range(rings - 1):
        for k in range(sides):
            a, b = r * sides + k, r * sides + (k + 1) % sides
            counts.append(4)
            indices += [a, b, b + sides, a + sides]
    for k in range(sides):
        after = (k + 1) % sides
        counts += [3, 3]
        indices += [rings * sides, after, k]
        indices += [rings * sides + 1, (rings - 1) * sides + k,
                    (rings - 1) * sides + after]
    return points, counts, indices


def _soften(stage, cloth, compliance):
    """Give the cloth springy contact, unless it has its own contact profile.

    Hard contact puts a point that slipped inside a collider back on the
    surface within one substep, and the point keeps that push as speed."""
    from . import schema

    if compliance is None:
        return
    rel = cloth.GetRelationship("rigExec:constraints")
    for path in rel.GetTargets():
        if stage.GetPrimAtPath(path).GetAttribute(
                "rigExec:kind").Get() == "collision":
            return
    contact = schema.ClothConstraintSet.define(
        stage, "%s/Colliders/%sContact" % (
            _rig_root(cloth).GetPath(), cloth.GetName()))
    contact.set_attribute("rigExec:kind", "collision")
    contact.set_attribute("rigExec:mode", "soft")
    contact.set_attribute("rigExec:twoSided", False)
    contact.set_attribute("inputs:compliance", float(compliance))
    for name in ("inputs:thickness", "inputs:friction"):
        contact.set_attribute(name, float(cloth.GetAttribute(name).Get()))
    rel.AddTarget(contact.path)


def _author(stage, cloth, path, points, counts, indices, provider, compliance):
    from pxr import Sdf, Usd, UsdGeom, Vt

    from . import MoverAPI, schema

    np = numpy()
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(
        Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(points, np.float32)))
    mesh.CreateFaceVertexCountsAttr([int(c) for c in counts])
    mesh.CreateFaceVertexIndicesAttr([int(i) for i in indices])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreatePurposeAttr("guide")
    # One read phase covers every collider, and "final" is refused on points no
    # mover writes, so a still collider gets a mover too, with weight 0.
    still = provider is None
    if still:
        provider = next((p.GetPath() for p in Usd.PrimRange(
            _rig_root(cloth)) if p.GetTypeName() == "RigExecControl"), None)
    if provider is not None:
        follow = schema.MatrixMover.define(
            stage, str(cloth.GetPath().GetParentPath()) + "/" +
            Sdf.Path(path).name + "Follow")
        MoverAPI.apply(follow, moves=[path + ".points"])
        if still:
            follow.set_attribute("inputs:defaultWeight", 0.0)
        follow.set_relationship("rigExec:transform", [str(provider)])
        follow.set_read_phase("rigExec:transform", "final")
    rel = cloth.GetRelationship("rigExec:colliders")
    rel.AddTarget(path)
    if provider is not None:
        rel.SetMetadata("rigExecReadPhase", "final")
    _soften(stage, cloth, compliance)


def pin_to_part(stage, cloth, points, provider=None):
    """Fix the cloth's points numbered ``points`` to a control or joint.

    Adds them to ``rigExec:pinWeights`` and authors a dense weight and a matrix
    mover below the cloth, which therefore runs before it. ``points`` are
    carried rigidly by ``provider`` from where they are drawn; without a
    provider they stay there, for a part that never moves. Pin two or three
    rows of a strip, not one: one row is a hinge. Call it once per part.
    Returns the matrix mover's path, or None."""
    from . import MoverAPI, schema

    np = numpy()
    mover, mesh = _cloth(stage, cloth)
    count = len(rest_points(mesh))
    points = np.unique(np.asarray(list(points), int))
    if not len(points) or points[0] < 0 or points[-1] >= count:
        raise ValueError("points must be numbers from 0 to %d" % (count - 1))
    pins = np.array(mover.GetAttribute("rigExec:pinWeights").Get() or [], float)
    if len(pins) != count:
        pins = np.zeros(count)
    taken = points[pins[points] > 0]
    if len(taken):
        raise ValueError("point %d is already pinned" % taken[0])
    name = None
    if provider is not None:
        provider = prim_at(stage, provider, "pin provider").GetPath()
        name = "%s/%sPin%s" % (mover.GetPath().GetParentPath(),
                               mover.GetName(), provider.name)
        if stage.GetPrimAtPath(name):
            raise ValueError("%s already exists; give each part all its "
                             "points in one call" % name)
    pins[points] = 1.0
    mover.GetAttribute("rigExec:pinWeights").Set([float(p) for p in pins])
    if name is None:
        return None
    values = np.zeros(count)
    values[points] = 1.0
    target = str(mesh.GetPath()) + ".points"
    weight = schema.StaticWeight.define(stage, name + "Weight")
    weight.set_relationship("rigExec:weightTarget", [target])
    weight.set_attribute("rigExec:representation", "dense")
    weight.set_attribute("rigExec:values", [float(v) for v in values])
    follow = schema.MatrixMover.define(stage, name)
    MoverAPI.apply(follow, moves=[target])
    follow.set_relationship("rigExec:transform", [str(provider)])
    follow.set_read_phase("rigExec:transform", "final")
    follow.set_relationship("rigExec:weightObject", [name + "Weight"])
    return name


def start_cloth(stage, cloth, start, last=None):
    """Begin every frame's simulation at frame ``start``.

    A cloth mover replays a window of earlier frames for each frame it shows.
    With the default moving window two neighbouring frames start from different
    places, and cloth that touches things settles differently in each: it
    shakes. This keys ``inputs:enabled`` on at ``start``, which is where the
    history then begins, and makes the window long enough to reach it from
    ``last`` (the stage's end unless given), so each frame continues the one
    before. The evaluator then solves one frame for each new frame.

    Start a second or two before the first frame shown, so the cloth has
    settled from its drawn shape by then."""
    mover, _ = _cloth(stage, cloth)
    last = stage.GetEndTimeCode() if last is None else last
    frames = int(math.ceil(last)) - int(start) + 1
    if not 1 <= frames <= 1024:
        raise ValueError("frames %s to %s is not a window of 1 to 1024 frames"
                         % (start, last))
    enabled = mover.GetAttribute("inputs:enabled")
    enabled.Clear()
    enabled.Set(False, int(start) - 1)
    enabled.Set(True, int(start))
    mover.GetAttribute("rigExec:windowFrames").Set(frames)
    mover.GetAttribute("rigExec:maxWindowFrames").Set(frames)
    return frames


def add_part_collider(stage, cloth, part, provider=None, path=None,
                      exclude=(), rings=12, sides=14, margin=None,
                      compliance=1e-3):
    """Make ``part`` something the cloth collides with, and have it follow.

    ``cloth`` is the ``RigExecClothMover``. ``part`` is a mesh, or a prim whose
    meshes make up one rigid part; meshes under another transform the rig
    moves (a child joint of the arm) are left for that part's own collider, as
    are the paths in ``exclude`` (sockets and jacks the cloth is plugged into
    usually belong there). ``provider`` is the control or joint that carries
    the part; leave it out for a part that never moves.

    Author the movers that carry the model's parts before calling this.

    The shell is ``rings`` cross-sections of ``sides`` points along the part's
    longest direction. Cost grows with cloth points times shell faces, so keep
    both low. Where the cloth rests nearer than ``margin`` (the mover's
    ``inputs:thickness`` unless given), the shell is pulled in, so nothing is
    pushed at the first frame.

    Set the mover's ``inputs:thickness`` (about the cable's or cloth's half
    thickness) and ``inputs:collisionDepth`` (2 to 3 times that) first. Unless
    the cloth already links a collision profile, this links a soft one with
    ``compliance``: larger is gentler and lets the cloth sink in further, None
    keeps the mover's hard contact, which shakes cloth that is pressed. A
    linked profile solves on the CPU.

    Returns the shell's path."""
    from pxr import Usd, UsdGeom

    np = numpy()
    mover, cloth_mesh = _cloth(stage, cloth)
    if not np.allclose(np.array(world(cloth_mesh.GetPrim())), np.eye(4)):
        raise ValueError(
            "%s has a transform of its own; a part collider needs the cloth "
            "mesh's points in world space" % cloth_mesh.GetPath())
    root = prim_at(stage, part, "collider part")
    skip = {str(p) for p in exclude} | {str(cloth_mesh.GetPath())}
    moves = [t for p in stage.Traverse() if p.HasRelationship("rigExec:moves")
             for t in p.GetRelationship("rigExec:moves").GetTargets()]
    moved = {str(t) for t in moves if t.IsPrimPath()}
    if provider is not None and not any(
            root.GetPath().HasPrefix(t.GetPrimPath()) or
            t.GetPrimPath().HasPrefix(root.GetPath()) for t in moves):
        raise ValueError(
            "nothing moves %s yet. Author the movers that carry the model's "
            "parts first: they tell this part from the ones that hang under it"
            % root.GetPath())
    clouds, parts = [], []
    walk = iter(Usd.PrimRange(root))
    for prim in walk:
        text = str(prim.GetPath())
        if text in skip or (prim != root and text in moved):
            walk.PruneChildren()
            continue
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            parts.append((transform(rest_points(mesh), world(prim)), mesh))
    if not parts:
        raise ValueError("%s has no mesh of its own to collide with" %
                         root.GetPath())
    every = np.concatenate([p for p, _ in parts])
    size = np.ptp(every, axis=0).max()
    for points, mesh in parts:
        clouds.append(_samples(points, *faces(mesh), size / (2.0 * rings)))
    cloud = np.concatenate(clouds)
    mean = cloud - cloud.mean(0)
    axis = np.linalg.eigh(mean.T @ mean)[1][:, 2]
    if margin is None:
        margin = float(mover.GetAttribute("inputs:thickness").Get())
    pins = np.array(mover.GetAttribute("rigExec:pinWeights").Get() or [])
    rest = rest_points(cloth_mesh)
    free = rest[pins < 0.999] if len(pins) == len(rest) else rest
    points, counts, indices = _shell(
        cloud, axis, rings, sides, free, margin)
    if path is None:
        path = "%s/Colliders/%s" % (_rig_root(mover).GetPath(), root.GetName())
    if provider is not None:
        provider = prim_at(stage, provider, "collider provider").GetPath()
    _author(stage, mover, str(path), points, counts, indices, provider,
            compliance)
    return str(path)


def add_floor_collider(stage, cloth, height=0.0, path=None, compliance=1e-3):
    """A flat square under the cloth, at ``height`` along the stage's up axis.

    ``compliance`` is as in ``add_part_collider``. Returns its path."""
    from pxr import UsdGeom

    np = numpy()
    mover, cloth_mesh = _cloth(stage, cloth)
    rest = rest_points(cloth_mesh)
    up = "XYZ".index(str(UsdGeom.GetStageUpAxis(stage)))
    a, b = [k for k in range(3) if k != up]
    middle = 0.5 * (rest.min(0) + rest.max(0))
    reach = 1.5 * np.ptp(rest, axis=0).max()
    points = np.tile(middle, (4, 1))
    points[:, up] = height
    points[:, a] += np.array([-1, 1, 1, -1]) * reach
    points[:, b] += np.array([-1, -1, 1, 1]) * reach
    normal = np.cross(points[1] - points[0], points[2] - points[0])
    order = [0, 1, 2, 3] if normal[up] > 0 else [3, 2, 1, 0]
    if path is None:
        path = "%s/Colliders/Floor" % _rig_root(mover).GetPath()
    _author(stage, mover, str(path), points, [4], order, None, compliance)
    return str(path)


def fit_rest(stage, cloth, frame=None, rounds=3):
    """Scale each strip's rest shape until it settles at its drawn length.

    Weight, bending and the solver's give make a hanging cable settle a few
    percent longer or shorter than its rest shape, so a rest laid out at the
    drawn length does not hang where the cable is drawn. This plays the rig at
    ``frame`` (the stage's first unless given; the model should stand there as
    drawn), scales every separate piece of ``rigExec:restShape`` along its
    long side by what is missing, and repeats ``rounds`` times.

    Call it last, once the pins, ``start_cloth`` and the colliders are in, and
    again after changing gravity, substeps or a compliance. Writes the rest
    shape's own attribute in the stage's edit target.

    Returns {piece name: (scale applied, settled length / drawn length before,
    the same after)}."""
    from pxr import Vt

    from . import _native, load_schema_plugin
    from ._mesh import edges, pieces
    from ._play import _each, piece_names
    from .report import rest_shape
    load_schema_plugin()
    np = numpy()
    mover, mesh = _cloth(stage, cloth)
    attr = rest_shape(stage, mover)
    if not attr:
        raise ValueError(
            "%s has no rigExec:restShape to scale. Lay every cable out "
            "straight and flat at its real length in a primvar and name it "
            "with set_rest_shape" % mover.GetPath())
    drawn, (counts, indices) = rest_points(mesh), faces(mesh)
    number, count = pieces(len(drawn), counts, indices)
    pairs = edges(counts, indices)
    rest = np.array(attr.Get(), float)
    # Each piece's long side, and the edges that run along it.
    axes, long = np.zeros((count, 3)), np.zeros(count, bool)
    for k in range(count):
        cloud = rest[number == k] - rest[number == k].mean(0)
        spread, vectors = np.linalg.eigh(cloud.T @ cloud)
        axes[k] = vectors[:, 2]
        long[k] = spread[2] > 9 * max(spread[1], 0)
    if not long.any():
        raise ValueError("no piece of %s is a strip, three times as long as "
                         "it is wide" % mesh.GetPath())
    side = rest[pairs[:, 1]] - rest[pairs[:, 0]]
    along = np.abs((side * axes[number[pairs[:, 0]]]).sum(1)) > 0.7 * (
        np.linalg.norm(side, axis=1))
    pairs = pairs[along & long[number[pairs[:, 0]]]]

    def length(points):
        return _each(np.add, np.linalg.norm(
            points[pairs[:, 1]] - points[pairs[:, 0]], axis=1),
            number[pairs[:, 0]], count)

    frame = stage.GetStartTimeCode() if frame is None else frame
    root = str(_rig_root(mover).GetPath())
    target = str(mesh.GetPath()) + ".points"
    middle = np.stack([_each(np.add, rest[:, k], number, count)
                       for k in range(3)], 1) / np.bincount(number)[:, None]
    scale, ratios = np.ones(count), []

    def settled():
        rig = _native.Rig(stage, root)
        rig.compile()
        now = np.frombuffer(rig.evaluate(float(frame)).moved_points_bytes(
            target), np.float32).reshape(-1, 3).astype(float)
        return np.where(long, length(now) / np.where(long, length(drawn), 1), 1)

    ratios.append(settled())
    for _ in range(rounds):
        scale /= ratios[-1]
        away = rest - middle[number]
        reach = (away * axes[number]).sum(1) * (scale[number] - 1)
        attr.Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(
            rest + axes[number] * reach[:, None], np.float32)))
        ratios.append(settled())
    return {name: (float(scale[k]), float(ratios[0][k]), float(ratios[-1][k]))
            for k, name in enumerate(piece_names(mesh, count)) if long[k]}


__all__ = ["pin_to_part", "start_cloth", "add_part_collider",
           "add_floor_collider", "fit_rest"]
