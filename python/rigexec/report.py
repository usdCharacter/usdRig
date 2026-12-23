"""Reading a rig back: what is wired to what, and how well it plays.

* ``unknown_properties`` finds authored names the schema does not have.
* ``explain`` prints the rig the way the engine reads it: controls, movers in
  execution order, the cloth settings in effect, and what looks wrong.
* ``check`` plays sampled frames and measures what goes wrong in motion.
* ``posed_points`` gives any mesh's world-space points at an evaluated pose.

``python -m rigexec explain rig.usda`` and ``python -m rigexec check rig.usda``
run the middle two from a shell.
"""

import difflib
import math

from ._mesh import (
    edges, faces, mesh_at, numpy, pieces, prim_at, rest_points, transform,
    triangles, world)

# Namespaces a RigExec schema owns outright: a name in one of them that the
# prim's definition lacks is never read.
_OWNED = ("rigExec:", "inputs:", "avars:", "rest:", "default:", "guide:")
# Read though no schema declares them: by the constraints (docs/nodes) and by
# the usdview picker.
_UNDECLARED = {"rigExec:space", "rigExec:picker:mirror"}


class Report(dict):
    """The numbers as a dict; ``str()`` of it is the readable report."""

    text = ""

    def __str__(self):
        return self.text


def _rig_prims(stage, rig_path):
    from pxr import Usd
    return Usd.PrimRange(prim_at(stage, rig_path, "rig"))


def _type_name(prop):
    return str(prop.GetTypeName()) if hasattr(prop, "GetTypeName") else ""


def unknown_properties(stage, rig_path="/Rig"):
    """Authored properties under the rig that its schemas do not have.

    USD accepts any property name on any prim, so ``rigExec:weights`` for
    ``rigExec:values`` is stored and never read. Returns a list of
    ``(property path, likely names)``. ``likely names`` holds the declared
    properties of the same type that this prim leaves unset and that have a
    similar name or, for an array, are the only ones it could be. It is empty for a name that is more likely deliberate: one that
    something in the rig connects to, a custom avar, a note a tool left."""
    from . import load_schema_plugin
    load_schema_plugin()
    found, read = [], set()
    for prim in _rig_prims(stage, rig_path):
        for attr in prim.GetAuthoredAttributes():
            if attr.HasAuthoredConnections():
                read.update(attr.GetConnections())
        for rel in prim.GetAuthoredRelationships():
            read.update(t for t in rel.GetTargets() if t.IsPropertyPath())
        if not str(prim.GetTypeName()).startswith("RigExec"):
            continue
        declared = {str(n) for n in prim.GetPrimDefinition().GetPropertyNames()}
        for prop in prim.GetAuthoredProperties() if declared else ():
            name = prop.GetName()
            if (name not in declared and name not in _UNDECLARED and
                    name.startswith(_OWNED)):
                found.append((prim, prop, declared))
    out = []
    for prim, prop, declared in found:
        name, scored, same_kind = prop.GetName(), [], []
        space = name.split(":")[0] + ":"
        for peer in declared if prop.GetPath() not in read else ():
            other = prim.GetProperty(peer)
            if (not peer.startswith(space) or other.IsAuthored() or
                    _type_name(prop) != _type_name(other)):
                continue
            if space == "avars:":  # any other name is a custom avar
                score = float(name.lower() == peer.lower())
            else:
                score = difflib.SequenceMatcher(
                    None, name[len(space):].lower(),
                    peer[len(space):].lower()).ratio()
            if score >= 0.6:
                scored.append((-score, peer))
            elif space != "avars:" and _type_name(prop).endswith("[]"):
                same_kind.append(peer)
        # An array is rarely a note: "weights" is not spelled like "values",
        # but it is the one unset float[] there.
        close = ([p for _, p in sorted(scored)[:2]] or
                 (same_kind if len(same_kind) <= 2 else []))
        out.append((str(prop.GetPath()), close))
    return out


def misspelled(stage, rig_path="/Rig"):
    """A message for each property ``unknown_properties`` has a guess for."""
    return ["%s is not a property of this node and is never read; did you "
            "mean %s?" % (path, " or ".join(close))
            for path, close in unknown_properties(stage, rig_path) if close]


def _rel(prim, name):
    rel = prim.GetRelationship(name)
    return [str(t) for t in rel.GetTargets()] if rel else []


def _get(prim, name, default=None):
    attr = prim.GetAttribute(name)
    value = attr.Get() if attr else None
    return default if value is None else value


def _short(path, root):
    path = str(path)
    return path[len(root) + 1:] if path.startswith(root + "/") else path


def _moved_prims(stage, rig_path):
    out = set()
    for prim in _rig_prims(stage, rig_path):
        out.update(t for t in _rel(prim, "rigExec:moves") if "." not in t)
    return out


def _pin_groups(points, counts, indices, held):
    """[(piece's point numbers, number of separate held patches in it)]."""
    np = numpy()
    number, count = pieces(len(points), counts, indices)
    pairs = edges(counts, indices)
    inside = pairs[held[pairs].all(1)]
    label = np.arange(len(points))
    while len(inside):
        low = np.minimum(label[inside[:, 0]], label[inside[:, 1]])
        new = label.copy()
        np.minimum.at(new, inside[:, 0], low)
        np.minimum.at(new, inside[:, 1], low)
        new = new[new]
        if (new == label).all():
            break
        label = new
    return [(np.flatnonzero(number == k),
             len(np.unique(label[(number == k) & held]))) for k in range(count)]


def _start_frame(prim):
    """The frame inputs:enabled first turns on at, if it is keyed that way."""
    attr = prim.GetAttribute("inputs:enabled")
    was = None
    for time in attr.GetTimeSamples() if attr else ():
        now = bool(attr.Get(time))
        if now and was is False:
            return time
        was = now
    return None


def _cloth_notes(stage, prim, rig_path, moved):
    """(settings lines, advice lines) for one cloth mover."""
    from pxr import UsdGeom
    np = numpy()
    settings, advice = [], []
    targets = _rel(prim, "rigExec:moves")
    mesh = mesh_at(stage, targets[0].split(".")[0], "cloth mesh")
    points, (counts, indices) = rest_points(mesh), faces(mesh)
    fps = _get(prim, "rigExec:frameRate", 0) or stage.GetTimeCodesPerSecond()
    window = int(_get(prim, "rigExec:windowFrames", 16))
    damping = float(_get(prim, "inputs:damping", 2))
    attract = float(_get(prim, "inputs:attract", 0))
    thickness = float(_get(prim, "inputs:thickness", 0.5))
    gravity = np.array(_get(prim, "inputs:gravity"), float)
    slack = float(_get(prim, "rigExec:tetherSlack", 0.05))
    tethers = bool(_get(prim, "rigExec:tethers", True))
    rest = _rel(prim, "rigExec:restShape")
    pins = np.array(_get(prim, "rigExec:pinWeights", []), float)
    settings.append(
        "window %d frames, %d substeps, %d iterations, damping %g, "
        "attract %g, thickness %g, depth %g, tethers %s, "
        "gravity (%g, %g, %g)" % (
            window, _get(prim, "rigExec:substeps", 10),
            _get(prim, "rigExec:iterations", 1), damping, attract, thickness,
            _get(prim, "inputs:collisionDepth", 0),
            "off" if not tethers else "with slack %g" % slack, *gravity))
    begin = _start_frame(prim)
    if begin is not None:
        settings.append("every frame's simulation starts at frame %g" % begin)
    contact = [p for p in map(stage.GetPrimAtPath, _rel(
        prim, "rigExec:constraints")) if _get(p, "rigExec:kind") == "collision"]
    settings += ["contact %s: %s, compliance %g, thickness %g, %s" % (
        p.GetName(), _get(p, "rigExec:mode"), _get(p, "inputs:compliance"),
        _get(p, "inputs:thickness"), "two-sided" if _get(p, "rigExec:twoSided")
        else "one-sided") for p in contact]
    held = (pins >= 0.999 if len(pins) == len(points)
            else np.zeros(len(points), bool))
    groups = _pin_groups(points, counts, indices, held)
    loose = sum(1 for _, n in groups if not n)
    both = sum(1 for _, n in groups if n > 1)
    settings.append(
        "%d separate pieces, %d points, %d pinned; %d pieces held at two or "
        "more places, %d at one, %d at none" % (
            len(groups), len(points), int(held.sum()), both,
            len(groups) - both - loose, loose))
    if loose:
        advice.append("%d of %d pieces have no pinned point and will fall." % (
            loose, len(groups)))
    up = "XYZ".index(str(UsdGeom.GetStageUpAxis(stage)))
    want = np.zeros(3)
    want[up] = -9.81 / UsdGeom.GetStageMetersPerUnit(stage)
    if np.linalg.norm(gravity - want) > 0.5 * np.linalg.norm(want):
        advice.append(
            "gravity is (%g, %g, %g); this stage's up axis and units make "
            "real gravity (%g, %g, %g)." % (*gravity, *want))
    pairs = edges(counts, indices)
    edge = float(np.median(np.linalg.norm(
        points[pairs[:, 0]] - points[pairs[:, 1]], axis=1)))
    if _rel(prim, "rigExec:colliders") and thickness > 4 * edge:
        advice.append(
            "inputs:thickness %g is %.0f times the cloth's typical edge "
            "(%g). The defaults suit centimetres; scale thickness and "
            "collisionDepth to this stage." % (thickness, thickness / edge, edge))
    if attract > 0:
        per_second = 1 - (1 - min(attract, 1)) ** fps
        advice.append(
            "inputs:attract %g pulls every free point %.0f%% of the way to "
            "the shape entering the cloth each second. Cloth that should hang "
            "will balloon toward that shape instead; use 0, and "
            "rigexec.start_cloth if the reason was shaking." % (
                attract, 100 * per_second))
    left = math.exp(-damping * window / fps)
    shot = stage.GetEndTimeCode() - stage.GetStartTimeCode() + 1
    touching = bool(_rel(prim, "rigExec:colliders"))
    if begin is None and (touching or left > 0.02 and window < shot):
        advice.append(
            "each frame simulates its own %d-frame window from its own start%s"
            ". Neighbouring frames can then settle differently and shake. "
            "rigexec.start_cloth(stage, cloth, frame) starts them all at one "
            "frame." % (window, "" if touching else
                        ", and a swing still has %.0f%% of its speed when it "
                        "leaves the window" % (100 * left)))
    if touching and not contact:
        advice.append(
            "contact is hard: a point pushed out of a collider keeps the push "
            "as speed, so pressed cloth shakes. rigexec.add_part_collider links "
            "a soft collision profile.")
    depth = float(_get(prim, "inputs:collisionDepth", 0))
    if touching and depth < 1.5 * thickness:
        advice.append(
            "inputs:collisionDepth %g is less than 1.5 times "
            "inputs:thickness %g, so cloth that is pressed a little too far "
            "slips through; try %g." % (depth, thickness, 2.5 * thickness))
    if tethers and held.any() and len(groups) > 1:
        shape = points
        if rest:
            source = stage.GetAttributeAtPath(
                rest[0] if "." in rest[0] else rest[0] + ".points")
            shape = np.array(source.Get(), float)
        number, _ = pieces(len(points), counts, indices)
        pinned, free = np.flatnonzero(held), np.flatnonzero(~held)
        astray = 0
        for i in range(0, len(free), 1024):
            some = free[i:i + 1024]
            near = pinned[np.linalg.norm(
                shape[some][:, None] - shape[pinned][None], axis=2).argmin(1)]
            astray += int((number[near] != number[some]).sum())
        if astray:
            advice.append(
                "%d free points are tethered to a pin of another piece: a "
                "tether goes to the nearest pin in the rest shape, connected "
                "or not. Set rigExec:tethers off, or lay the rest pieces "
                "further apart." % astray)
    if tethers and both and not rest:
        advice.append(
            "%d pieces are held at more than one place and have no "
            "rigExec:restShape. Tethers measure straight lines in the drawn "
            "shape, so a cable drawn as a loop is tied to both ends at once. "
            "Lay the pieces out flat at their real length in a primvar and "
            "name it as the rest shape." % both)
    for path in _rel(prim, "rigExec:colliders"):
        collider = stage.GetPrimAtPath(path.split(".")[0])
        above = collider.GetParent() if collider else None
        while above and str(above.GetPath()) not in moved:
            above = above.GetParent()
        if above and not above.IsPseudoRoot():
            advice.append(
                "collider %s hangs under %s, which the rig moves, so its "
                "points are not in the cloth's space and it will collide "
                "where it was drawn. Use rigexec.add_part_collider." % (
                    path, above.GetPath()))
    return settings, advice


def explain(stage, rig_path="/Rig", rig=None):
    """How the engine reads this rig, as a ``Report``.

    Lists the controls and which avars are animated, every mover in the order
    it runs with what it reads and moves, the cloth settings in effect, and a
    list of problems: operations the compile set aside and why, and misspelled
    properties. After it come cloth settings that lead to known trouble. The
    dict holds ``movers``, ``skipped``, ``unknown`` and ``advice``."""
    from . import _native, load_schema_plugin
    load_schema_plugin()
    if rig is None:
        rig = _native.Rig(stage, str(rig_path))
        rig.compile()
    root = str(prim_at(stage, rig_path, "rig").GetPath())
    lines = ["Rig %s" % root, "", "Controls"]
    for prim in _rig_prims(stage, rig_path):
        if prim.GetTypeName() != "RigExecControl":
            continue
        moving = [a.GetName() for a in prim.GetAuthoredAttributes()
                  if a.GetName().startswith("avars:") and
                  a.ValueMightBeTimeVarying()]
        depth = _short(prim.GetPath(), root).count("/")
        lines.append("  %s%s%s" % (
            "  " * depth, prim.GetName(),
            "  animated: " + ", ".join(moving) if moving else ""))
    movers = rig.mover_order()
    lines += ["", "Movers, first to last (the bottom sibling runs first)"]
    advice = []
    moved = _moved_prims(stage, rig_path)
    skipped = dict(rig.skipped_operations())
    chains = {}
    for entry in movers:
        prim = stage.GetPrimAtPath(entry["path"])
        reads = []
        for name in ("rigExec:transform", "rigExec:sources",
                     "rigExec:influences", "rigExec:surface",
                     "rigExec:weightObject", "rigExec:colliders"):
            for target in _rel(prim, name):
                rel = prim.GetRelationship(name)
                phase = rel.GetMetadata("rigExecReadPhase")
                reads.append("%s %s%s" % (
                    name.split(":")[1], _short(target, root),
                    " (%s)" % phase if phase else ""))
        for target in entry["targets"]:
            chains.setdefault(target, []).append(prim.GetName())
        lines.append("  %3d  %s  %s" % (
            entry["ordinal"], _short(entry["path"], root),
            str(entry["type"])[len("RigExec"):]))
        lines.append("       moves %s%s" % (
            ", ".join(entry["targets"]) or "nothing",
            "; reads " + ", ".join(reads) if reads else ""))
        if prim.GetTypeName() == "RigExecClothMover":
            settings, _ = _cloth_notes(stage, prim, rig_path, moved)
            lines += ["       " + s for s in settings]
    for prim in _rig_prims(stage, rig_path):  # also one that was set aside
        if prim.GetTypeName() == "RigExecClothMover":
            advice += ["%s: %s" % (prim.GetName(), n) for n in
                       _cloth_notes(stage, prim, rig_path, moved)[1]]
    stacked = {t: names for t, names in chains.items() if len(names) > 1}
    if stacked:
        lines += ["", "Meshes with more than one mover, in order"]
        lines += ["  %s: %s" % (t, " > ".join(n)) for t, n in stacked.items()]
    unknown = unknown_properties(stage, rig_path)
    lines += ["", "Problems"]
    problems = (["set aside, does not run: %s" % why
                 for why in skipped.values()] + misspelled(stage, rig_path))
    lines += ["  - " + p for p in problems] or ["  none found"]
    if advice:
        lines += ["", "Worth changing if it shows in motion"]
        lines += ["  - " + a for a in advice]
    extra = [_short(path, root) for path, close in unknown
             if not close and ".avars:" not in path]
    if extra:
        lines += ["", "Not in the schema, so read only if you wired it: %s%s" % (
            ", ".join(extra[:6]), " and %d more" % (len(extra) - 6)
            if len(extra) > 6 else "")]
    out = Report(movers=movers, skipped=skipped, unknown=unknown, advice=advice)
    out.text = "\n".join(lines)
    return out


def posed_points(stage, pose, mesh, time=None):
    """World-space points of ``mesh`` at ``pose``, as an (n, 3) array.

    Covers a mesh whose points the rig moves, a mesh under a transform the rig
    moves, and both at once. ``pose`` comes from ``Rig.evaluate``."""
    from pxr import Usd, UsdGeom
    np = numpy()
    mesh = mesh_at(stage, mesh, "mesh")
    path = str(mesh.GetPath())
    if time is None:
        time = pose.time
    code = Usd.TimeCode.Default() if time < 0 else Usd.TimeCode(time)
    try:
        points = np.frombuffer(
            pose.moved_points_bytes(path + ".points"),
            np.float32).reshape(-1, 3).astype(float)
    except KeyError:
        points = rest_points(mesh)
    cache = UsdGeom.XformCache(code)
    matrix = np.array(cache.GetLocalToWorldTransform(mesh.GetPrim()), float)
    driven = set(pose.provider_paths())
    prim = mesh.GetPrim()
    while prim and not prim.IsPseudoRoot():
        at = str(prim.GetPath())
        if at in driven:
            base = np.array(cache.GetLocalToWorldTransform(prim), float)
            now = np.array(pose.provider_xform(at), float).reshape(4, 4)
            matrix = matrix @ np.linalg.inv(base) @ now
            break
        prim = prim.GetParent()
    return transform(points, matrix)


def _inside(points, corners):
    """Which points a closed triangle mesh encloses, by winding number."""
    np = numpy()
    out = np.zeros(len(points), bool)
    lo, hi = corners.min((0, 1)), corners.max((0, 1))
    near = np.flatnonzero(((points > lo) & (points < hi)).all(1))
    for i in range(0, len(near), 512):
        part = near[i:i + 512]
        q = corners[None] - points[part][:, None, None]
        length = np.linalg.norm(q, axis=3)
        a, b, c = q[:, :, 0], q[:, :, 1], q[:, :, 2]
        volume = (a * np.cross(b, c)).sum(-1)
        spread = (length.prod(2) + (a * b).sum(-1) * length[:, :, 2] +
                  (b * c).sum(-1) * length[:, :, 0] +
                  (c * a).sum(-1) * length[:, :, 1])
        turns = np.arctan2(volume, spread).sum(1) / (2 * np.pi)
        out[part] = np.abs(turns) > 0.5
    return out


def _crossings(a, b, corners):
    """Which segments a-b pass through any of the triangles."""
    np = numpy()
    hit = np.zeros(len(a), bool)
    lo, hi = np.minimum(a, b), np.maximum(a, b)
    box_lo, box_hi = corners.min(1), corners.max(1)
    near = np.flatnonzero(((hi >= box_lo.min(0)) &
                           (lo <= box_hi.max(0))).all(1))
    for s in near:
        pick = ((box_lo <= hi[s]) & (box_hi >= lo[s])).all(1)
        if not pick.any():
            continue
        q = corners[pick]
        d = b[s] - a[s]
        e1, e2 = q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]
        h = np.cross(d, e2)
        det = (e1 * h).sum(1)
        fine = np.abs(det) > 1e-18
        inv = 1 / np.where(fine, det, 1)
        t0 = a[s] - q[:, 0]
        u = (t0 * h).sum(1) * inv
        r = np.cross(t0, e1)
        v = (r @ d) * inv
        t = (e2 * r).sum(1) * inv
        hit[s] = (fine & (u >= 0) & (v >= 0) & (u + v <= 1) &
                  (t >= 0) & (t <= 1)).any()
    return hit


def check(stage, rig_path="/Rig", frames=None, samples=12, solid=()):
    """Play sampled frames and measure what goes wrong, as a ``Report``.

    ``frames`` is ``(first, last)``, the stage's range unless given. At
    ``samples`` places in it four neighbouring frames are evaluated, so the
    cost is about ``4 * samples`` frames. For every cloth mover it reports, for
    the whole mesh and by its worst separate piece:

    * ``pin_drift``: how far pinned points stray from what they follow
    * ``start``: how far the first frame is from the drawn shape
    * ``stretch``: change of each piece's edge length, total and worst edge
    * ``jitter``: frame-to-frame shake (third difference of position)
    * ``end_speed``: motion still left at the last frame
    * ``inside_colliders``: free points inside a closed collider
    * ``crossing``: free cloth edges passing through the meshes under
      ``solid`` (prim paths) at more places than they do as drawn

    and for every wrap, how far its mesh's edges change length. Lengths are in
    stage units."""
    from pxr import Sdf, Usd, UsdGeom

    from . import _native, load_schema_plugin
    load_schema_plugin()
    np = numpy()
    first, last = frames or (stage.GetStartTimeCode(), stage.GetEndTimeCode())
    first, last = int(first), int(last)
    starts = sorted({int(round(s)) for s in np.linspace(
        first, max(first, last - 3), max(1, samples))})
    wanted = sorted({min(last, s + k) for s in starts for k in range(4)})
    rig = _native.Rig(stage, str(rig_path))
    rig.compile()
    prims = list(_rig_prims(stage, rig_path))
    cloths = [p for p in prims if p.GetTypeName() == "RigExecClothMover"]
    wraps = [p for p in prims
             if p.GetTypeName() == "RigExecSurfaceBindingMover"]
    # The same rig with its cloth switched off, for what the pins follow.
    session = Sdf.Layer.CreateAnonymous("rigexec-check.usda")
    calm = Usd.Stage.Open(stage.GetRootLayer(), session,
                          stage.GetPathResolverContext())
    calm.SetEditTarget(session)
    for prim in cloths:
        calm.GetPrimAtPath(prim.GetPath()).GetAttribute(
            "inputs:enabled").Set(False)
    still = _native.Rig(calm, str(rig_path))
    still.compile()

    def moved(pose, path):
        return np.frombuffer(pose.moved_points_bytes(path), np.float32
                             ).reshape(-1, 3).astype(float)

    solids = []
    for path in ([solid] if isinstance(solid, str) else solid):
        for prim in Usd.PrimRange(prim_at(stage, path, "solid")):
            if prim.IsA(UsdGeom.Mesh):
                mesh = UsdGeom.Mesh(prim)
                solids.append((mesh, triangles(*faces(mesh)),
                               transform(rest_points(mesh), world(prim))))
    play = {str(p.GetPath()): {} for p in cloths + wraps}
    for frame in wanted:
        pose = rig.evaluate(float(frame))
        for prim in cloths + wraps:
            target = _rel(prim, "rigExec:moves")[0]
            play[str(prim.GetPath())][frame] = moved(pose, target)
        for mesh, tris, _ in solids if frame in starts else ():
            play.setdefault("solid", {})[(frame, str(mesh.GetPath()))] = \
                posed_points(stage, pose, mesh)[tris]
        for prim in cloths if frame in starts else ():
            for path in _rel(prim, "rigExec:colliders"):
                play.setdefault("collider", {})[(frame, path)] = posed_points(
                    stage, pose, path.split(".")[0])
    skipped = dict(rig.skipped_operations())
    out = Report(cloth={}, wrap={}, frames=wanted, skipped=skipped)
    lines = ["Checked %d frames of %d to %d" % (len(wanted), first, last)]
    look = ["set aside, does not run: %s" % why for why in skipped.values()]

    def third(points):
        """Third difference at each sampled place that has four frames."""
        got = [(s, points[s + 3] - 3 * points[s + 2] + 3 * points[s + 1] -
                points[s]) for s in starts if s + 3 <= last]
        return [s for s, _ in got], np.array([d for _, d in got])

    for prim in cloths:
        path = str(prim.GetPath())
        target = _rel(prim, "rigExec:moves")[0]
        mesh = mesh_at(stage, target.split(".")[0], "cloth mesh")
        drawn, (counts, indices) = rest_points(mesh), faces(mesh)
        pairs = edges(counts, indices)
        number, count = pieces(len(drawn), counts, indices)
        pins = np.array(_get(prim, "rigExec:pinWeights", []), float)
        held = (pins >= 0.999 if len(pins) == len(drawn)
                else np.zeros(len(drawn), bool))
        got = play[path]
        moves = np.stack([got[f] for f in wanted])
        rest = _rel(prim, "rigExec:restShape")
        measure = drawn
        if rest:
            source = stage.GetAttributeAtPath(
                rest[0] if "." in rest[0] else rest[0] + ".points")
            measure = np.array(source.Get(), float)

        def span(points):
            return np.linalg.norm(
                points[..., pairs[:, 0], :] - points[..., pairs[:, 1], :],
                axis=-1)

        def by_piece(values, where):
            total = np.zeros(values.shape[:-1] + (count,))
            for k in range(count):
                total[..., k] = values[..., where == k].sum(-1)
            return total

        edge_piece = number[pairs[:, 0]]
        length, true = span(moves), span(measure)
        total = by_piece(length, edge_piece) / by_piece(true, edge_piece) - 1
        shown = by_piece(span(drawn), edge_piece) / by_piece(
            true, edge_piece) - 1
        over = np.abs(total) - np.abs(shown)
        whole = np.unravel_index(over.argmax(), total.shape)
        ratio = length / np.maximum(true, 1e-12) - 1
        edge = np.unravel_index(np.abs(ratio).argmax(), ratio.shape)
        drift = 0.0
        if held.any():
            for f in starts:
                follow = moved(still.evaluate(float(f)), target) if len(
                    _rig_chain(rig, target)) > 1 else drawn
                drift = max(drift, float(np.linalg.norm(
                    got[f][held] - follow[held], axis=1).max()))
        begin = np.linalg.norm(got[first] - drawn, axis=1)
        at, shake = third(got)
        size = np.linalg.norm(shake, axis=2) if len(shake) else np.zeros((1, 1))
        where = np.unravel_index(size.argmax(), size.shape)
        end = (float(np.linalg.norm(got[last] - got[last - 1], axis=1).mean())
               if last - 1 in got else 0.0)
        buried = 0
        for (frame, name), points in play.get("collider", {}).items():
            if name in _rel(prim, "rigExec:colliders"):
                body = mesh_at(stage, name.split(".")[0], "collider")
                corners = points[triangles(*faces(body))]
                if np.abs(np.einsum("ti,ti->t", corners[:, 0], np.cross(
                        corners[:, 1], corners[:, 2])).sum()) > 0:
                    buried = max(buried, int(
                        _inside(got[frame][~held], corners).sum()))
        crossing = {}
        if solids:
            space = np.array(world(mesh.GetPrim()), float)
            near = held.copy()
            for _ in range(2):  # the plug itself may sit in the solid
                touch = near[pairs].any(1)
                near[pairs[touch]] = True
            free = pairs[~near[pairs].any(1)]
            placed = transform(drawn, space)
            base = np.zeros(count, int)
            for mesh_, tris, points in solids:
                hit = _crossings(placed[free[:, 0]], placed[free[:, 1]],
                                 points[tris])
                base += np.bincount(number[free[hit, 0]], minlength=count)
            for frame in starts:
                now, here = transform(got[frame], space), np.zeros(count, int)
                for mesh_, _, _ in solids:
                    hit = _crossings(now[free[:, 0]], now[free[:, 1]],
                                     play["solid"][(frame, str(mesh_.GetPath()))])
                    here += np.bincount(number[free[hit, 0]], minlength=count)
                for k in np.flatnonzero(here > base):
                    crossing.setdefault(int(k), {})[frame] = int(
                        here[k] - base[k])
        data = {
            "pin_drift": drift,
            "start": {"mean": float(begin.mean()), "worst": float(begin.max()),
                      "piece": int(number[begin.argmax()])},
            "stretch": {"piece_total": float(total[whole]),
                        "piece": int(whole[1]), "frame": wanted[whole[0]],
                        "drawn": float(shown[whole[1]]),
                        "worst_edge": float(ratio[edge]),
                        "worst_edge_piece": int(edge_piece[edge[1]])},
            "jitter": {"rms": float(np.sqrt((size ** 2).mean())),
                       "worst": float(size.max()),
                       "piece": int(number[where[1]]) if len(shake) else 0,
                       "frame": at[where[0]] if at else first},
            "end_speed": end, "inside_colliders": buried,
            "crossing": crossing, "pieces": count}
        out["cloth"][path] = data
        lines += [
            "", "Cloth %s, %d pieces" % (path, count),
            "  pins stray from what they follow by %.4g at most" % drift,
            "  first frame is %.4g from the drawn shape on average, %.4g at "
            "worst (piece %d)" % (data["start"]["mean"], data["start"]["worst"],
                                  data["start"]["piece"]),
            "  length is %+.1f%% of its rest at most (piece %d, frame %d; "
            "drawn it is %+.1f%%); worst edge %+.0f%% (piece %d)" % (
                100 * total[whole], whole[1], wanted[whole[0]],
                100 * shown[whole[1]],
                100 * ratio[edge], data["stretch"]["worst_edge_piece"]),
            "  jitter %.4g on average, %.4g at worst (piece %d, frame %d)" % (
                data["jitter"]["rms"], data["jitter"]["worst"],
                data["jitter"]["piece"], data["jitter"]["frame"]),
            "  %.4g per frame of motion left at frame %d" % (end, last)]
        if _rel(prim, "rigExec:colliders"):
            lines.append("  %d free points inside a collider at worst" % buried)
        typical = float(np.median(true))
        if drift > 0.01 * typical:
            look.append(
                "%s: pinned points stray by %.2g. Something moves them after "
                "the cloth, or they are pinned but follow no part "
                "(rigexec.pin_to_part)." % (prim.GetName(), drift))
        groups = _pin_groups(drawn, counts, indices, held)
        falls = [k for k, (points, places) in enumerate(groups)
                 if places < 2 and begin[points].max() > 3 * typical]
        if falls:
            look.append(
                "%s: pieces %s have fallen %.2g from the drawn shape by frame "
                "%d and are held at one place or none. Are they pinned at "
                "every end?" % (prim.GetName(), ", ".join(map(str, falls)),
                                max(begin[groups[k][0]].max() for k in falls),
                                first))
        if over[whole] > 0.05:
            look.append(
                "%s: piece %d is %+.0f%% long at frame %d. More substeps hold "
                "length better; if it is trapped, exclude the part it rests "
                "in from the collider or pull the shell in (margin)." % (
                    prim.GetName(), whole[1], 100 * total[whole],
                    wanted[whole[0]]))
        if size.max() > 0.5 * typical:
            look.append(
                "%s: piece %d shakes by %.2g at frame %d (its edges are about "
                "%.2g). %s" % (
                    prim.GetName(), data["jitter"]["piece"], size.max(),
                    data["jitter"]["frame"], typical,
                    "Start every frame at one place: rigexec.start_cloth."
                    if _start_frame(prim) is None else
                    "If it is pressed between parts, raise the contact's "
                    "compliance; otherwise raise damping."))
        if solids:
            lines.append("  passes through the solid meshes: " + (
                "; ".join("piece %d at frames %s" % (
                    k, ", ".join(map(str, v))) for k, v in crossing.items())
                or "nowhere new"))
        if crossing:
            look.append(
                "%s: pieces %s pass through the solid meshes. Raise "
                "inputs:collisionDepth or lower the contact's compliance; if "
                "the shell is too coarse there, raise rings and sides." % (
                    prim.GetName(), ", ".join(map(str, sorted(crossing)))))
    for prim in wraps:
        path = str(prim.GetPath())
        mesh = mesh_at(stage, _rel(prim, "rigExec:moves")[0].split(".")[0],
                       "wrapped mesh")
        drawn = rest_points(mesh)
        pairs = edges(*faces(mesh))
        true = np.linalg.norm(drawn[pairs[:, 0]] - drawn[pairs[:, 1]], axis=1)
        pairs, true = pairs[true > 1e-9], true[true > 1e-9]
        change = np.concatenate([np.abs(np.linalg.norm(
            play[path][f][pairs[:, 0]] - play[path][f][pairs[:, 1]], axis=1)
            / true - 1) for f in wanted])
        data = {"typical": float(np.median(change)),
                "over_15_percent": float((change > 0.15).mean()),
                "worst": float(change.max())}
        out["wrap"][path] = data
        lines += ["", "Wrap %s" % path,
                  "  %.1f%% of its mesh's edges change length by more than 15%%"
                  "; worst %.0f%%" % (100 * data["over_15_percent"],
                                      100 * data["worst"])]
        if data["over_15_percent"] > 0.25:
            look.append(
                "%s: the wrapped mesh deforms a lot. Compare it with the "
                "driver's own stretch and shake first." % prim.GetName())
    lines += ["", "Look at"] + (["  - " + t for t in look] or ["  nothing"])
    out["look_at"] = look
    out.text = "\n".join(lines)
    return out


def _rig_chain(rig, target):
    return [m for m in rig.mover_order() if target in m["targets"]]


__all__ = ["Report", "unknown_properties", "misspelled", "explain", "check", "posed_points"]
