"""Reading a rig back: what is wired to what, and how well it plays.

* ``unknown_properties`` finds authored names the schema does not have.
* ``explain`` prints the rig the way the engine reads it: controls, movers in
  execution order, the cloth settings in effect, and what looks wrong.
* ``posed_points`` gives any mesh's world-space points at an evaluated pose.

``check`` (``_play.py``) plays the rig and measures what goes wrong in motion.
``python -m rigexec explain rig.usda`` and ``python -m rigexec check rig.usda``
run the two from a shell.
"""

import difflib
import math

from ._mesh import (
    edges, faces, mesh_at, numpy, pieces, prim_at, rest_points, transform)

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
    similar name or, for an array, are the only ones it could be. It is empty
    for a name that is more likely deliberate: one that something in the rig
    connects to, a custom avar, a note a tool left."""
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


def rest_shape(stage, cloth):
    """The attribute a cloth mover's rest shape is in, or None."""
    rest = _rel(cloth, "rigExec:restShape")
    return stage.GetAttributeAtPath(
        rest[0] if "." in rest[0] else rest[0] + ".points") if rest else None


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
            ". Neighbouring frames can then settle differently and shake, "
            "and every frame costs a whole window. rigexec.start_cloth(stage, "
            "cloth, frame) starts them all at one frame, and each then "
            "continues the one before." % (window, "" if touching else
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
            shape = np.array(rest_shape(stage, prim).Get(), float)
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
    return posed_reader(stage, pose, time)(mesh_at(stage, mesh, "mesh"))


def posed_reader(stage, pose, time=None):
    """``posed_points`` for many meshes of one pose: a function of a mesh."""
    from pxr import Usd, UsdGeom
    np = numpy()
    if time is None:
        time = pose.time
    code = Usd.TimeCode.Default() if time < 0 else Usd.TimeCode(time)
    cache = UsdGeom.XformCache(code)
    driven = set(pose.provider_paths())

    def read(mesh):
        path = str(mesh.GetPath())
        try:
            points = np.frombuffer(
                pose.moved_points_bytes(path + ".points"),
                np.float32).reshape(-1, 3).astype(float)
        except KeyError:
            points = rest_points(mesh)
        prim = mesh.GetPrim()
        matrix = np.array(cache.GetLocalToWorldTransform(prim), float)
        while prim and not prim.IsPseudoRoot():
            at = str(prim.GetPath())
            if at in driven:
                base = np.array(cache.GetLocalToWorldTransform(prim), float)
                now = np.array(pose.provider_xform(at), float).reshape(4, 4)
                matrix = matrix @ np.linalg.inv(base) @ now
                break
            prim = prim.GetParent()
        return transform(points, matrix)

    return read


__all__ = ["Report", "unknown_properties", "misspelled", "explain",
           "posed_points"]
