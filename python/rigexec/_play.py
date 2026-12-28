"""Playing a rig and measuring what goes wrong: ``check`` and what it needs.

``play`` evaluates the frames once and keeps what the measurements and the
pictures read; ``check`` turns that into a ``Report`` with a line for every
piece of the cloth, and ``name_pieces`` gives those lines names.
"""

from ._mesh import (
    edges, faces, mesh_at, numpy, pieces, prim_at, rest_points, transform,
    triangles, world)
from .report import (
    Report, _get, _pin_groups, _rel, _rig_prims, _start_frame, posed_reader,
    rest_shape)

LOOKS = 16           # frames at which the slow tests (inside, through) run
LENGTH_LIMIT = 0.05  # change of a piece's length that is worth a look
SHAKE_LIMIT = 0.5    # of a typical edge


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
def name_pieces(stage, mesh, names):
    """Name the separate pieces of ``mesh``, for the reports and pictures.

    ``names`` is a list with a name for every piece, in the order their first
    points come in the mesh, or a dict of name to any one point number of that
    piece. Stored on the mesh as the primvar ``pieceNames``, so name the cloth
    mesh once, when the rig is built."""
    from pxr import Sdf, UsdGeom
    mesh = mesh_at(stage, mesh, "named mesh")
    number, count = pieces(len(rest_points(mesh)), *faces(mesh))
    if isinstance(names, dict):
        found = {int(number[point]): str(name) for name, point in names.items()}
        if len(found) < len(names):
            raise ValueError("two names are on the same piece")
        names = [found.get(k, "piece %d" % k) for k in range(count)]
    if len(names) != count:
        raise ValueError("%s has %d separate pieces, not %d" % (
            mesh.GetPath(), count, len(names)))
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        "pieceNames", Sdf.ValueTypeNames.StringArray, "constant").Set(
        [str(n) for n in names])


def piece_names(mesh, count):
    from pxr import UsdGeom
    names = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("pieceNames")
    names = list(names.Get() or []) if names else []
    return names if len(names) == count else [
        "piece %d" % k for k in range(count)]


def beside(stage):
    """A second stage over the same layers, session included, with an empty
    layer on top as its edit target. Nothing set there reaches ``stage``."""
    from pxr import Sdf, Usd
    session = Sdf.Layer.CreateAnonymous("rigexec-session.usda")
    scratch = Sdf.Layer.CreateAnonymous("rigexec-scratch.usda")
    session.subLayerPaths = [scratch.identifier] + (
        [stage.GetSessionLayer().identifier] if stage.GetSessionLayer() else [])
    out = Usd.Stage.Open(stage.GetRootLayer(), session,
                         stage.GetPathResolverContext())
    out.SetEditTarget(scratch)
    return out


def _each(op, values, where, count):
    """``op`` over the last axis of ``values``, separately for each number in
    ``where``. A number that never occurs gets 0."""
    np = numpy()
    order = np.argsort(where, kind="stable")
    present, first = np.unique(where[order], return_index=True)
    out = np.zeros(values.shape[:-1] + (count,))
    out[..., present] = op.reduceat(values[..., order], first, axis=-1)
    return out


class _Cloth:
    """One cloth mover: its mesh as drawn, its pieces and its played frames."""

    def __init__(self, stage, prim):
        np = numpy()
        self.prim, self.path = prim, str(prim.GetPath())
        self.target = _rel(prim, "rigExec:moves")[0]
        self.mesh = mesh_at(stage, self.target.split(".")[0], "cloth mesh")
        self.drawn, self.faces = rest_points(self.mesh), faces(self.mesh)
        self.pairs = edges(*self.faces)
        self.number, self.count = pieces(len(self.drawn), *self.faces)
        self.names = piece_names(self.mesh, self.count)
        pins = np.array(_get(prim, "rigExec:pinWeights", []), float)
        self.held = (pins >= 0.999 if len(pins) == len(self.drawn)
                     else np.zeros(len(self.drawn), bool))
        rest = rest_shape(stage, prim)
        self.rest = (np.array(rest.Get(), float) if rest else self.drawn)
        self.colliders = _rel(prim, "rigExec:colliders")
        near = self.held.copy()
        for _ in range(2):  # the plug itself may sit in the solid
            near[self.pairs[near[self.pairs].any(1)]] = True
        self.free = self.pairs[~near[self.pairs].any(1)]
        self.frames, self.pins, self.bodies = {}, {}, {}

    def spans(self, points):
        """Every edge's length."""
        np = numpy()
        return np.linalg.norm(points[..., self.pairs[:, 0], :] -
                              points[..., self.pairs[:, 1], :], axis=-1)

    def lengths(self, points):
        """Every piece's length: its edges, added up."""
        np = numpy()
        return _each(np.add, self.spans(points),
                     self.number[self.pairs[:, 0]], self.count)


class Play:
    """One play of a rig: the evaluated points the measurements read."""

    def __init__(self, stage, rig_path, frames=None, samples=None, solid=(),
                 scene=None, shots=(), only_shots=False):
        from pxr import Usd, UsdGeom

        from . import _native
        np = numpy()
        first, last = frames or (stage.GetStartTimeCode(),
                                 stage.GetEndTimeCode())
        self.first, self.last = first, last = int(first), int(last)
        prims = list(_rig_prims(stage, rig_path))
        self.cloths = [_Cloth(stage, p) for p in prims
                       if p.GetTypeName() == "RigExecClothMover"]
        self.wraps = [p for p in prims
                      if p.GetTypeName() == "RigExecSurfaceBindingMover"]
        # Played in order, a cloth with a fixed start costs the same whether
        # every frame is read or a few. Without one each frame costs a window.
        every = samples is None and all(
            _start_frame(c.prim) is not None for c in self.cloths)

        def spread(count, end):
            return sorted({int(round(s)) for s in np.linspace(
                first, max(first, end), max(1, count))})

        self.runs = (range(first, max(first, last - 3) + 1) if every
                     else spread(samples or 12, last - 3))
        self.looks = set(spread(LOOKS, last) if every else self.runs)
        self.wanted = {min(last, s + k) for s in self.runs for k in range(4)}
        self.shots = [min(last, max(first, int(f))) for f in shots]
        self.looks |= set(self.shots)
        self.wanted |= self.looks
        if only_shots:
            self.wanted = self.looks = set(self.shots)
        self.wanted, self.looks = sorted(self.wanted), sorted(self.looks)

        self.solids = []
        for path in ([solid] if isinstance(solid, str) else solid):
            for prim in Usd.PrimRange(prim_at(stage, path, "solid")):
                if prim.IsA(UsdGeom.Mesh):
                    mesh = UsdGeom.Mesh(prim)
                    self.solids.append(
                        (mesh, triangles(*faces(mesh)),
                         transform(rest_points(mesh), world(prim))))
        rig = _native.Rig(stage, str(rig_path))
        rig.compile()
        self.skipped = dict(rig.skipped_operations())
        # The same rig with its cloth switched off, for what the pins follow.
        after = {m["path"]: m["targets"] for m in rig.mover_order()}
        follow = [c for c in self.cloths if c.held.any() and sum(
            c.target in t for t in after.values()) > 1 and not only_shots]
        still = None
        if follow:
            calm = beside(stage)
            for cloth in self.cloths:
                calm.GetPrimAtPath(cloth.path).GetAttribute(
                    "inputs:enabled").Set(False)
            still = _native.Rig(calm, str(rig_path))
            still.compile()

        def moved(pose, target):
            return np.frombuffer(pose.moved_points_bytes(target), np.float32
                                 ).reshape(-1, 3).astype(float)

        self.wrapped = {str(p.GetPath()): {} for p in self.wraps}
        self.solid_at, self.scene_at = {}, {}
        for frame in self.wanted:
            pose = rig.evaluate(float(frame))
            if only_shots:
                self.scene_at[frame] = scene.posed(posed_reader(stage, pose))
                continue
            for cloth in self.cloths:
                cloth.frames[frame] = moved(pose, cloth.target)
            if frame not in self.looks:
                continue
            read = posed_reader(stage, pose)
            for prim in self.wraps:
                self.wrapped[str(prim.GetPath())][frame] = moved(
                    pose, _rel(prim, "rigExec:moves")[0])
            self.solid_at[frame] = [read(mesh)[tris]
                                    for mesh, tris, _ in self.solids]
            for cloth in self.cloths:
                cloth.bodies[frame] = [
                    read(mesh)[triangles(*faces(mesh))] for mesh in (
                        mesh_at(stage, name.split(".")[0], "collider")
                        for name in cloth.colliders)]
            if scene is not None and frame in self.shots:
                self.scene_at[frame] = scene.posed(read)
            if still:
                calm_pose = still.evaluate(float(frame))
                for cloth in follow:
                    cloth.pins[frame] = moved(calm_pose, cloth.target)


def _measure(play, cloth):
    """The numbers of one cloth; ``each`` has them for every piece."""
    np = numpy()
    wanted, looks, count = play.wanted, play.looks, cloth.count
    moves = np.stack([cloth.frames[f] for f in wanted])
    number, held, drawn = cloth.number, cloth.held, cloth.drawn
    size = np.maximum(np.bincount(number, minlength=count), 1)
    typical = float(np.median(cloth.spans(cloth.rest)))

    length = cloth.lengths(moves)
    as_drawn, at_rest = cloth.lengths(drawn), cloth.lengths(cloth.rest)
    safe = np.where(as_drawn > 0, as_drawn, 1)
    against = length / safe - (as_drawn > 0)
    # A piece may settle at its rest length or at the drawn one; how far it is
    # outside the two is what the solver failed to hold.
    outside = np.maximum(
        length / np.where(as_drawn > 0, np.maximum(as_drawn, at_rest), 1),
        2 - length / np.where(as_drawn > 0, np.minimum(as_drawn, at_rest), 1)
    ) - 1
    outside[:, as_drawn == 0] = 0

    drift = max([float(np.linalg.norm(
        cloth.frames[f][held] - (cloth.pins[f] if f in cloth.pins else drawn
                                 )[held], axis=1).max())
        for f in looks] if held.any() else [0.0])
    begin = np.linalg.norm(cloth.frames[wanted[0]] - drawn, axis=1)

    have = [s for s in play.runs
            if all(s + k in cloth.frames for k in range(4))]
    shake = np.zeros((1, len(drawn)))
    if have:
        shake = np.stack([np.linalg.norm(
            cloth.frames[s + 3] - 3 * cloth.frames[s + 2] +
            3 * cloth.frames[s + 1] - cloth.frames[s], axis=1) for s in have])
    worst = _each(np.maximum, shake, number, count)
    end = np.zeros(count)
    if play.last - 1 in cloth.frames:
        end = _each(np.add, np.linalg.norm(
            cloth.frames[play.last] - cloth.frames[play.last - 1], axis=1),
            number, count) / size

    from pxr import UsdGeom
    space = np.array(world(cloth.mesh.GetPrim()), float)
    up = "XYZ".index(str(UsdGeom.GetStageUpAxis(cloth.prim.GetStage())))
    low = np.min([_each(np.minimum, transform(
        cloth.frames[f], space)[:, up], number, count) for f in looks], 0)

    buried = np.zeros((len(looks), count), int)
    through, marks = np.zeros((len(looks), count), int), {}
    base = np.zeros(count, int)
    placed, free = transform(drawn, space), cloth.free
    for _, tris, points in play.solids:
        hit = _crossings(placed[free[:, 0]], placed[free[:, 1]], points[tris])
        base += np.bincount(number[free[hit, 0]], minlength=count)
    for i, frame in enumerate(looks):
        now = transform(cloth.frames[frame], space)
        for corners in cloth.bodies[frame]:
            # A flat sheet encloses nothing.
            if np.abs(np.einsum("ti,ti->t", corners[:, 0], np.cross(
                    corners[:, 1], corners[:, 2])).sum()) > 0:
                inside = _inside(now[~held], corners)
                buried[i] += np.bincount(number[~held][inside],
                                         minlength=count)
        spots = [_crossings(now[free[:, 0]], now[free[:, 1]], corners)
                 for corners in play.solid_at[frame]]
        for hit in spots:
            through[i] += np.bincount(number[free[hit, 0]], minlength=count)
        through[i] = np.maximum(through[i] - base, 0)
        if spots:
            bad = np.logical_or.reduce(spots)
            bad &= through[i][number[free[:, 0]]] > 0
            marks[frame] = now[free[bad]].mean(1)

    each = []
    for k in range(count):
        a, b = int(against[:, k].argmin()), int(against[:, k].argmax())
        s, o = int(worst[:, k].argmax()), int(outside[:, k].argmax())
        c = int(through[:, k].argmax())
        mine = begin[number == k]
        each.append({
            "name": cloth.names[k],
            "start": float(mine.mean()), "start_worst": float(mine.max()),
            "start_length": float(against[0, k]),
            "shortest": float(against[a, k]), "shortest_frame": wanted[a],
            "longest": float(against[b, k]), "longest_frame": wanted[b],
            "outside": float(outside[o, k]), "outside_frame": wanted[o],
            "shake": float(worst[s, k]),
            "shake_frame": have[s] if have else play.first,
            "through": int(through[c, k]), "through_frame": looks[c],
            "through_mean": float(through[:, k].mean()),
            "through_at": {looks[i]: int(through[i, k])
                           for i in np.flatnonzero(through[:, k])},
            "inside": int(buried[:, k].max()), "lowest": float(low[k]),
            "end_speed": float(end[k])})
    return {
        "pieces": count, "typical_edge": typical, "pin_drift": drift,
        "start": {"mean": float(begin.mean()), "worst": float(begin.max())},
        "jitter": {"rms": float(np.sqrt((shake ** 2).mean())),
                   "worst": float(shake.max())},
        "end_speed": float(end @ size / size.sum()),
        "inside_colliders": int(buried.sum(1).max()),
        "each": each, "marks": marks}


def trouble(data):
    """One number for a cloth: over its pieces, the sum of shake and length
    change as shares of their limits, and of the square root of the places it
    passes through (the first one matters more than the twentieth)."""
    return sum(p["shake"] / (SHAKE_LIMIT * data["typical_edge"]) +
               max(0.0, p["outside"]) / LENGTH_LIMIT + p["through_mean"] ** 0.5
               for p in data["each"])


def clean(data):
    """How many pieces are within every limit."""
    return sum(p["shake"] <= SHAKE_LIMIT * data["typical_edge"] and
               p["outside"] <= LENGTH_LIMIT and not p["through"]
               for p in data["each"])


def _table(data, solid, limit=40):
    """A line for every piece, or for the ``limit`` that are worst."""
    each = data["each"]
    if len(each) > limit:
        each = sorted(each, key=lambda p: -trouble(dict(data, each=[p])))
        each = each[:limit]
    wide = max([5] + [len(p["name"]) for p in each])
    lines = ["  %-*s  %8s  %15s  %13s%s  %8s" % (
        wide, "piece", "start", "length", "worst shake",
        "  %12s" % "through" if solid else "", "lowest")]
    for p in each:
        length = "%+.1f to %+.1f%%" % (100 * p["shortest"], 100 * p["longest"])
        cut = ("%d @%d" % (p["through"], p["through_frame"])
               if p["through"] else "-")
        lines.append("  %-*s  %8.3g  %15s  %13s%s  %8.3g" % (
            wide, p["name"], p["start"], length,
            "%.3g @%d" % (p["shake"], p["shake_frame"]),
            "  %12s" % cut if solid else "", p["lowest"]))
    if len(data["each"]) > limit:
        lines.append("  the %d worst of %d" % (limit, len(data["each"])))
    return lines


def _names(each, most=6):
    names = [p["name"] for p in each]
    return ", ".join(names[:most]) + (
        " and %d more" % (len(names) - most) if len(names) > most else "")


def _advice(play, cloth, data):
    np = numpy()
    label, each = cloth.prim.GetName(), data["each"]
    typical, out = data["typical_edge"], []
    if data["pin_drift"] > 0.01 * typical:
        out.append(
            "%s: pinned points stray by %.2g. Something moves them after "
            "the cloth, or they are pinned but follow no part "
            "(rigexec.pin_to_part)." % (label, data["pin_drift"]))
    begin = np.linalg.norm(
        cloth.frames[play.wanted[0]] - cloth.drawn, axis=1)
    groups = _pin_groups(cloth.drawn, *cloth.faces, cloth.held)
    falls = [each[k] for k, (points, places) in enumerate(groups)
             if places < 2 and begin[points].max() > 3 * typical]
    if falls:
        out.append(
            "%s: %s fell %.2g from the drawn shape by frame %d, held at one "
            "place or none. Pinned at every end?" % (
                label, _names(falls), max(p["start_worst"] for p in falls),
                play.wanted[0]))
    off = [p for p in each if abs(p["start_length"]) > 0.03]
    if off and _rel(cloth.prim, "rigExec:restShape"):
        out.append(
            "%s: %s settle at another length than drawn (%s %+.1f%% at frame "
            "%d). rigexec.fit_rest(stage, cloth) corrects it." % (
                label, _names(off),
                *max(((p["name"], 100 * p["start_length"]) for p in off),
                     key=lambda x: abs(x[1])), play.wanted[0]))
    long = [p for p in each if p["outside"] > LENGTH_LIMIT]
    if long:
        bad = max(long, key=lambda p: p["outside"])
        out.append(
            "%s: %s do not hold their length (%s by %.0f%% at frame %d). More "
            "substeps hold it better; if a piece is trapped, exclude the part "
            "it rests in from the collider or pull the shell in (margin)." % (
                label, _names(long), bad["name"], 100 * bad["outside"],
                bad["outside_frame"]))
    shaky = [p for p in each if p["shake"] > SHAKE_LIMIT * typical]
    if shaky:
        bad = max(shaky, key=lambda p: p["shake"])
        out.append("%s: %s shake (%s by %.2g at frame %d; an edge is about "
                   "%.2g). %s" % (
                       label, _names(shaky), bad["name"], bad["shake"],
                       bad["shake_frame"], typical,
                       "Start every frame at one place: rigexec.start_cloth."
                       if _start_frame(cloth.prim) is None else
                       "If a piece is pressed between parts, raise the "
                       "contact's compliance; otherwise raise damping."))
    cut = [p for p in each if p["through"]]
    if cut:
        out.append(
            "%s: %s pass through the solid meshes. Raise "
            "inputs:collisionDepth or lower the contact's compliance; if "
            "the shell is too coarse there, raise rings and sides." % (
                label, _names(cut)))
    return out


def report(play):
    """A ``Play``, measured."""
    np = numpy()
    out = Report(cloth={}, wrap={}, frames=play.wanted, skipped=play.skipped)
    lines = ["Checked %d frames of %d to %d%s" % (
        len(play.wanted), play.first, play.last,
        ", %d of them for cloth inside or through things" % len(play.looks)
        if len(play.looks) < len(play.wanted) and play.cloths else "")]
    look = ["set aside, does not run: %s" % why
            for why in play.skipped.values()]
    for cloth in play.cloths:
        data = out["cloth"][cloth.path] = _measure(play, cloth)
        lines += ["", "Cloth %s, %d pieces, edges about %.2g" % (
            cloth.path, cloth.count, data["typical_edge"])]
        lines += _table(data, bool(play.solids))
        lines += [
            "  start: mean distance from the drawn shape at frame %d. length: "
            "against the drawn length. shake: third difference of position."
            % play.wanted[0],
            "  pins stray by %.2g at most; %.2g a frame of motion left at "
            "frame %d%s" % (
                data["pin_drift"], data["end_speed"], play.last,
                "; %d free points inside a collider at worst" %
                data["inside_colliders"] if cloth.colliders else "")]
        look += _advice(play, cloth, data)
    for prim in play.wraps:
        path = str(prim.GetPath())
        mesh = mesh_at(prim.GetStage(), _rel(
            prim, "rigExec:moves")[0].split(".")[0], "wrapped mesh")
        drawn = rest_points(mesh)
        pairs = edges(*faces(mesh))
        true = np.linalg.norm(drawn[pairs[:, 0]] - drawn[pairs[:, 1]], axis=1)
        pairs, true = pairs[true > 1e-9], true[true > 1e-9]
        change = np.concatenate([np.abs(np.linalg.norm(
            points[pairs[:, 0]] - points[pairs[:, 1]], axis=1)
            / true - 1) for points in play.wrapped[path].values()])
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


def check(stage, rig_path="/Rig", frames=None, samples=None, solid=(),
          picture=None, **view):
    """Play the rig and measure what goes wrong, as a ``Report``.

    ``frames`` is ``(first, last)``, the stage's range unless given. When every
    cloth has a fixed start (``start_cloth``) every frame is played, which
    costs no more than a few would. Otherwise, or with ``samples``, four
    neighbouring frames at that many places.

    For every cloth mover it prints a line for each separate piece, by the name
    ``name_pieces`` gave it, and holds the same numbers under
    ``report["cloth"][path]["each"]``:

    * ``start``: how far the first frame is from the drawn shape
    * ``shortest``, ``longest``: length against the drawn length
    * ``shake``: frame-to-frame shake (third difference of position)
    * ``through``: free edges passing through the meshes under ``solid`` (prim
      paths) at more places than they do as drawn, tested at 16 frames
    * ``lowest``: the lowest point reached, along the stage's up axis

    and for the whole mesh how far pinned points stray, free points inside a
    collider, and motion left at the last frame. For every wrap, how far its
    mesh's edges change length. Lengths are in stage units.

    ``picture`` is a PNG file to draw from the same play, with red marks where
    cloth passes through a solid; ``at=[frames]`` and the arguments of
    ``rigexec.picture`` go with it."""
    from . import load_schema_plugin
    from .sheet import Scene, Shots, draw_sheet, spread
    load_schema_plugin()
    scene, shots = None, ()
    if picture is not None:
        shots = view.pop("at", None) or spread(
            stage if frames is None else frames)
        scene = Scene(stage, **view)
    elif view:
        raise TypeError("unknown argument %s" % ", ".join(view))
    play = Play(stage, rig_path, frames, samples, solid, scene, shots)
    out = report(play)
    if scene:
        draw_sheet([("", Shots(scene, play, out))], picture)
        out["picture"] = str(picture)
        out.text += "\n\nPicture %s, frames %s" % (
            picture, ", ".join(map(str, play.shots)))
    return out


__all__ = ["check", "name_pieces"]
