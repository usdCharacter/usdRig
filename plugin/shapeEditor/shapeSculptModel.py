#
# Shapes and brushes for the Shape Editor, with no Qt in it.
#
# What the panel's Shapes tab does, as calls a script or a headless test can
# make too: which shapes fire on a mesh, the few edits of them worth having
# while debugging, and one brush stroke at a time on a sample or on a joint's
# weights. The work is rigexec.shapes' and rigexec.sculpt's; this module only
# keeps what they need between calls, brackets each edit for undo, and lets
# their refusals through as the ValueError they are.
#
# A finished stroke is also a RECORD: the brush and every pointer sample, with
# the rig, the mesh and the pose it was made in. Replay() makes the stroke
# again, in the panel or from the command line:
#
#     python shapeSculptModel.py stage.usda stroke.json [out.usda]
#
import hashlib
import json
import sys
import time as clock

import numpy as np
from pxr import Sdf, Usd, UsdGeom

import rigExecUndo
import shapeEditorModel

SKINS = ("RigExecSkinMover", "RigExecLayeredSkinMover")
INFLUENCES = "rigExec:influences"
RECORD = "rigExecShapeStroke"
RECORD_VERSION = 1

# How "Mirror" can put a shape's offsets on the other half.
MIRROR_HALF = "half"        # the + side of the axis onto the - side
MIRROR_FLIP = "flip"        # the two halves swapped
MIRROR_OTHER = "other"      # reflected into the other side's shape


def Name(path):
    return str(path).rpartition("/")[2]


def TimeValue(time):
    """rigexec's time for a UsdTimeCode or None: a number, or None."""
    if time is None or (isinstance(time, Usd.TimeCode) and time.IsDefault()):
        return None
    return float(time.GetValue() if isinstance(time, Usd.TimeCode) else time)


class Shape(object):
    """One shape of the mesh and what drives it, as listed and as firing."""

    def __init__(self, info):
        self.path = info["path"]
        self.name = Name(self.path)
        self.samples = info["samples"]
        self.combined = list(info["combined"])
        self.source = info["weight_source"]
        self.weight = 0.0

    def Pose(self, stage):
        """The RigExecPose that drives it, or ''."""
        path = self.source.partition(".")[0]
        prim = stage.GetPrimAtPath(path) if path else None
        return path if prim and prim.GetTypeName() == shapeEditorModel.POSE \
            else ""


class Joint(object):
    """One influence of one skin mover."""

    def __init__(self, mover, index, path):
        self.mover = mover
        self.index = index
        self.path = path
        self.name = Name(path)


class RiggedMesh(object):
    """A mesh a rig deforms: its connectivity, movers and evaluators.

    The evaluators are this module's own, apart from the viewport's, and
    each is made at its first use: compiling a large rig takes seconds.
    """

    def __init__(self, stage, rig, mesh):
        from rigexec import sculpt
        self.stage = stage
        self.rig = str(rig)
        self.mesh = str(mesh)
        geom = UsdGeom.Mesh(stage.GetPrimAtPath(self.mesh))
        self.rest = np.array(geom.GetPointsAttr().Get(), np.float32)
        self.topology = sculpt.Topology(
            len(self.rest), geom.GetFaceVertexCountsAttr().Get(),
            geom.GetFaceVertexIndicesAttr().Get(),
            left_handed=geom.GetOrientationAttr().Get() == "leftHanded")
        self._watcher = None
        self._session = None
        self._posed = {}
        self._maps = {}
        self._surface = None
        self._corners = None

    @classmethod
    def Find(cls, stage, prim=None):
        """The rigged mesh at or above `prim`, else the stage's first one
        with shapes, else its first one at all; None when there is none."""
        rigged = Meshes(stage)
        while prim and not prim.IsPseudoRoot():
            for rig, mesh, _ in rigged:
                if mesh == str(prim.GetPath()):
                    return cls(stage, rig, mesh)
            prim = prim.GetParent()
        rigged.sort(key=lambda found: not found[2])
        return cls(stage, *rigged[0][:2]) if rigged else None

    # -- the rig ---------------------------------------------------------

    @property
    def watcher(self):
        from rigexec import shapes
        if self._watcher is None:
            self._watcher = shapes.RigWatcher(self.stage, self.rig)
        return self._watcher

    def Posed(self, samples):
        """The rigexec PosedShape of a sample, or of a list of them with the
        lead first."""
        from rigexec import shapes
        samples = (samples,) if isinstance(samples, str) else tuple(samples)
        if self._session is None:
            self._session = shapes.SculptSession(self.stage, self.rig)
        if samples not in self._posed:
            if len(self._posed) >= 8:      # each keeps a measurement
                self._posed.clear()
            self._posed[samples] = self._session.open(samples)
        return self._posed[samples]

    def Surface(self, points):
        from rigexec import sculpt
        if self._surface is None:
            self._surface = sculpt.Surface(self.topology, points, threads=4)
        else:
            self._surface.points = points
            self._surface.mask = None
        return self._surface

    def Normals(self, points):
        """A direction out of the surface at each point, not normalized."""
        if self._corners is None:
            geom = UsdGeom.Mesh(self.stage.GetPrimAtPath(self.mesh))
            counts = np.array(geom.GetFaceVertexCountsAttr().Get())
            indices = np.array(geom.GetFaceVertexIndicesAttr().Get())
            first = np.cumsum(counts) - counts
            self._corners = (indices, np.repeat(first, counts), counts, first,
                             -1.0 if geom.GetOrientationAttr().Get() ==
                             "leftHanded" else 1.0)
        indices, start, counts, first, sign = self._corners
        # Each face as a fan about its first point: right for planar ones.
        spokes = points[indices] - points[indices[start]]
        cross = np.cross(spokes[:-1], spokes[1:])
        cross[first[1:] - 1] = 0
        faces = np.add.reduceat(np.r_[cross, np.zeros((1, 3))], first)
        out = np.zeros_like(points)
        for k in range(3):
            out[:, k] = np.bincount(indices, np.repeat(faces[:, k], counts),
                                    len(points))
        return out * sign

    def MirrorMap(self, axis):
        from rigexec import sculpt
        if axis not in self._maps:
            self._maps[axis] = sculpt.MirrorMap(self.rest, axis=axis)
        return self._maps[axis]

    def Points(self, time=None, overrides=None):
        """The deformed points."""
        return self.watcher.points(self.mesh, time=TimeValue(time),
                                   overrides=overrides or {})

    # -- what is there ---------------------------------------------------

    def Mover(self):
        """The mesh's blend-shape mover, or ''."""
        from rigexec import shapes
        return shapes.find_mover(self.stage, self.rig, self.mesh)

    def Shapes(self, time=None):
        """Every Shape of the mesh with its weight now, heaviest first."""
        from rigexec import shapes
        mover = self.Mover()
        if not mover:
            return []
        found = [Shape(info) for info in shapes.list_shapes(self.stage, mover)]
        weights = {fired["shape"]: fired["weight"] for fired in
                   self.watcher.firing(self.mesh, time=TimeValue(time),
                                       minimum_weight=0.0)}
        for shape in found:
            shape.weight = weights.get(shape.path, 0.0)
        found.sort(key=lambda s: -abs(s.weight))
        return found

    def Joints(self):
        """The Joints of every skin mover on the mesh."""
        found = []
        points = Sdf.Path(self.mesh).AppendProperty("points")
        for prim in Usd.PrimRange(self.stage.GetPrimAtPath(self.rig)):
            if prim.GetTypeName() not in SKINS or \
                    points not in _Moves(self.stage, prim):
                continue
            found.extend(
                Joint(str(prim.GetPath()), i, str(path)) for i, path in
                enumerate(prim.GetRelationship(INFLUENCES).GetTargets()))
        return found

    def Controls(self, time=None):
        """{avar path: value} of every rig avar away from its default."""
        time = Usd.TimeCode.Default() if time is None else time
        out = {}
        for prim in Usd.PrimRange(self.stage.GetPrimAtPath(self.rig)):
            for attr in prim.GetAuthoredPropertiesInNamespace("avars"):
                if not isinstance(attr, Usd.Attribute):
                    continue
                value = attr.Get(time)
                if isinstance(value, float) and value != _Default(attr):
                    out[str(attr.GetPath())] = value
        return out


def _Default(attr):
    value = attr.GetPrim().GetPrimDefinition().GetAttributeFallbackValue(
        attr.GetName())
    return 0.0 if value is None else value


def _Moves(stage, mover):
    """The properties a mover writes, a target prim as its points."""
    rel = mover.GetRelationship("rigExec:moves")
    return [t if t.IsPropertyPath() else t.AppendProperty("points")
            for t in (rel.GetForwardedTargets() if rel else [])]


def Meshes(stage):
    """[(rig, mesh, has shapes)] for every mesh a rig's shapes or skins move."""
    found = {}
    for rig in shapeEditorModel.RigRoots(stage):
        for prim in Usd.PrimRange(rig):
            blend = prim.GetTypeName() == "RigExecBlendShapeMover"
            if not blend and prim.GetTypeName() not in SKINS:
                continue
            for target in _Moves(stage, prim):
                mesh = stage.GetPrimAtPath(target.GetPrimPath())
                if target.name == "points" and mesh and mesh.IsA(UsdGeom.Mesh):
                    key = str(rig.GetPath()), str(mesh.GetPath())
                    found[key] = found.get(key, False) or blend
    return [key + (blend,) for key, blend in found.items()]


# -- edits -------------------------------------------------------------------

def Recorded(recorder, undo, label, call):
    """call(), pushed on `undo` as one step.

    A refusal leaves the layer as it was. rigexec authors nothing when it
    refuses, so the specs are put back only when an earlier part of a longer
    edit changed them: putting back a rig's specs compiles it again.
    """
    recorder.Begin()
    try:
        result = call()
    except Exception:
        partly = recorder.Commit(label)
        if partly is not None:
            partly.Undo()
        raise
    edit = recorder.Commit(label)
    if edit is not None and undo is not None:
        undo.Push(edit)
    return result


def _Structural(rigged, undo, label, call):
    """An edit that adds or removes prims of the rig."""
    recorder = rigExecUndo.SpecRecorder(rigged.stage, [rigged.rig])
    return Recorded(recorder, undo, label, call)


def GoToPose(rigged, shape, undo=None, time=None):
    """Turns the controls until the shape's pose fires. Returns
    rigexec's report: the weight reached and the values set."""
    from rigexec import shapes
    pose = shape.Pose(rigged.stage)
    if not pose:
        raise ValueError("%s is not driven by a pose%s" % (
            shape.name, ", but by " + ", ".join(map(Name, shape.combined))
            if shape.combined else ""))
    controls = shapes.read_pose_goal(rigged.stage, pose)[0]
    recorder = rigExecUndo.EditRecorder(rigged.stage, controls)

    def go():
        # An animated control is refused, so a value and not a key is what
        # belongs on the ones that are left.
        reach = rigged.watcher.reach_pose(pose, time=TimeValue(time))
        for path, value in reach["values"].items():
            rigged.stage.GetAttributeAtPath(path).Set(value)
        return reach
    return Recorded(recorder, undo, "Go To %s" % Name(pose), go)


def TurnedChannels(prims, time=None):
    """The rotation avars of `prims` that are not at their default, or all of
    them when every one is."""
    time = Usd.TimeCode.Default() if time is None else time
    channels = [attr for prim in prims for attr in
                (prim.GetAttribute("avars:" + n) for n in ("rx", "ry", "rz"))
                if attr]
    turned = [a for a in channels if a.Get(time) != _Default(a)]
    return [str(a.GetPath()) for a in turned or channels]


def NewShapeHere(rigged, controls, name="", undo=None, time=None):
    """A pose where `controls` have put the rig and a shape it drives."""
    from rigexec import shapes
    if not controls:
        raise ValueError("select the control that was turned to get here")

    def add():
        mover = shapes.ensure_mover(rigged.stage, rigged.rig, rigged.mesh)
        return rigged.watcher.add_pose_here(controls, mover, name=name,
                                            time=TimeValue(time))
    return _Structural(rigged, undo, "New Shape", add)


def AddInBetween(rigged, shape, name="", undo=None):
    """An in-between of `shape` at the weight it has now."""
    from rigexec import shapes
    return _Structural(
        rigged, undo, "In-Between of %s" % shape.name,
        lambda: shapes.add_in_between(rigged.stage, shape.path, shape.weight,
                                      name))


def Mirror(rigged, shape, sample, axis, how, undo=None):
    """Reflects one sample. Returns (points moved, points left without an
    opposite, the sample written)."""
    from rigexec import shapes
    to = None
    if how == MIRROR_OTHER:
        other = shapes.find_other_side(rigged.stage, shape.path)
        if not other:
            raise ValueError("no shape has %s's name with the other side's "
                             "word in it" % shape.name)
        to = "%s/%s" % (other, Name(sample))
    rest = rigged.rest[:, axis]
    pairs = rigged.MirrorMap(axis)
    sources = np.nonzero(rest >= pairs.plane)[0] \
        if how == MIRROR_HALF else None
    moved, unmatched = _Structural(
        rigged, undo, "Mirror %s" % shape.name,
        lambda: shapes.mirror_deltas(
            rigged.stage, sample, pairs.partner, axis,
            mode="flip" if how == MIRROR_FLIP else "mirror",
            sources=sources, to=to))
    return moved, len(unmatched), to or sample


def _Written(stage, info):
    """The attributes an edit of a sample's offsets writes."""
    held = info["source"]
    if info["dense"]:
        return [held if "." in held else held + ".points"]
    # The arrays that go point by point with the offsets follow them.
    return [held + ".offsets", held + ".pointIndices"] + [
        str(attr.GetPath()) for attr in
        stage.GetPrimAtPath(held).GetAuthoredAttributes()
        if attr.GetName() == "normalOffsets" or
        attr.GetName().startswith("inbetweens:")]


def Clear(rigged, samples, undo=None):
    """Empties the offsets of samples, as one step. Returns rigexec's dicts,
    one each: `done`, and the `reason` where one could not be."""
    from rigexec import shapes
    recorder = rigExecUndo.EditRecorder(rigged.stage, [
        path for shape in rigged.Shapes() for info in shape.samples
        if info["path"] in samples for path in _Written(rigged.stage, info)])
    return Recorded(recorder, undo, "Clear %s" % (
        Name(samples[0]) if len(samples) == 1 else
        "%d Samples" % len(samples)),
        lambda: shapes.scale_deltas(rigged.stage, list(samples), 0.0))


def Combine(rigged, chosen, name="", mode="product", undo=None):
    """A new shape that fires when all of `chosen` do."""
    from rigexec import shapes

    mover = rigged.Mover()

    def add(stage):
        made = shapes.create_shape(
            stage, mover, name or "_".join(s.name for s in chosen))
        shapes.combine_shapes(stage, made, [s.path for s in chosen], mode)
        return made
    # One change, so that a viewport compiles the rig once.
    return _Structural(rigged, undo, "Combine Shapes",
                       lambda: shapes.one_edit(rigged.stage, add))


# -- strokes -----------------------------------------------------------------

def PointBrushes():
    """The point brushes that need nothing the panel cannot give them."""
    from rigexec import sculpt
    return {name: info for name, info in sculpt.point_brushes().items()
            if not info["needs_source"] and not info["paints_mask"]}


def WeightBrushes():
    from rigexec import sculpt
    return [name for name in sculpt.weight_brushes() if name != "clone"]


def _Digest(*arrays):
    made = hashlib.sha1()
    for array in arrays:
        made.update(np.ascontiguousarray(array).tobytes())
    return made.hexdigest()


class _Stroke(object):
    """One stroke, previewed on the stage as it goes and one undo step after.

    Begin(brush, axis), Dab(samples) as they arrive, Preview() when there is
    time to draw, then End() or Cancel(). `axis` mirrors the stroke.
    """

    def __init__(self, rigged, attributes, time):
        self.rigged = rigged
        self.time = time
        self.surface = None
        self.record = None
        self.result = None
        self._undo = rigExecUndo.EditRecorder(rigged.stage, attributes)
        self._head = {}

    def _Open(self, axis, surface, points):
        """The stroke began on `points`: from here on the stage may change."""
        rigged = self.rigged
        self.surface = surface
        self._head = {
            "format": RECORD, "version": RECORD_VERSION,
            "rig": rigged.rig, "mesh": rigged.mesh,
            "time": TimeValue(self.time),
            "mirror_axis": axis,
            "start": _Digest(points),
        }
        self._undo.Begin()

    def _Close(self, undo, label, changes):
        self.result = _Digest(*changes)
        self.record = dict(
            self._head, controls=self.rigged.Controls(self.time),
            target=self.Target(), result=self.result,
            report={k: v for k, v in self.stroke.report.items()
                    if k != "seconds"},
            stroke=self.stroke.record())
        edit = self._undo.Commit(label)
        if edit is not None and undo is not None:
            undo.Push(edit)

    def Cancel(self):
        self.stroke.cancel()
        self._undo.Abort()


class PointStroke(_Stroke):
    """A stroke on the posed mesh that ends up in one sample's offsets.

    `also` is more (Shape, sample) to give the same offsets, so that all of
    them together put the mesh where it was drawn; the brushes that work on
    offsets work on each one's own. `left_out` is {sample: why} for those that
    could not take part, once it has begun.
    """

    def __init__(self, rigged, shape, sample, time=None, also=()):
        from rigexec import sculpt
        self.shape = shape
        self.samples = [sample] + [other for _, other in also]
        self.left_out = {}
        self.stroke = sculpt.PointStroke()
        written = []
        for one, path in [(shape, sample)] + list(also):
            written += _Written(rigged.stage, next(
                s for s in one.samples if s["path"] == path))
        super(PointStroke, self).__init__(
            rigged, list(dict.fromkeys(written)), time)

    def Target(self):
        target = {"sample": self.samples[0]}
        if len(self.samples) > 1:
            target["also"] = self.samples[1:]
        return target

    def Begin(self, brush, axis=None, replay=None):
        from rigexec import shapes
        rigged = self.rigged
        self.posed = rigged.Posed(self.samples)
        self.left_out = self.posed.refused
        self.samples = self.posed.samples
        measured = self.posed.measure(time=TimeValue(self.time))
        if not measured["ok"]:
            raise ValueError(measured["reason"])
        self.start = self.posed.points
        kind = replay.split("\n")[1].split()[1] if replay else brush.kind
        self.before = []
        for sample in self.samples:
            indices, offsets = shapes.read_deltas(rigged.stage, sample)
            self.before.append(np.zeros_like(self.start))
            self.before[-1][indices] = offsets
        base = None
        self.each = False
        if PointBrushes()[kind]["needs_base"]:
            self.each = len(self.samples) > 1
            base = self.posed.scaled_points(0.0) if self.each else \
                rigged.Points(self.time, shapes.mute_shapes([self.shape.path]))
        self.touched = np.zeros(len(self.start), bool)
        self.previewed = False
        surface = rigged.Surface(self.start)
        given = dict(base=base, mirror=None if axis is None else
                     rigged.MirrorMap(axis),
                     own=self.before if self.each else None)
        if replay:
            self.stroke.replay(replay, surface, **given)
            self.touched[:] = (surface.points != self.start).any(axis=1)
        else:
            self.stroke.begin(surface, brush, **given)
        self._Open(axis, surface, self.start)

    def Dab(self, samples):
        changed, _ = self.stroke.dab(samples)
        self.touched[changed] = True

    def Preview(self):
        from rigexec import shapes
        at = np.nonzero(self.touched)[0]
        if not len(at):
            return
        moves = self.surface.points[at] - self.start[at]
        solved, offsets = self.posed.solve(at, moves)
        if len(solved):
            self._Put(solved, offsets)
            self.previewed = True

    def _Put(self, at, offsets):
        """The offsets there were, and `offsets` more, at some points."""
        from rigexec import shapes
        _Require(shapes.replace_each(
            self.rigged.stage, self.samples,
            [(at, before[at] + offsets) for before in self.before]))

    def End(self, undo=None):
        """Authors the stroke. Returns rigexec's refine report, or None when
        the brush moved nothing or worked on each shape's own offsets."""
        from rigexec import shapes
        stage = self.rigged.stage
        changed, moves = self.stroke.end()
        try:
            if self.previewed:
                self._Put(np.nonzero(self.touched)[0], 0.0)
            refined = None
            if self.each:
                _Require(shapes.add_each(stage, self.samples, [
                    self.stroke.own_deltas(k)
                    for k in range(len(self.samples))]))
            elif len(changed):
                refined = self.posed.refine(changed, moves)
                if not refined["ok"]:
                    raise ValueError(refined["reason"])
                _Require(shapes.add_deltas(
                    stage, self.samples, refined["indices"],
                    refined["offsets"]))
        except Exception:
            self._undo.Abort()
            raise
        name = Name(self.shape.path)
        if len(self.samples) > 1:
            name += " and %d More" % (len(self.samples) - 1)
        self._Close(undo, "Sculpt %s" % name,
                    (changed, moves))
        return refined


def _Require(edits):
    """Raises the reason of the first sample that was not edited."""
    for edit in edits:
        if not edit["done"]:
            raise ValueError(edit["reason"])


def JointWeights(rigged, joint):
    """The weight `joint` has on every point."""
    from rigexec import shapes
    indices, weights = shapes.read_skin_weights(rigged.stage, joint.mover)
    return (weights * (indices == joint.index)).sum(axis=1)


class WeightStroke(_Stroke):
    """A stroke on the posed mesh that paints one joint's weights."""

    def __init__(self, rigged, joint, time=None):
        from rigexec import sculpt
        self.joint = joint
        self.stroke = sculpt.WeightStroke()
        super(WeightStroke, self).__init__(
            rigged, [joint.mover + ".rigExec:" + name for name in
                     ("jointIndices", "jointWeights", "elementSize")], time)

    def Target(self):
        return {"mover": self.joint.mover, "joint": self.joint.path,
                "influence": self.joint.index}

    def _Partners(self, axis):
        """Which influence mirrors to which: itself where it has none."""
        import gizmoFrames
        from rigexec import sculpt
        stage = self.rigged.stage
        joints = [stage.GetPrimAtPath(p) for p in stage.GetPrimAtPath(
            self.joint.mover).GetRelationship(INFLUENCES).GetTargets()]
        rest = [tuple(gizmoFrames.RestSpace(j, Usd.TimeCode.Default())
                      .ExtractTranslation()) for j in joints]
        partner = sculpt.pair_influences(
            np.array(rest, np.float32), [j.GetName() for j in joints], axis,
            self.rigged.MirrorMap(axis).plane)
        return [i if p < 0 else int(p) for i, p in enumerate(partner)]

    def Begin(self, brush, axis=None, replay=None):
        from rigexec import sculpt, shapes
        rigged = self.rigged
        indices, weights = shapes.read_skin_weights(rigged.stage,
                                                    self.joint.mover)
        if not weights.size:
            raise ValueError("%s has no joint weights" % self.joint.mover)
        count = sum(1 for j in rigged.Joints() if j.mover == self.joint.mover)
        self.skin = sculpt.SkinTable(indices, weights, weights.shape[1], count)
        points = rigged.Points(self.time)
        surface = rigged.Surface(points)
        given = {}
        if axis is not None:
            given = dict(mirror=rigged.MirrorMap(axis),
                         mirror_influence=self._Partners(axis))
        if replay:
            self.stroke.replay(replay, surface, self.skin, **given)
        else:
            self.stroke.begin(surface, self.skin, brush,
                              influence=self.joint.index, **given)
        self._Open(axis, surface, points)

    def Dab(self, samples):
        self.stroke.dab(samples)

    def Weights(self):
        """The painted joint's weight on every point."""
        return self.skin.influence_weights(self.joint.index)

    def Preview(self):
        from rigexec import shapes
        shapes.write_skin_weights(self.rigged.stage, self.joint.mover,
                                  self.skin.indices, self.skin.weights)

    def End(self, undo=None):
        """Authors the stroke. Returns the brush's report."""
        done = self.stroke.end()
        try:
            if len(done[0]):
                self.Preview()
        except Exception:
            self._undo.Abort()
            raise
        self._Close(undo, "Paint %s" % self.joint.name, done[:3])
        return self.stroke.report


# -- records -----------------------------------------------------------------

def WriteRecord(record):
    """A record as text."""
    return json.dumps(record, indent=1, sort_keys=True) + "\n"


def ReadRecord(text):
    try:
        record = json.loads(text)
    except ValueError as error:
        raise ValueError("this is not a stroke record: %s" % error)
    if not isinstance(record, dict) or record.get("format") != RECORD:
        raise ValueError("this is not a stroke record")
    if record.get("version") != RECORD_VERSION:
        raise ValueError("the stroke record has version %s; %d is known" %
                         (record.get("version"), RECORD_VERSION))
    return record


def SetControls(rigged, controls, time=None):
    """Puts the rig's avars where `controls` has them, and the ones it does
    not name at their defaults. Returns the paths that could not be set."""
    time = Usd.TimeCode.Default() if time is None else time
    missing = []
    now = rigged.Controls(time)
    for path in sorted(set(controls) | set(now)):
        attr = rigged.stage.GetAttributeAtPath(path)
        if not attr:
            missing.append(path)
            continue
        value = controls.get(path, _Default(attr))
        if attr.Get(time) != value:
            attr.Set(value, time if attr.ValueMightBeTimeVarying()
                     else Usd.TimeCode.Default())
            if attr.Get(time) != value:
                missing.append(path)
    return missing


class _Steps(list):
    """An undo stack that only collects."""
    Push = list.append


def Replay(stage, record, undo=None, pose=True, rigged=None):
    """Makes a recorded stroke again on the mesh it names.

    `pose` first puts the controls where they were; that is part of the undo
    step. Returns a dict: `stroke`, whose record can be written again,
    `same_start` (the deformed mesh stood where the recorded stroke began, to
    the bit), `same_result` (the brush did the same, to the bit), and
    `missing`, the avars that could not be set.
    """
    if rigged is None or (rigged.rig, rigged.mesh) != (record["rig"],
                                                       record["mesh"]):
        if not stage.GetPrimAtPath(record["mesh"]):
            raise ValueError("%s is not on this stage" % record["mesh"])
        rigged = RiggedMesh(stage, record["rig"], record["mesh"])
    time = record["time"]
    time = None if time is None else Usd.TimeCode(time)
    target = record["target"]
    if "sample" in target:
        owners = {info["path"]: s for s in rigged.Shapes(time)
                  for info in s.samples}
        samples = [target["sample"]] + target.get("also", [])
        for sample in samples:
            if sample not in owners:
                raise ValueError("%s is not a sample of the mesh's shapes" %
                                 sample)
        stroke = PointStroke(rigged, owners[samples[0]], samples[0], time,
                             [(owners[s], s) for s in samples[1:]])
    else:
        joint = next((j for j in rigged.Joints() if (j.mover, j.path) ==
                      (target["mover"], target["joint"])), None)
        if joint is None:
            raise ValueError("%s is not an influence of %s" % (
                target["joint"], target["mover"]))
        stroke = WeightStroke(rigged, joint, time)
    steps = _Steps()
    missing = []
    if pose:
        paths = set(record["controls"]) | set(rigged.Controls(time))
        recorder = rigExecUndo.EditRecorder(
            stage, sorted(p for p in paths if stage.GetAttributeAtPath(p)))
        missing = Recorded(recorder, steps, "Pose", lambda: SetControls(
            rigged, record["controls"], time))
    try:
        stroke.Begin(None, record["mirror_axis"], replay=record["stroke"])
        stroke.End(steps)
    except Exception:
        for edit in reversed(steps):
            edit.Undo()
        raise
    if steps and undo is not None:
        undo.Push(rigExecUndo.Edit("Replay Stroke", [
            entry for edit in steps for entry in edit.entries]))
    return {"stroke": stroke, "missing": missing,
            "same_start": stroke.record["start"] == record["start"],
            "same_result": stroke.result == record["result"]}


def main(arguments):
    if len(arguments) not in (2, 3):
        print("usage: shapeSculptModel.py stage.usda stroke.json [out.usda]")
        return 2
    import rigexec
    rigexec.load_schema_plugin()
    stage = Usd.Stage.Open(arguments[0])
    stage.SetEditTarget(stage.GetSessionLayer())
    with open(arguments[1], encoding="utf-8") as source:
        record = ReadRecord(source.read())
    began = clock.perf_counter()
    done = Replay(stage, record)
    print("%s in %.2f s: %s" % (done["stroke"].Target(),
                                clock.perf_counter() - began,
                                done["stroke"].stroke.report))
    print("starts where it was recorded: %s; same result: %s" % (
        done["same_start"], done["same_result"]))
    for path in done["missing"]:
        print("could not be set: %s" % path)
    if len(arguments) == 3:
        stage.GetSessionLayer().Export(arguments[2])
    return 0 if done["same_result"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
