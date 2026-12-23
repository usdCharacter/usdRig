"""What a drag on a touch region does: the reading and the arithmetic.

No Qt. `touchPoseUI` is the mouse and the viewport; this module turns the
RigExecTouchDrag prims under a region, and how far the pointer has moved,
into one value for each avar they drive. See docs/specs/touch-drags.md.

THREE STEPS, one class each.

  * `TouchDrag` is a drag as the stage describes it: a way across the skin,
    the avars in the RigExecWidgetAPI vocabulary, and why it cannot run if
    it cannot.
  * `Track` is that drag laid on the skin at the pressed point, from one
    camera. It reduces to a two-number gradient, the skin distance one pixel
    across and one pixel up is worth, so a drag sample costs a dot product.
  * `Gesture` is one press: the tracks of every drag of the region, the
    values the avars had, and the values they get for a pointer motion. It
    always works from the press, never from the previous sample, so a drag
    out and back ends where it started.

THE OPS are the ones the viewport widgets name, with the meaning they have
there. They live here, in a host, and not in RigExec: the engine evaluates
avars and does not know that a gesture wrote them.
"""
import math
from collections import OrderedDict

from pxr import Gf, Sdf, Usd, UsdGeom


DRAG_TYPE = "RigExecTouchDrag"
CALLBACK_TYPE = "RigExecWidgetCallback"

DIRECTION = "rigExec:touch:direction"
SPACE = "rigExec:touch:space"
TRAVEL = "rigExec:touch:travel"
UP = "rigExec:touch:up"
SOURCE = "guide:source"
DRIVES = "rigExec:widget:drives"
DRIVE_RANGES = "rigExec:widget:driveRanges"
RANGE = "rigExec:widget:range"
DEFAULT = "rigExec:widget:default"
CALLBACKS = "rigExec:widget:callbacks"
EVENT = "rigExec:callback:event"
OPS = "rigExec:callback:ops"

SPACES = ("surface", "frame", "screen")
AXES = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1),
        "-X": (-1, 0, 0), "-Y": (0, -1, 0), "-Z": (0, 0, -1)}

# Skin seen at less than this share of its face-on size stops amplifying the
# pointer. Without it a pull across a nearly edge-on surface would be divided
# by almost nothing and throw the avar to its limit in a pixel.
GRAZING = 0.35

# Skin nearer to the pivot than this share of how far its region reaches turns
# the joint as if it were that far out. Right at a joint a hair's motion would
# be half a turn.
NEAR = 0.35

# Two directions closer to parallel than this give no usable tangent.
PARALLEL = 0.2

# How much of the motion counts while the fine-control key is held.
FINE = 0.2

_EPSILON = 1e-9


class Op(object):
    """One registered op: where in a callback it may stand, what it reads."""

    __slots__ = ("name", "role", "settings", "refusal")

    def __init__(self, name, role, settings=None, refusal=None):
        self.name = name
        self.role = role              # "reads", "maps" or "either"
        self.settings = settings or {}
        self.refusal = refusal        # why a touch drag cannot run it


REGISTRY = OrderedDict((op.name, op) for op in (
    Op("grabPoint", "reads",
       refusal="grabPoint solves for a drawn handle, and a touch drag has "
               "none"),
    Op("angleDelta", "reads"),
    Op("slideDelta", "reads"),
    Op("falloff", "maps", {"width": 1.0},
       refusal="falloff has nothing to spread to: a touch drag holds every "
               "avar it drives"),
    Op("ramp", "maps", {"power": 1.0}),
    Op("snap", "maps", {"step": 1.0}),
    Op("clamp", "maps"),
    Op("reset", "either"),
))


class Callback(object):
    """A RigExecWidgetCallback as read: its event, its ops, its settings."""

    __slots__ = ("path", "event", "ops", "settings", "problem", "notes")

    def __init__(self, path, event, ops, settings=None):
        self.path = str(path)
        self.event = event
        self.ops = list(ops)
        self.settings = dict(settings or {})
        self.notes = []
        self.problem = self._Problem()

    def _Problem(self):
        if not self.ops:
            return "its %s names no op" % self.event
        for index, name in enumerate(self.ops):
            op = REGISTRY.get(name)
            if op is None:
                return "no op named %s" % name
            if op.role == "reads" and self.event != "drag":
                return "%s reads a drag, not a %s" % (name, self.event)
            if op.role == "reads" and index:
                return "%s reads the drag, so it comes first" % name
            if op.role == "maps" and not index:
                return "%s has no change to map when it is first" % name
            if op.refusal:
                return op.refusal
            if name in self.ops[:index]:
                return "%s appears twice" % name
        return None

    def Setting(self, op, name):
        return float(self.settings.get(
            (op, name), REGISTRY[op].settings[name]))

    @classmethod
    def FromPrim(cls, prim):
        event = _Value(prim, EVENT, "drag")
        settings, notes = {}, []
        for attr in prim.GetAttributes():
            parts = attr.GetName().split(":")
            if len(parts) != 3 or parts[0] != "inputs":
                continue
            op = REGISTRY.get(parts[1])
            if op is None or parts[2] not in op.settings:
                notes.append("%s: no op reads it" % attr.GetName())
                continue
            value = attr.Get()
            if value is not None:
                settings[(parts[1], parts[2])] = float(value)
        callback = cls(prim.GetPath(), str(event),
                       [str(o) for o in (_Value(prim, OPS, None) or ())],
                       settings)
        callback.notes = notes
        return callback


class Drive(object):
    """One avar a drag moves.

    `attr` is where a write lands, a proxy avar's source. `range` is the
    drag's own driveRanges entry or None, `limits` the avar's own.
    """

    __slots__ = ("path", "name", "range", "limits", "rest")

    def __init__(self, path, name=None, range=None, limits=None, rest=0.0):
        self.path = Sdf.Path(str(path))
        self.name = name or self.path.name
        self.range = range
        self.limits = limits
        self.rest = float(rest)

    @property
    def span(self):
        return self.range or self.limits

    @property
    def width(self):
        span = self.span
        return span[1] - span[0] if span else 0.0

    def Share(self, value):
        """Where a value is in the span, 0 at its first end, 1 at its last."""
        return (value - self.span[0]) / self.width if self.width else 0.0

    def At(self, share):
        return self.span[0] + share * self.width

    def Clamp(self, value):
        for ends in (self.range, self.limits):
            if ends:
                value = min(max(value, min(ends)), max(ends))
        return value


class TouchDrag(object):
    """One way of pulling a region, as the stage describes it.

    `problem` is why it cannot run, or None. A drag with a problem never
    moves anything: half of a mapping would give a wrong pose.
    """

    def __init__(self, path, direction=(1.0, 0.0, 0.0), space="surface",
                 travel=0.0, up="Y", source=None, drives=(), range=(0, 1),
                 default=None, callbacks=(), problem=None):
        self.path = str(path)
        self.name = self.path.rsplit("/", 1)[-1]
        self.space = space
        self.up = up
        self.source = source
        self.travel = float(travel)
        self.drives = list(drives)
        self.range = (float(range[0]), float(range[1]))
        self.default = default
        self.callbacks = OrderedDict()
        self.notes = []
        length = math.sqrt(sum(float(d) ** 2 for d in direction))
        self.direction = (tuple(float(d) / length for d in direction)
                          if length > _EPSILON else None)
        for callback in callbacks:
            self.notes.extend(callback.notes)
            if callback.event in self.callbacks:
                problem = problem or ("two callbacks answer a %s"
                                      % callback.event)
            self.callbacks.setdefault(callback.event, callback)
        self.problem = problem or self._Problem()
        if default is not None and not self.problem:
            share = ((default - self.range[0])
                     / (self.range[1] - self.range[0]))
            for drive in self.drives:
                if drive.width:
                    drive.rest = drive.At(share)

    def _Problem(self):
        if not self.drives:
            return "it drives no avar"
        if not self.range[1] > self.range[0]:
            return "its range runs backwards"
        if not self.callbacks:
            return "no callback answers a gesture on it"
        for callback in self.callbacks.values():
            if callback.problem:
                return callback.problem
        drag = self.callbacks.get("drag")
        if drag is None:
            return None
        if self.space not in SPACES:
            return "no space named %s" % self.space
        if self.up not in AXES:
            return "no axis named %s" % self.up
        if self.direction is None:
            return "its direction has no length"
        if self.space != "frame" and math.hypot(*self.direction[:2]) < 1e-6:
            return "only frame space reads the Z of a direction"
        if drag.ops[0] == "slideDelta":
            if not self.travel > 0:
                return "slideDelta needs a rigExec:touch:travel above zero"
            for drive in self.drives:
                if not drive.width:
                    return ("slideDelta has no range for %s: give it "
                            "driveRanges or limits" % drive.name)
        if drag.ops[0] == "angleDelta" and not self.source:
            return "angleDelta needs a guide:source to turn about"
        return None

    @property
    def answers_drag(self):
        return not self.problem and "drag" in self.callbacks

    @classmethod
    def FromPrim(cls, prim):
        stage = prim.GetStage()
        problem = None
        ranges = [(float(r[0]), float(r[1]))
                  for r in (_Value(prim, DRIVE_RANGES, None) or ())]
        targets = _Targets(prim, DRIVES)
        if ranges and len(ranges) != len(targets):
            problem = "%d driveRanges for %d drives" % (len(ranges),
                                                        len(targets))
        root = _RigRoot(prim)
        drives = []
        for index, target in enumerate(targets):
            drive, why = _ReadDrive(stage, target,
                                    ranges[index] if index < len(ranges)
                                    else None)
            problem = problem or why
            if drive is not None:
                drives.append(drive)
                theirs = _RigRoot(stage.GetPrimAtPath(target.GetPrimPath()))
                if root is not None and theirs != root:
                    problem = problem or "%s is on another rig" % target
        written = [drive.path for drive in drives]
        if len(set(written)) != len(written):
            problem = problem or "two of its drives are one avar"
        callbacks = []
        for target in _Targets(prim, CALLBACKS):
            callback = stage.GetPrimAtPath(target)
            if not callback or callback.GetTypeName() != CALLBACK_TYPE:
                problem = problem or "no callback at %s" % target
                continue
            callbacks.append(Callback.FromPrim(callback))
        sources = _Targets(prim, SOURCE)
        if sources and not stage.GetPrimAtPath(sources[0]):
            problem = problem or "no guide:source at %s" % sources[0]
        default = _Value(prim, DEFAULT, None)
        return cls(prim.GetPath(),
                   direction=_Value(prim, DIRECTION, (1.0, 0.0, 0.0)),
                   space=str(_Value(prim, SPACE, "surface")),
                   travel=_Value(prim, TRAVEL, 0.0),
                   up=str(_Value(prim, UP, "Y")),
                   source=str(sources[0]) if sources else None,
                   drives=drives, range=_Value(prim, RANGE, (0.0, 1.0)),
                   default=None if default is None else float(default),
                   callbacks=callbacks, problem=problem)


def _Value(prim, name, fallback):
    attr = prim.GetAttribute(name)
    value = attr.Get() if attr else None
    return fallback if value is None else value


def _Targets(prim, name):
    rel = prim.GetRelationship(name)
    return list(rel.GetForwardedTargets()) if rel else []


def _RigRoot(prim):
    while prim and not prim.IsPseudoRoot():
        if prim.GetTypeName() == "RigExecRoot":
            return prim.GetPath()
        prim = prim.GetParent()
    return None


def _ReadDrive(stage, target, span):
    """(Drive, None), or (None, why the avar cannot be moved)."""
    import avarEditorModel
    from rigexec import avars

    prim = stage.GetPrimAtPath(target.GetPrimPath())
    attr = stage.GetAttributeAtPath(target)
    if not attr or not attr.IsDefined():
        return None, "no avar at %s" % target
    if (not attr.GetName().startswith("avars:")
            or prim.GetTypeName() not in ("RigExecControl", "RigExecJoint")):
        return None, "%s is not an avar of a control or joint" % target
    written = avars.authoritative_avar(attr)
    if written.HasAuthoredConnections():
        import animLayerModel
        if animLayerModel.LayerStackFor(written) is None:
            return None, "a mover writes %s" % written.GetPath()
    try:
        rest = float(avarEditorModel.FallbackValue(written.GetPrim(),
                                                   written))
    except (TypeError, ValueError):
        return None, "%s is not a number" % target
    limits = (avarEditorModel.AuthoredLimits(attr)
              or avarEditorModel.AuthoredLimits(written))
    return Drive(written.GetPath(),
                 name="%s %s" % (prim.GetName(), attr.GetBaseName()),
                 range=span, limits=limits, rest=rest), None


def HasDrags(region):
    """Whether a region prim has a drag of its own, live or not."""
    return any(child.GetTypeName() == DRAG_TYPE
               for child in region.GetChildren())


def ReadDrags(region):
    """Every RigExecTouchDrag directly under a region prim, in order."""
    return [TouchDrag.FromPrim(child) for child in region.GetChildren()
            if child.GetTypeName() == DRAG_TYPE]


class View(object):
    """The camera and pane a gesture is seen through.

    Pixels are Qt's, top-left origin and y down. Motions are given and kept
    that way, and every flip happens here.
    """

    def __init__(self, frustum, width, height):
        self.width = float(width)
        self.height = float(height)
        self._matrix = (frustum.ComputeViewMatrix()
                        * frustum.ComputeProjectionMatrix())
        rows = frustum.ComputeViewInverse()
        self.right = Gf.Vec3d(rows.GetRow3(0)).GetNormalized()
        self.up = Gf.Vec3d(rows.GetRow3(1)).GetNormalized()
        self.back = Gf.Vec3d(rows.GetRow3(2)).GetNormalized()

    def Project(self, point):
        """The pixel a world point is seen at."""
        ndc = self._matrix.Transform(Gf.Vec3d(point))
        return ((ndc[0] + 1.0) * 0.5 * self.width,
                (1.0 - ndc[1]) * 0.5 * self.height)

    def Step(self, point, direction):
        """Pixels moved for each unit along a world direction at a point."""
        # Small against the distance to the camera, so it reads the slope at
        # the point and not the perspective of a long step.
        step = 1e-3 / max(self.Scale(point), 1e-12)
        a = self.Project(point)
        b = self.Project(Gf.Vec3d(point) + Gf.Vec3d(direction) * step)
        return ((b[0] - a[0]) / step, (b[1] - a[1]) / step)

    def Scale(self, point):
        """Pixels one world unit covers at a point, seen face on."""
        a = self.Project(point)
        b = self.Project(Gf.Vec3d(point) + self.right)
        return math.hypot(b[0] - a[0], b[1] - a[1])


def _Damped(size, floor):
    """1/size, eased to zero below `floor` in place of running away."""
    return size / max(size, floor) ** 2


def SkinAxes(normal, up, view):
    """(right, up) lying on the skin, for someone facing it.

    `up` is projected onto the skin. Where the skin faces along it, the
    viewport's own up is used, and then the way it looks.
    """
    normal = Gf.Vec3d(normal).GetNormalized()
    for candidate in (Gf.Vec3d(up), view.up, view.back):
        candidate = candidate.GetNormalized()
        along = candidate - normal * Gf.Dot(candidate, normal)
        if along.GetLength() > PARALLEL:
            along = along.GetNormalized()
            return Gf.Cross(along, normal).GetNormalized(), along
    raise ValueError("no axis lies on the skin")


class Track(object):
    """A drag laid on the skin at the pressed point.

    `gradient` is world units along the drag for each pixel right and each
    pixel down. `axis` is the way it runs, in world space, for drawing.
    `reach` is how far the pressed region gets from the drag's pivot.
    """

    def __init__(self, drag, view, point, normal, frame=None, scale=1.0,
                 reach=0.0):
        self.drag = drag
        self.view = view
        self.point = Gf.Vec3d(point)
        self.scale = float(scale) or 1.0
        frame = Gf.Matrix4d(1.0) if frame is None else Gf.Matrix4d(frame)
        axes = [Gf.Vec3d(frame.GetRow3(i)).GetNormalized() for i in range(3)]
        self.pivot = frame.ExtractTranslation()
        self.arm = max((self.point - self.pivot).GetLength(), NEAR * reach)
        facing = view.Scale(point)
        x, y, z = drag.direction
        if drag.space == "screen":
            self.axis = (view.right * x + view.up * y).GetNormalized()
            length = math.hypot(x, y)
            self.gradient = (x / length / facing, -y / length / facing)
        elif drag.space == "frame":
            self.axis = (axes[0] * x + axes[1] * y
                         + axes[2] * z).GetNormalized()
            seen = view.Step(point, self.axis)
            self.gradient = _AxisGradients([seen], GRAZING * facing)[0]
        else:
            letter = AXES[drag.up]
            up = (axes[0] * letter[0] + axes[1] * letter[1]
                  + axes[2] * letter[2])
            if Gf.Dot(Gf.Vec3d(normal), view.back) < 0:
                normal = -Gf.Vec3d(normal)
            across, along = SkinAxes(normal, up, view)
            length = math.hypot(x, y)
            x, y = x / length, y / length
            self.axis = across * x + along * y
            self.gradient = _SkinGradient(view.Step(point, across),
                                          view.Step(point, along),
                                          (x, y), GRAZING * facing)
        self.facing = facing
        self.seen = view.Step(point, self.axis)

    def Amount(self, dx, dy):
        """World units along the drag for a pointer motion in pixels."""
        return self.gradient[0] * dx + self.gradient[1] * dy

    def Slide(self, amount):
        """That amount as a share of the drag's whole travel."""
        return amount / (self.drag.travel * self.scale)

    def Angle(self, amount):
        """That amount as the degrees it turns the point about the pivot."""
        return math.degrees(amount / self.arm) if self.arm > 1e-6 else 0.0


def _SkinGradient(across, along, direction, floor):
    """The pixel motion that a unit of `direction` on the skin undoes.

    `across` and `along` are where the two skin axes go on screen, the
    columns of a 2x2 matrix from skin to pixels. Its inverse takes the
    pointer back to the skin. The inverse is taken one principal direction
    at a time, so the one the camera sees edge on is eased and the other is
    still exact.
    """
    a, b = across[0], along[0]
    c, d = across[1], along[1]
    # The eigenvectors of J^T J are the skin directions seen largest and
    # smallest.
    half = 0.5 * math.atan2(2.0 * (a * b + c * d),
                            (a * a + c * c) - (b * b + d * d))
    out = [0.0, 0.0]
    for angle in (half, half + 0.5 * math.pi):
        v = (math.cos(angle), math.sin(angle))
        image = (a * v[0] + b * v[1], c * v[0] + d * v[1])
        size = math.hypot(*image)
        if size < _EPSILON:
            continue
        gain = ((direction[0] * v[0] + direction[1] * v[1])
                * _Damped(size, floor) / size)
        out[0] += image[0] * gain
        out[1] += image[1] * gain
    return tuple(out)


def _AxisGradients(seen, floor):
    """For axes in space, given where each goes on screen, the motion along
    each that takes the skin after the pointer.

    One axis goes as far as the pointer went along it. Several share the
    pointer: the shortest motion that puts the skin under it, so three axes
    move in the plane of the screen and two that look skewed from this
    camera stay apart. The eigenvectors of J J^T are the screen directions
    the axes reach most and least; the one they hardly reach is eased.
    """
    xx = sum(x * x for x, _ in seen)
    yy = sum(y * y for _, y in seen)
    half = 0.5 * math.atan2(2.0 * sum(x * y for x, y in seen), xx - yy)
    out = [[0.0, 0.0] for _ in seen]
    for angle in (half, half + 0.5 * math.pi):
        u = (math.cos(angle), math.sin(angle))
        parts = [x * u[0] + y * u[1] for x, y in seen]
        size = math.sqrt(sum(part * part for part in parts))
        if size < _EPSILON:
            continue
        gain = _Damped(size, floor) / size
        for entry, part in zip(out, parts):
            entry[0] += u[0] * part * gain
            entry[1] += u[1] * part * gain
    return [tuple(entry) for entry in out]


def _ShareFrameAxes(tracks):
    """Let the frame-space drags of one press share the pointer.

    Two drags along one axis are one axis here, or each would go half way.
    """
    axes, members = [], []
    for track in tracks:
        if track.drag.space != "frame":
            continue
        for index, axis in enumerate(axes):
            along = Gf.Dot(axis.axis, track.axis)
            if abs(along) > 0.9999:
                members.append((track, index, math.copysign(1.0, along)))
                break
        else:
            members.append((track, len(axes), 1.0))
            axes.append(track)
    if len(axes) > 1:
        shared = _AxisGradients([t.seen for t in axes],
                                GRAZING * axes[0].facing)
        for track, index, sign in members:
            track.gradient = tuple(sign * g for g in shared[index])


def _Widest(drives):
    """The drive that takes a whole turn: the widest, the last of equals."""
    return max(range(len(drives)), key=lambda i: (abs(drives[i].width), i))


class _Mapping(object):
    """One drag's part of a gesture: its avars at the press, and its level.

    THE LEVEL is where the drag is in its own range, 0 to 1, worked out from
    its avars. An avar resting on one of its own limits says only that the
    level is at or past there, so it waits: a range of (-1, 1) on an avar
    that cannot go below 0 moves over the upper half of the drag and holds
    still over the lower. That is how one drag moves one avar one way and
    another the other way.
    """

    def __init__(self, drag, start):
        self.drag = drag
        self.callback = drag.callbacks["drag"]
        ops = self.callback.ops
        self.clamps = "clamp" in ops
        self.actual = [float(start[d.path]) for d in drag.drives]
        self.start = list(self.actual)
        count = len(drag.drives)
        self.weights = [1.0] * count
        if "ramp" in ops:
            power = self.callback.Setting("ramp", "power")
            self.weights = [((i + 1.0) / count) ** power
                            for i in range(count)]
        if ops[0] == "angleDelta":
            # Undivided, a turn is a different share of each avar's width.
            whole = drag.drives[_Widest(drag.drives)].width
            for i, drive in enumerate(drag.drives):
                if not drive.range and drive.width:
                    self.weights[i] *= whole / drive.width
        self.level = None
        if all(drive.width for drive in drag.drives):
            self.level = self._Level()

    def _Level(self):
        drives = self.drag.drives
        waiting = [self._Waits(i) if self.clamps else None
                   for i in range(len(drives))]
        rest = drives[_Widest(drives)]
        level = rest.Share(rest.rest)
        moved = size = 0.0
        for i, drive in enumerate(drives):
            if waiting[i] is None:
                weight = self.weights[i]
                moved += weight * (drive.Share(self.actual[i])
                                   - drive.Share(drive.rest))
                size += weight * weight
        if size > 0:
            level += moved / size
        else:
            for i, drive in enumerate(drives):
                edge = drive.Share(self.actual[i])
                level = (max(level, edge) if waiting[i] > 0
                         else min(level, edge))
        for i, drive in enumerate(drives):
            if waiting[i] is None:
                continue
            past = level - drive.Share(self.actual[i])
            if past * waiting[i] > 0:
                self.start[i] = drive.At(level)
        return level

    def _Waits(self, index):
        """+1 or -1 for an avar on a limit its range runs past, else None.

        The sign is which way the level goes to be past it.
        """
        drive = self.drag.drives[index]
        if not drive.limits:
            return None
        value = self.actual[index]
        slack = 1e-6 * max(abs(drive.width), 1e-6)
        rises = 1 if drive.width > 0 else -1
        low, high = min(drive.span), max(drive.span)
        if value <= drive.limits[0] + slack and low < drive.limits[0] - slack:
            return -rises
        if value >= drive.limits[1] - slack and high > drive.limits[1] + slack:
            return rises
        return None

    def Deltas(self, amount, track):
        """What each avar gains, from where it really is."""
        drives = self.drag.drives
        if self.callback.ops[0] == "slideDelta":
            travel = track.Slide(amount)
            changes = [travel * drive.width for drive in drives]
        elif self.callback.ops[0] == "angleDelta":
            degrees = track.Angle(amount)
            whole = drives[_Widest(drives)].width
            travel = degrees / whole if whole else 0.0
            changes = [degrees * drive.width / whole
                       if drive.range and whole else degrees
                       for drive in drives]
        else:
            # reset, on a drag: the values where the drag rests.
            return [drive.rest - value
                    for drive, value in zip(drives, self.actual)]
        changes = [c * w for c, w in zip(changes, self.weights)]
        if self.clamps and self.level is not None and travel:
            reached = min(max(self.level + travel, min(self.level, 0.0)),
                          max(self.level, 1.0))
            held = (reached - self.level) / travel
            changes = [c * held for c in changes]
        return [(start + change - actual) if abs(change) > 1e-12 else 0.0
                for start, change, actual in zip(self.start, changes,
                                                 self.actual)]

    def After(self, index, value):
        """The ops that map a value and not a change, in their order."""
        for op in self.callback.ops:
            if op == "snap":
                step = abs(self.callback.Setting("snap", "step"))
                if step > _EPSILON:
                    value = math.floor(value / step + 0.5) * step
            elif op == "clamp":
                value = self.drag.drives[index].Clamp(value)
        return value


class Gesture(object):
    """One press on a region, until its release.

    `start` maps each written avar path to its value at the press.
    """

    def __init__(self, tracks, start):
        self.tracks = [t for t in tracks if t.drag.answers_drag]
        _ShareFrameAxes(self.tracks)
        self.start = {Sdf.Path(str(k)): float(v) for k, v in start.items()}
        self._mappings = [_Mapping(t.drag, self.start) for t in self.tracks]
        self._moved = [0.0, 0.0]
        self._last = (0.0, 0.0)
        # An avar moved once is written until the release, or bringing the
        # pointer back would leave it at the last value that was not zero.
        self._touched = set()

    @property
    def drives(self):
        """Every avar the gesture can move, once, in order."""
        found = OrderedDict()
        for track in self.tracks:
            for drive in track.drag.drives:
                found.setdefault(drive.path, drive)
        return list(found.values())

    def MoveTo(self, dx, dy, fine=False):
        """The pointer is (dx, dy) pixels from the press.

        `fine` slows what is added from here on and leaves what is already
        there, so pressing the key mid-drag does not make the pose jump.
        """
        gain = FINE if fine else 1.0
        self._moved[0] += (dx - self._last[0]) * gain
        self._moved[1] += (dy - self._last[1]) * gain
        self._last = (dx, dy)
        return self.Values(*self._moved)

    def Values(self, dx, dy):
        """{avar path: value} for a pointer motion from the press."""
        totals = OrderedDict()
        for track, mapping in zip(self.tracks, self._mappings):
            deltas = mapping.Deltas(track.Amount(dx, dy), track)
            for index, delta in enumerate(deltas):
                path = track.drag.drives[index].path
                entry = totals.setdefault(path, [0.0, []])
                entry[0] += delta
                entry[1].append((mapping, index))
        values = OrderedDict()
        for path, (delta, parts) in totals.items():
            if not delta and path not in self._touched:
                continue
            self._touched.add(path)
            value = self.start[path]
            if delta:
                value += delta
                for mapping, index in parts:
                    value = mapping.After(index, value)
            values[path] = value
        return values

    def Ends(self):
        """[(track, forward, backward)]: what a short pull each way does.

        Each side is [(drive, +1 or -1)], the avars that would rise or fall
        from where they are now. An avar already at its end is left out, so
        a side with nothing in it is a pull that does nothing.
        """
        found = []
        for track, mapping in zip(self.tracks, self._mappings):
            sides = []
            for way in (1.0, -1.0):
                amount = way * self._Nudge(track, mapping)
                side = []
                for index, delta in enumerate(mapping.Deltas(amount, track)):
                    drive = track.drag.drives[index]
                    value = self.start[drive.path]
                    change = drive.Clamp(value + delta) - value \
                        if mapping.clamps else delta
                    if abs(change) > 1e-9:
                        side.append((drive, 1 if change > 0 else -1))
                sides.append(side)
            found.append((track, sides[0], sides[1]))
        return found

    @staticmethod
    def _Nudge(track, mapping):
        """World units for a pull short enough to read as a direction."""
        if track.drag.travel > 0:
            return 0.02 * track.drag.travel * track.scale
        return 0.02 * max((track.point - track.pivot).GetLength(), 1e-6)


def ClickValues(drags):
    """{avar path: value} for a click: each reset's avars at their rest."""
    values = OrderedDict()
    for drag in drags:
        callback = None if drag.problem else drag.callbacks.get("click")
        if callback is not None and callback.ops[0] == "reset":
            for drive in drag.drives:
                values[drive.path] = drive.rest
    return values


def MeshFrame(stage, mesh_path, time):
    """(local to world, uniform scale) of the touched mesh."""
    prim = stage.GetPrimAtPath(str(mesh_path))
    matrix = (UsdGeom.XformCache(time).GetLocalToWorldTransform(prim)
              if prim else Gf.Matrix4d(1.0))
    return matrix, abs(matrix.GetDeterminant3()) ** (1.0 / 3.0)


def FaceNormal(points, matrix):
    """A posed face's world normal, by Newell's sum over its corners."""
    corners = [matrix.Transform(Gf.Vec3d(*[float(v) for v in p]))
               for p in points]
    normal = Gf.Vec3d(0.0)
    for a, b in zip(corners, corners[1:] + corners[:1]):
        normal += Gf.Cross(a, b)
    if normal.GetLength() < 1e-12:
        return None
    return normal.GetNormalized()


def Report(drags):
    """One line for each thing wrong with a region's drags."""
    lines = []
    for drag in drags:
        if drag.problem:
            lines.append("%s cannot be dragged: %s" % (drag.path,
                                                       drag.problem))
        lines.extend("%s: %s" % (drag.path, note) for note in drag.notes)
    return lines
