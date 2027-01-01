#
# RigExec usdview animation layers: a rig's layer stack, with no Qt.
#
# A stack lives under the rig root, in a Scope named AnimLayers. Each of
# its children is a RigExecAnimLayer prim -- one layer, with its blend,
# influence, mute, solo, lock and color -- and each layer's children are
# RigExecFloatMathMover prims, one per control avar the layer animates:
#
#   def RigExecRoot "Rig"
#       def Scope "AnimLayers"
#           def RigExecAnimLayer "Fix"            <- top of the stack
#               def RigExecFloatMathMover "Controls_Arm__tx"
#                   rigExec:moves        -> /Rig/Controls/Arm.avars:tx
#                   inputs:value         the layer's curve for tx
#                   inputs:defaultWeight connected to Fix.rigExec:influence
#                   inputs:enabled       off while Fix is muted or silenced
#           def RigExecAnimLayer "Base"           <- bottom of the stack
#
# RigExec blends the layers itself, every frame. Math movers on one
# property form a stack whose base is the property's authored value and
# whose bottom sibling revises it first, so the layer listed last is the
# bottom of the stack. A replace layer's movers use the blend operation
# (the envelope mixes toward the layer's value); a combine layer's use
# add, or multiply on a scale avar. The envelope is the layer's
# influence, through a connection, so an influence keyed over time
# weights the layer frame by frame. Nothing is baked: the shot's own
# animation of an avar is the base every layer works over.
#
# This module authors that structure in the stage's edit target, keys
# layers so the blended result is what the artist set (animLayerMath
# solves it, and its rules are the movers' rules), and gives the usdview
# readers the blended value of a layered avar, since the stage itself
# only holds the base.
#
# Tested headlessly by tests/python/test_anim_layer_model.py, and against
# the evaluator by tests/python/test_anim_layer_engine.py.
#
import math
import re
import weakref

from pxr import Gf, Sdf, Tf, Ts, Usd

import animLayerMath as alm
import rigExecUndo

SCOPE_NAME = "AnimLayers"
LAYER_TYPE = "RigExecAnimLayer"
MOVER_TYPE = "RigExecFloatMathMover"
MOVER_API = "RigExecMoverAPI"
ROOT_TYPE = "RigExecRoot"
CONTROL_TYPE = "RigExecControl"
BASE_NAME = "Base"

# The scope's customData: which layer is active, and the "key the layer
# already animating a channel" choice. Tool state, not schema.
ACTIVE_KEY = "usdRigAnimLayers:active"
KEY_ANIMATING_KEY = "usdRigAnimLayers:keyAnimatingLayer"

BLEND = "rigExec:blend"
COLOR = "rigExec:color"
INFLUENCE = "rigExec:influence"
LOCK = "rigExec:lock"
MUTE = "rigExec:mute"
SOLO = "rigExec:solo"

OPERATION = "rigExec:operation"
MOVES = "rigExec:moves"
VALUE = "inputs:value"
WEIGHT = "inputs:defaultWeight"
ENABLED = "inputs:enabled"

# Layer colours a new layer cycles through, as "#rrggbb".
COLORS = ("#5b8def", "#e8a33d", "#58b368", "#d95f6a", "#9b6fd6",
          "#3fb6b2", "#c9c14a", "#e27fbf")

_SETTINGS = ("name", "color", "blend", "influence", "mute", "solo", "lock")
_SCALE_AVARS = frozenset(("avars:sx", "avars:sy", "avars:sz"))
_STEP_AVARS = frozenset(("avars:rotationOrder", "avars:unitScaleFactor"))
_SCALARS = frozenset(("double", "float"))
_COLOR = re.compile(r"^#[0-9a-fA-F]{6}$")


# Channels

def ChannelKind(name, typeName):
    """
    How a channel blends (an animLayerMath KIND_*), from its attribute
    name and Sdf.ValueTypeName. Scale avars multiply, every other scalar
    avar adds (Euler rotations included), and anything else is a step
    channel that a layer cannot take.
    """
    if typeName.isArray or str(typeName) not in _SCALARS or \
            name in _STEP_AVARS:
        return alm.KIND_STEP
    if name in _SCALE_AVARS:
        return alm.KIND_MULTIPLY
    return alm.KIND_ADD


def Operation(blend, kind):
    """The float math mover operation that blends a layer of `blend`
    over a channel of `kind`."""
    if blend == alm.BLEND_REPLACE:
        return "blend"
    return "multiply" if kind == alm.KIND_MULTIPLY else "add"


def RigRootOf(prim):
    """The RigExecRoot at or above `prim`, or None."""
    while prim and not prim.IsPseudoRoot():
        if prim.GetTypeName() == ROOT_TYPE:
            return prim
        prim = prim.GetParent()
    return None


def Layerable(attr):
    """
    Whether a layer can take `attr`: a varying, unconnected, scalar
    double or float avar of a control under a rig root. The movers a
    layer is made of revise exactly such a property.
    """
    if not attr or not attr.GetName().startswith("avars:"):
        return False
    if attr.GetVariability() == Sdf.VariabilityUniform:
        return False
    if ChannelKind(attr.GetName(), attr.GetTypeName()) == alm.KIND_STEP:
        return False
    if attr.HasAuthoredConnections():
        return False
    prim = attr.GetPrim()
    return prim.GetTypeName() == CONTROL_TYPE and RigRootOf(prim) is not None


def _Float(value):
    return None if value is None else float(value)


def _Hex(color):
    return "#%02x%02x%02x" % tuple(
        max(0, min(255, int(round(float(c) * 255.0)))) for c in color)


def _Color(text):
    return Gf.Vec3f(*(int(text[i:i + 2], 16) / 255.0 for i in (1, 3, 5)))


def _Times(attr):
    """The times `attr` is keyed at: its knots, or its time samples."""
    if not attr:
        return []
    try:
        if attr.HasSpline():
            return sorted(knot.GetTime()
                          for knot in attr.GetSpline().GetKnots().values())
    except AttributeError:          # a USD without splines
        pass
    return list(attr.GetTimeSamples())


def _Animated(attr):
    return bool(_Times(attr))


def _Key(attr, time, value):
    """Key `value` on `attr` at `time` the way every usdRig editor keys:
    a spline knot, or a time sample on a sampled channel."""
    import gizmoTargets
    for write in gizmoTargets.AnimatedWrites(
            attr, value, Usd.TimeCode(time), adopt=False, route=False):
        write()


def _TimeCode(time):
    """`time` (None, a number or a Usd.TimeCode) as a Usd.TimeCode."""
    if time is None:
        return Usd.TimeCode.Default()
    if isinstance(time, Usd.TimeCode):
        return time
    return Usd.TimeCode(float(time))


def _Reset(attr):
    """`attr` with every opinion the edit target holds on it removed --
    default, samples and spline -- authored again empty; returns it."""
    prim = attr.GetPrim()
    name, typeName = attr.GetName(), attr.GetTypeName()
    variability = attr.GetVariability()
    connections = attr.GetConnections() if attr.HasAuthoredConnections() \
        else []
    prim.RemoveProperty(name)
    fresh = prim.CreateAttribute(name, typeName, False, variability)
    if connections:
        fresh.SetConnections(connections)
    return fresh


def _Enabled(mover, time):
    """Whether RigExec runs `mover` at `time` (inputs:enabled)."""
    attr = mover.GetAttribute(ENABLED)
    value = attr.Get(time) if attr else None
    return value is None or bool(value)


def _Weight(value):
    """A mover envelope as the evaluator takes it: one outside [0, 1], or
    not finite, passes the incoming value through (None here)."""
    if value is None:
        return 1.0
    value = float(value)
    if not math.isfinite(value) or value < 0.0 or value > 1.0:
        return None
    return value


def MoverName(rigRoot, attrPath):
    """The name a layer gives the mover for `attrPath`: the control's path
    under the rig root and the avar, as one identifier."""
    attrPath = Sdf.Path(attrPath)
    rel = attrPath.GetPrimPath().MakeRelativePath(rigRoot.GetPath())
    avar = attrPath.name.split(":", 1)[-1]
    return Tf.MakeValidIdentifier(
        "%s__%s" % (str(rel).replace("/", "_"), avar))


# The stack

class AnimLayer(object):
    """One layer of a stack: a RigExecAnimLayer prim, read once."""

    def __init__(self, prim):
        self.prim = prim
        self.key = prim.GetName()
        self.name = prim.GetDisplayName() or self.key
        color = prim.GetAttribute(COLOR).Get()
        self.color = _Hex(color) if color is not None else COLORS[0]
        self.blend = prim.GetAttribute(BLEND).Get() or alm.BLEND_COMBINE
        self.mute = bool(prim.GetAttribute(MUTE).Get())
        self.solo = bool(prim.GetAttribute(SOLO).Get())
        self.lock = bool(prim.GetAttribute(LOCK).Get())

    @property
    def path(self):
        return self.prim.GetPath()

    def InfluenceAttr(self):
        return self.prim.GetAttribute(INFLUENCE)

    def Influence(self, time=None):
        """The layer's influence at `time` (default: its default value)."""
        attr = self.InfluenceAttr()
        value = attr.Get(_TimeCode(time)) if attr else None
        return 1.0 if value is None else float(value)

    @property
    def influence(self):
        return self.Influence()

    def InfluenceAnimated(self):
        return _Animated(self.InfluenceAttr())

    def Movers(self):
        """{avar path: mover prim} for every channel the layer animates."""
        movers = {}
        for child in self.prim.GetChildren():
            if child.GetTypeName() != MOVER_TYPE:
                continue
            rel = child.GetRelationship(MOVES)
            targets = rel.GetTargets() if rel else []
            if len(targets) == 1:
                movers[targets[0]] = child
        return movers

    def __repr__(self):
        return "AnimLayer(%r)" % self.key


def RigRoots(stage):
    """Every rig root on the stage, in traversal order."""
    return [prim for prim in stage.Traverse()
            if prim.GetTypeName() == ROOT_TYPE]


def Find(stage, path=None):
    """
    The stack of the rig that holds `path`, or, with no path, of the
    first rig on the stage that has one. None when there is none.
    """
    if stage is None:
        return None
    if path is not None:
        root = RigRootOf(stage.GetPrimAtPath(Sdf.Path(path).GetPrimPath()))
        if root is None or not root.GetChild(SCOPE_NAME):
            return None
        return AnimLayerStack(stage, root.GetPath())
    for root in RigRoots(stage):
        if root.GetChild(SCOPE_NAME):
            return AnimLayerStack(stage, root.GetPath())
    return None


def Create(stage, rigPath):
    """
    Give the rig at `rigPath` a layer stack, authored in the edit target,
    and return it: one replace layer, "Base", which is active.
    """
    root = stage.GetPrimAtPath(rigPath)
    if not root or root.GetTypeName() != ROOT_TYPE:
        raise ValueError("%s is not a rig root" % rigPath)
    existing = Find(stage, rigPath)
    if existing is not None and existing.Layers():
        return existing
    stage.DefinePrim(root.GetPath().AppendChild(SCOPE_NAME), "Scope")
    stack = AnimLayerStack(stage, root.GetPath())
    stack.AddLayer(BASE_NAME)
    return stack


class AnimLayerStack(object):

    def __init__(self, stage, rigPath):
        self.stage = stage
        self.rigPath = Sdf.Path(rigPath)
        self.scopePath = self.rigPath.AppendChild(SCOPE_NAME)

    def Scope(self):
        return self.stage.GetPrimAtPath(self.scopePath)

    def RigRoot(self):
        return self.stage.GetPrimAtPath(self.rigPath)

    # -- layers --------------------------------------------------------

    def Layers(self):
        """The stack's layers, bottom first."""
        scope = self.Scope()
        if not scope:
            return []
        return [AnimLayer(child) for child in reversed(scope.GetChildren())
                if child.GetTypeName() == LAYER_TYPE]

    def Layer(self, key):
        for layer in self.Layers():
            if layer.key == key:
                return layer
        raise KeyError(key)

    def ActiveKey(self):
        layers = self.Layers()
        if not layers:
            return ""
        active = self.Scope().GetCustomDataByKey(ACTIVE_KEY)
        if any(l.key == active for l in layers):
            return active
        return layers[-1].key

    def ActiveIndex(self):
        active = self.ActiveKey()
        for i, layer in enumerate(self.Layers()):
            if layer.key == active:
                return i
        return None

    def SetActive(self, key):
        self.Layer(key)
        self.Scope().SetCustomDataByKey(ACTIVE_KEY, key)

    def KeyAnimatingLayer(self):
        return bool(self.Scope().GetCustomDataByKey(KEY_ANIMATING_KEY))

    def SetKeyAnimatingLayer(self, on):
        self.Scope().SetCustomDataByKey(KEY_ANIMATING_KEY, bool(on))

    def _Order(self):
        """Layer keys, top first."""
        return [l.key for l in reversed(self.Layers())]

    def _SetOrder(self, keys):
        """Author the layer order, top first, as the scope's child order."""
        scope = self.Scope()
        others = [c.GetName() for c in scope.GetChildren()
                  if c.GetName() not in keys]
        scope.SetChildrenReorder(list(keys) + others)

    def _NewKey(self, name):
        base = Tf.MakeValidIdentifier(name or "Layer") or "Layer"
        scope = self.Scope()
        key, n = base, 2
        while scope.GetChild(key) or \
                self.stage.GetPrimAtPath(self.scopePath.AppendChild(key)):
            key = "%s%d" % (base, n)
            n += 1
        return key

    # -- structure -----------------------------------------------------

    def AddLayer(self, name=None, above=None, settings=None):
        """
        A new empty layer, above `above` (a key) or on top, made active.
        The first layer replaces, later ones combine. Returns its key.
        """
        order = self._Order()
        name = name or "Layer %d" % (len(order) + 1)
        entry = dict(name=name, color=COLORS[len(order) % len(COLORS)],
                     blend=alm.BLEND_REPLACE if not order
                     else alm.BLEND_COMBINE,
                     influence=1.0, mute=False, solo=False, lock=False)
        entry.update(settings or {})
        key = self._NewKey(name)
        prim = self.stage.DefinePrim(self.scopePath.AppendChild(key),
                                     LAYER_TYPE)
        prim.CreateAttribute(BLEND, Sdf.ValueTypeNames.Token, False,
                             Sdf.VariabilityUniform)
        prim.CreateAttribute(COLOR, Sdf.ValueTypeNames.Color3f, False,
                             Sdf.VariabilityUniform)
        prim.CreateAttribute(INFLUENCE, Sdf.ValueTypeNames.Float, False)
        for flag in (MUTE, SOLO, LOCK):
            prim.CreateAttribute(flag, Sdf.ValueTypeNames.Bool, False,
                                 Sdf.VariabilityUniform)
        self._WriteSettings(prim, entry)
        at = order.index(above) if above in order else 0
        order.insert(at, key)
        self._SetOrder(order)
        self.SetActive(key)
        self._Refresh()
        return key

    def _WriteSettings(self, prim, settings):
        if "name" in settings:
            prim.SetDisplayName(str(settings["name"]))
        if "color" in settings:
            prim.GetAttribute(COLOR).Set(_Color(settings["color"]))
        if "blend" in settings:
            prim.GetAttribute(BLEND).Set(settings["blend"])
        if "influence" in settings:
            prim.GetAttribute(INFLUENCE).Set(float(settings["influence"]))
        for name, attr in (("mute", MUTE), ("solo", SOLO), ("lock", LOCK)):
            if name in settings:
                prim.GetAttribute(attr).Set(bool(settings[name]))

    def DuplicateLayer(self, key):
        """A copy of layer `key` directly above it, made active."""
        source = self.Layer(key)
        settings = {name: getattr(source, name) for name in _SETTINGS
                    if name != "influence"}
        settings["name"] = "%s copy" % source.name
        settings["solo"] = False
        copy = self.AddLayer(settings["name"], above=key, settings=settings)
        target = self.Layer(copy)
        _CopyValue(source.InfluenceAttr(), target.InfluenceAttr())
        for path, mover in sorted(source.Movers().items()):
            made = self._EnsureMover(target, path)
            _CopyValue(mover.GetAttribute(VALUE), made.GetAttribute(VALUE))
        self._Refresh()
        return copy

    def RemoveLayer(self, key):
        """Drop layer `key` from the stack. The last layer stays."""
        layers = self.Layers()
        self.Layer(key)
        if len(layers) == 1:
            raise ValueError("the stack keeps at least one layer")
        wasActive = self.ActiveKey() == key
        order = [k for k in self._Order() if k != key]
        path = self.scopePath.AppendChild(key)
        self.stage.RemovePrim(path)
        prim = self.stage.GetPrimAtPath(path)
        if prim:
            # Defined in a weaker layer too: deactivating is how the edit
            # target says it is gone.
            prim.SetActive(False)
        if wasActive:
            self.SetActive(order[0])
        self._Refresh()

    def MoveLayer(self, key, delta):
        """Move layer `key` up (+) or down (-) the stack."""
        order = self._Order()
        i = order.index(key)
        j = max(0, min(len(order) - 1, i - delta))
        if i == j:
            return
        order.insert(j, order.pop(i))
        self._SetOrder(order)

    def SetLayerSettings(self, key, **settings):
        """Change a layer's name, color, blend, influence (its default),
        mute, solo or lock."""
        unknown = set(settings) - set(_SETTINGS)
        if unknown:
            raise ValueError("unknown layer settings: %s"
                             % ", ".join(sorted(unknown)))
        if "blend" in settings and settings["blend"] not in alm.BLEND_MODES:
            raise ValueError("blend must be one of %s"
                             % ", ".join(alm.BLEND_MODES))
        if "color" in settings and not _COLOR.match(settings["color"]):
            raise ValueError("color must be #rrggbb")
        if "influence" in settings:
            settings["influence"] = max(
                0.0, min(1.0, float(settings["influence"])))
        layer = self.Layer(key)
        self._WriteSettings(layer.prim, settings)
        if set(settings) & {"blend", "mute", "solo"}:
            self._Refresh()

    def SetInfluence(self, key, value, time=None):
        """
        Set layer `key`'s influence. With no `time`, its default value,
        refused when the influence is keyed (the keys would hide it).
        With a `time`, a key there: the influence is then animated.
        """
        layer = self.Layer(key)
        value = max(0.0, min(1.0, float(value)))
        if time is None or (hasattr(time, "IsDefault") and time.IsDefault()):
            if layer.InfluenceAnimated():
                raise ValueError("layer %r's influence is keyed; key it at "
                                 "a frame" % layer.name)
            layer.InfluenceAttr().Set(value)
            return
        t = time.GetValue() if hasattr(time, "GetValue") else float(time)
        _Key(layer.InfluenceAttr(), t, value)

    def ClearInfluenceKeys(self, key, time=None):
        """Drop layer `key`'s influence keys; its default becomes the value
        the keys gave at `time` (default: the default it had)."""
        attr = self.Layer(key).InfluenceAttr()
        value = attr.Get(_TimeCode(time))
        _Reset(attr).Set(1.0 if value is None else float(value))

    # -- movers --------------------------------------------------------

    def MoverPath(self, layer, attrPath):
        """The mover layer `layer` has, or would make, for `attrPath`."""
        attrPath = Sdf.Path(attrPath)
        mover = layer.Movers().get(attrPath)
        if mover is not None:
            return mover.GetPath()
        base = MoverName(self.RigRoot(), attrPath)
        name, n = base, 2
        while layer.prim.GetChild(name):
            name = "%s_%d" % (base, n)
            n += 1
        return layer.path.AppendChild(name)

    def _MoverWrite(self, layer, attrPath, audible, spline):
        """
        A callable that authors a new mover for `attrPath` on `layer` in
        the edit target, its value `spline`, with Sdf calls alone: it may
        run inside an Sdf.ChangeBlock, where the stage does not recompose.
        Everything it needs is read now.
        """
        attrPath = Sdf.Path(attrPath)
        avar = self.stage.GetAttributeAtPath(attrPath)
        kind = ChannelKind(attrPath.name, avar.GetTypeName()) if avar \
            else alm.KIND_ADD
        if audible is None:
            layers = self.Layers()
            audible = alm.Audible(layers)[
                [l.key for l in layers].index(layer.key)]
        target = self.stage.GetEditTarget()
        sdfLayer = target.GetLayer()
        specPath = target.MapToSpecPath(self.MoverPath(layer, attrPath))
        influence = target.MapToSpecPath(
            layer.path.AppendProperty(INFLUENCE))
        moves = target.MapToSpecPath(attrPath)
        operation = Operation(layer.blend, kind)

        def write():
            prim = Sdf.CreatePrimInLayer(sdfLayer, specPath)
            prim.specifier = Sdf.SpecifierDef
            prim.typeName = MOVER_TYPE
            prim.SetInfo("apiSchemas",
                         Sdf.TokenListOp.Create(prependedItems=[MOVER_API]))
            op = Sdf.AttributeSpec(prim, OPERATION, Sdf.ValueTypeNames.Token,
                                   Sdf.VariabilityUniform)
            op.default = operation
            value = Sdf.AttributeSpec(prim, VALUE, Sdf.ValueTypeNames.Float)
            if spline is not None:
                value.SetSpline(spline)
            weight = Sdf.AttributeSpec(prim, WEIGHT, Sdf.ValueTypeNames.Float)
            weight.connectionPathList.explicitItems = [influence]
            enabled = Sdf.AttributeSpec(prim, ENABLED,
                                        Sdf.ValueTypeNames.Bool)
            enabled.default = bool(audible)
            rel = Sdf.RelationshipSpec(prim, MOVES, False)
            rel.targetPathList.explicitItems = [moves]
        return write

    def _EnsureMover(self, layer, attrPath, audible=None):
        """Layer `layer`'s mover for `attrPath`, made empty if missing."""
        attrPath = Sdf.Path(attrPath)
        mover = layer.Movers().get(attrPath)
        if mover is not None:
            return mover
        path = self.MoverPath(layer, attrPath)
        self._MoverWrite(layer, attrPath, audible, None)()
        return self.stage.GetPrimAtPath(path)

    def _Refresh(self):
        """Re-author what each mover derives from its layer: its operation
        (from the blend) and whether it is enabled (from mute and solo)."""
        layers = self.Layers()
        for layer, on in zip(layers, alm.Audible(layers)):
            for path, mover in layer.Movers().items():
                avar = self.stage.GetAttributeAtPath(path)
                kind = ChannelKind(path.name, avar.GetTypeName()) \
                    if avar else alm.KIND_ADD
                op = Operation(layer.blend, kind)
                if mover.GetAttribute(OPERATION).Get() != op:
                    mover.GetAttribute(OPERATION).Set(op)
                if mover.GetAttribute(ENABLED).Get() != bool(on):
                    mover.GetAttribute(ENABLED).Set(bool(on))

    # -- evaluation ----------------------------------------------------

    def Channels(self):
        """Every avar path a layer animates, sorted."""
        paths = set()
        for layer in self.Layers():
            paths.update(layer.Movers())
        return sorted(paths)

    def _Contributions(self, layers, audible, path, time, skip=None):
        contributions = []
        for i, layer in enumerate(layers):
            mover = layer.Movers().get(path) \
                if audible[i] and i != skip else None
            if mover is not None and not _Enabled(mover, time):
                # A mover switched off on its own, as RigExec skips it.
                mover = None
            value = _Float(mover.GetAttribute(VALUE).Get(time)) \
                if mover is not None else None
            weight = _Weight(layer.Influence(time))
            if weight is None:
                value = None
            contributions.append(alm.Contribution(
                value, layer.blend, 0.0 if weight is None else weight))
        return contributions

    def Base(self, path, time):
        """The avar's own value at `time`: what the stack blends over."""
        path = Sdf.Path(path)
        attr = self.stage.GetAttributeAtPath(path)
        value = attr.Get(time) if attr else None
        if value is None:
            value = 1.0 if path.name in _SCALE_AVARS else 0.0
        return float(value)

    def Evaluate(self, path, time, base=None):
        """The blended value of the avar at `path` at `time`, as RigExec
        computes it; `base` stands in for the avar's own value."""
        path = Sdf.Path(path)
        attr = self.stage.GetAttributeAtPath(path)
        if not attr:
            return None
        time = Usd.TimeCode(time)
        if base is None:
            base = self.Base(path, time)
        kind = ChannelKind(path.name, attr.GetTypeName())
        if kind == alm.KIND_STEP:
            return float(base)
        layers = self.Layers()
        contributions = self._Contributions(layers, alm.Audible(layers),
                                            path, time)
        return float(alm.Evaluate(kind, float(base), contributions))

    def Frames(self, paths, layers=None):
        """Every whole frame of the stage's range, plus every time an avar
        in `paths`, a mover for one, or an influence of `layers` (default:
        all) is keyed at."""
        layers = self.Layers() if layers is None else layers
        frames = set()
        for path in paths:
            frames.update(_Times(self.stage.GetAttributeAtPath(path)))
        for layer in layers:
            frames.update(_Times(layer.InfluenceAttr()))
            movers = layer.Movers()
            for path in paths:
                mover = movers.get(path)
                if mover is not None:
                    frames.update(_Times(mover.GetAttribute(VALUE)))
        if self.stage.HasAuthoredTimeCodeRange():
            lo = self.stage.GetStartTimeCode()
            hi = self.stage.GetEndTimeCode()
            frames.update(range(int(math.floor(lo)), int(math.ceil(hi)) + 1))
        return sorted(float(t) for t in frames)

    # -- keying --------------------------------------------------------

    def Key(self, attr, value, time):
        """
        Key `value` on avar `attr` at `time` (a Usd.TimeCode or a number)
        so that the blended result is `value`, and return the key of the
        layer that took it. See PlanKey.
        """
        key, writes = self.PlanKey(attr, value, time)
        for write in writes:
            write()
        return key

    def PlanKey(self, attr, value, time):
        """
        (layer key, writes) for keying `value` on avar `attr` at `time`:
        every read done now, the writes returned as callables that are
        safe inside an Sdf.ChangeBlock, as gizmoTargets.AnimatedWrites
        returns them.

        The layer is chosen by animLayerMath.ChooseKeyLayer, and the value
        stored on it is solved so that, with the layers above and below,
        the stack blends to what the artist set. A replace layer's first
        key on a channel first takes in what the channel shows at every
        time it is keyed below the layer, so one key does not flatten
        the curve. Raises animLayerMath.LayerLocked or KeyBlocked when the
        key cannot be made.
        """
        index, own, layers, audible, kind, keys = self._PlanKeys(
            attr, value, time)
        path = attr.GetPath()

        import graphModel
        mover = own.Movers().get(path)
        if mover is None:
            spline = Ts.Spline("float")
            for at, v in keys:
                graphModel.AuthorKnot(spline, at, v)
            return own.key, [self._MoverWrite(own, path, audible[index],
                                              spline)]
        valueAttr = mover.GetAttribute(VALUE)
        if valueAttr.GetNumTimeSamples() and not valueAttr.HasSpline():
            return own.key, [
                (lambda at=at, v=v: valueAttr.Set(v, Usd.TimeCode(at)))
                for at, v in keys]
        spline = graphModel.SplineFor(valueAttr)
        for at, v in keys:
            graphModel.AuthorKnot(spline, at, v)
        return own.key, [lambda: valueAttr.SetSpline(spline)]

    def _PlanKeys(self, attr, value, time):
        t = time.GetValue() if hasattr(time, "GetValue") else float(time)
        path = attr.GetPath()
        if not Layerable(attr):
            raise alm.KeyBlocked("%s cannot be layered" % path)
        kind = ChannelKind(path.name, attr.GetTypeName())
        layers = self.Layers()
        if not layers:
            raise alm.KeyBlocked("the rig has no animation layers")
        animating = [i for i, l in enumerate(layers) if path in l.Movers()]
        index = alm.ChooseKeyLayer(layers, self.ActiveIndex(), animating,
                                   self.KeyAnimatingLayer())
        audible = alm.Audible(layers)
        own = layers[index]
        if not audible[index]:
            raise alm.KeyBlocked("layer %r is muted, or silenced by a solo"
                                 % own.name)
        weight = _Weight(own.Influence(t))
        if not weight:
            raise alm.KeyBlocked("layer %r has no influence at frame %g"
                                 % (own.name, t))
        keys = []
        if index not in animating and own.blend == alm.BLEND_REPLACE:
            keys = self._Adoption(attr, layers, index, t)
        when = Usd.TimeCode(t)
        contributions = self._Contributions(layers, audible, path, when,
                                            skip=index)
        keys.append((t, float(alm.SolveKey(
            kind, float(value), self.Base(path, when), contributions, index,
            own.blend, weight))))
        return index, own, layers, audible, kind, keys

    def PredictKey(self, attr, value, time, times):
        """
        The blended value of avar `attr` at each of `times` once `value`
        is keyed at `time` the way PlanKey keys it, with nothing
        authored; None when the key cannot be made or told.
        """
        try:
            index, own, layers, audible, kind, keys = self._PlanKeys(
                attr, value, time)
        except (alm.KeyBlocked, alm.LayerLocked):
            return None
        import graphModel
        path = attr.GetPath()
        mover = own.Movers().get(path)
        if mover is None:
            spline = Ts.Spline("float")
        else:
            valueAttr = mover.GetAttribute(VALUE)
            if valueAttr.GetNumTimeSamples() and not valueAttr.HasSpline():
                return None
            spline = graphModel.SplineFor(valueAttr)
        for at, v in keys:
            graphModel.AuthorKnot(spline, at, v)
        enabled = mover is None
        results = []
        for t in times:
            when = Usd.TimeCode(float(t))
            base = self.Base(path, when)
            if kind == alm.KIND_STEP:
                results.append(float(base))
                continue
            contributions = self._Contributions(layers, audible, path, when)
            weight = _Weight(own.Influence(when))
            planned = None
            if weight is not None and (enabled or _Enabled(mover, when)):
                planned = float(spline.Eval(float(t)))
            contributions[index] = alm.Contribution(
                planned, own.blend, 0.0 if weight is None else weight)
            results.append(float(alm.Evaluate(kind, float(base),
                                              contributions)))
        return results

    def _Adoption(self, attr, layers, index, t):
        """
        (time, value) keys that make a new replace mover on layer `index`
        reproduce what the channel shows now, at every time it is keyed
        below the layer (on the avar itself or on a lower layer), except
        `t`, which the new key takes.
        """
        path = attr.GetPath()
        kind = ChannelKind(path.name, attr.GetTypeName())
        times = set(_Times(attr))
        for layer in layers[:index]:
            mover = layer.Movers().get(path)
            if mover is not None:
                times.update(_Times(mover.GetAttribute(VALUE)))
        own = layers[index]
        audible = alm.Audible(layers)
        keys = []
        for at in sorted(times):
            if at == t:
                continue
            when = Usd.TimeCode(at)
            weight = _Weight(own.Influence(at))
            if not weight:
                continue
            base = self.Base(path, when)
            contributions = self._Contributions(layers, audible, path,
                                                when, skip=index)
            shown = alm.Evaluate(kind, base, contributions)
            try:
                keys.append((at, float(alm.SolveKey(
                    kind, shown, base, contributions, index, own.blend,
                    weight))))
            except alm.KeyBlocked:
                continue
        return keys

    # -- merging -------------------------------------------------------

    def MergeDown(self, key):
        """
        Bake layer `key` into the layer below it: per frame, what the two
        layers blend to (with everything under them) becomes the lower
        layer's value, the lower layer becomes a full-influence replace
        layer, and `key` leaves the stack. Returns the lower layer's key.
        """
        layers = self.Layers()
        index = [l.key for l in layers].index(key)
        if index == 0:
            raise ValueError("the bottom layer has nothing to merge into")
        upper, lower = layers[index], layers[index - 1]
        if upper.mute or lower.mute:
            raise ValueError("unmute both layers before merging them")
        if lower.lock:
            raise alm.LayerLocked("layer %r is locked" % lower.name)
        below = layers[:index + 1]
        live = [not l.mute for l in below]
        paths = sorted(set(upper.Movers()) | set(lower.Movers()))
        baked = {}
        for path in paths:
            attr = self.stage.GetAttributeAtPath(path)
            if not attr:
                continue
            kind = ChannelKind(path.name, attr.GetTypeName())
            samples = []
            for t in self.Frames([path], [upper, lower]):
                when = Usd.TimeCode(t)
                contributions = self._Contributions(below, live, path, when)
                samples.append((t, float(alm.Evaluate(
                    kind, self.Base(path, when), contributions))))
            baked[path] = samples
        self._WriteSettings(lower.prim, dict(blend=alm.BLEND_REPLACE))
        _Reset(lower.InfluenceAttr()).Set(1.0)
        lower = self.Layer(lower.key)
        for path, samples in baked.items():
            valueAttr = _Reset(
                self._EnsureMover(lower, path).GetAttribute(VALUE))
            for t, value in samples:
                valueAttr.Set(value, Usd.TimeCode(t))
        self.RemoveLayer(upper.key)
        self.SetActive(lower.key)
        self._Refresh()
        return lower.key

    # -- saving --------------------------------------------------------

    def SpecPath(self):
        """Where the edit target keeps the stack's scope."""
        return self.stage.GetEditTarget().MapToSpecPath(self.scopePath)

    def Export(self, filePath):
        """
        Write the stack, as the edit target holds it, to `filePath`: the
        AnimLayers scope under overs of the rig's ancestors. Sublayer the
        file into a shot to bring the stack back. Returns the path.
        """
        layer = self.stage.GetEditTarget().GetLayer()
        specPath = self.SpecPath()
        if layer.GetPrimAtPath(specPath) is None:
            raise ValueError("the edit target holds no animation layers")
        out = Sdf.Layer.CreateAnonymous("animLayers.usda")
        Sdf.CreatePrimInLayer(out, specPath.GetParentPath())
        Sdf.CopySpec(layer, specPath, out, specPath)
        out.Export(filePath)
        return filePath


def _CopyValue(source, target):
    """Copy `source`'s default, spline and samples onto `target`."""
    if not source or not target:
        return
    target = _Reset(target)
    value = source.Get(Usd.TimeCode.Default())
    if value is not None:
        target.Set(value)
    try:
        if source.HasSpline():
            target.SetSpline(source.GetSpline())
            return
    except AttributeError:
        pass
    for t in source.GetTimeSamples():
        target.Set(source.Get(t), t)


class Recording(object):
    """
    `with Recording(stack, undoStack, "Label"):` around a stack edit.
    Pushes one undoable edit on exit -- the edit target's whole AnimLayers
    scope, before and after; an exception puts it back. `stage` and
    `rigPath` stand in for a stack that does not exist yet (Create).
    """

    def __init__(self, stack, undoStack, label, stage=None, rigPath=None):
        if stack is not None:
            stage, rigPath = stack.stage, stack.rigPath
        self._stage = stage
        self._path = Sdf.Path(rigPath).AppendChild(SCOPE_NAME)
        self._undo = undoStack
        self._label = label
        # Whether the edit changed the scope; set on a clean exit.
        self.changed = False

    def __enter__(self):
        target = self._stage.GetEditTarget()
        self._layer = target.GetLayer()
        self._specPath = target.MapToSpecPath(self._path)
        self._before = rigExecUndo.SpecSnapshot.Capture(self._layer,
                                                        self._specPath)
        return self

    def __exit__(self, excType, exc, tb):
        if excType is not None:
            self._before.Restore()
            return False
        after = rigExecUndo.SpecSnapshot.Capture(self._layer, self._specPath)
        self.changed = after != self._before
        if self.changed and self._undo is not None:
            self._undo.Push(rigExecUndo.Edit(self._label, [
                rigExecUndo.EditEntry(self._layer, self._specPath,
                                      self._before, after)]))
        return False


# Routing keys from the other editors

def RoutedWrites(attr, value, time):
    """
    The writes that key avar `attr` through its rig's layer stack, as
    (writes, warning), or None when the key is not one a stack takes (no
    stack on the rig, a default, or an attribute no layer can hold) and
    the caller should author as it always has.

    `warning` is a callable read after the writes: None, or why the key
    could not be made (a locked or muted layer, a replace layer above).
    """
    if time is None or (hasattr(time, "IsDefault") and time.IsDefault()):
        return None
    if not Layerable(attr):
        return None
    stack = Find(attr.GetStage(), attr.GetPath())
    if stack is None or not stack.Layers():
        return None
    try:
        _, writes = stack.PlanKey(attr, value, time)
    except (alm.KeyBlocked, alm.LayerLocked) as error:
        message = "%s: not keyed on an animation layer: %s" % (
            attr.GetPath(), error)
        return [], lambda: message
    return writes, lambda: None


def _TrackedSpecs(stage, paths):
    """
    rigExecUndo tracker: every mover a routed key on `paths` may make or
    write, one per layer, as a whole prim spec in the edit target, so an
    undo also removes a mover the key made.
    """
    target = stage.GetEditTarget()
    layer = target.GetLayer()
    tracked = []
    for path in paths:
        path = Sdf.Path(path)
        if not path.IsPropertyPath():
            continue
        attr = stage.GetAttributeAtPath(path)
        if not Layerable(attr):
            continue
        stack = Find(stage, path)
        if stack is None:
            continue
        for animLayer in stack.Layers():
            tracked.append((layer, target.MapToSpecPath(
                stack.MoverPath(animLayer, path)),
                rigExecUndo.SpecSnapshot))
    return tracked


rigExecUndo.AddSpecTracker(_TrackedSpecs)


# What the usdview readers show

# Stage key -> (weakref to the stage, {avar path: rig root path}) for every
# avar a layer animates. The gizmo and the Avar Editor ask for every avar
# they draw, so the stage is walked once and the answer kept until the
# structure changes. An anonymous layer's identifier is its address, which
# a later stage's layer can be given again, so an entry answers only for
# the stage it was built from.
_INDEX = {}
_LISTENER = []


def _StageKey(stage):
    return (stage.GetRootLayer().identifier,
            stage.GetSessionLayer().identifier if stage.GetSessionLayer()
            else "")


def _OnObjectsChanged(notice, stage):
    # A stage that only C++ holds, such as an evaluator's own, has no name
    # here: it is None.
    if not _INDEX or stage is None:
        return
    if notice.GetResyncedPaths() or any(
            path.name in (MOVES, "active")
            for path in notice.GetChangedInfoOnlyPaths()):
        _INDEX.pop(_StageKey(stage), None)


def _Index(stage):
    if not _LISTENER:
        _LISTENER.append(Tf.Notice.RegisterGlobally(
            Usd.Notice.ObjectsChanged, _OnObjectsChanged))
    key = _StageKey(stage)
    hit = _INDEX.get(key)
    if hit is not None and hit[0]() is stage:
        return hit[1]
    index = {}
    for root in RigRoots(stage):
        if not root.GetChild(SCOPE_NAME):
            continue
        for layer in AnimLayerStack(stage, root.GetPath()).Layers():
            for path in layer.Movers():
                index[path] = root.GetPath()
    _INDEX[key] = (weakref.ref(stage), index)
    return index


def _LayeredStack(attr):
    """The stack whose layers animate avar `attr`, or None."""
    if not attr or not attr.GetName().startswith("avars:"):
        return None
    stage = attr.GetStage()
    rigPath = _Index(stage).get(attr.GetPath())
    if rigPath is None or not Layerable(attr):
        return None
    return AnimLayerStack(stage, rigPath)


def LayerStackFor(attr):
    return _LayeredStack(attr)


def LayeredValue(attr, time):
    """
    The blended value of avar `attr` at `time` when a layer animates it,
    else None. The stage holds the avar's own value, which is the base the
    layers blend over; the viewport shows what RigExec computes, so the
    gizmo and the Avar Editor read this.
    """
    if time is None or (hasattr(time, "IsDefault") and time.IsDefault()):
        return None
    stack = _LayeredStack(attr)
    if stack is None:
        return None
    return stack.Evaluate(attr.GetPath(), time)


def PreviewOverrides(pending, stage):
    """
    Extra preview values for a drag: {mover inputs:defaultWeight path: 0}
    for every layer mover on a dragged avar. A drag previews the value it
    is setting as the avar's own value; with the movers on that avar held
    at zero weight the viewport shows exactly that value, which is what
    the release keys the layers to produce.
    """
    extra = {}
    if stage is None:
        return extra
    for path in pending:
        path = Sdf.Path(path)
        if not path.IsPropertyPath():
            continue
        stack = _LayeredStack(stage.GetAttributeAtPath(path))
        if stack is None:
            continue
        for layer in stack.Layers():
            mover = layer.Movers().get(path)
            if mover is not None:
                extra[mover.GetPath().AppendProperty(WEIGHT)] = 0.0
    return extra


def InfluencePreview(stack, key, value):
    """
    Preview values for layer `key` of `stack` at influence `value`:
    {mover inputs:defaultWeight path: value} for every mover the layer
    has. Each mover's weight is connected to the layer's influence, and an
    evaluator override on the weight outranks the connection, so the
    viewport shows the layer at `value` with nothing authored. A muted or
    silenced layer's movers are disabled and stay so: the preview shows
    what committing `value` would, which for them is no change.
    """
    value = max(0.0, min(1.0, float(value)))
    return {mover.GetPath().AppendProperty(WEIGHT): value
            for mover in stack.Layer(key).Movers().values()}


# The graph editor

def LayerCurve(stage, avarPath):
    """
    Where the graph editor edits avar `avarPath` when it shows the active
    layer: (path of the active layer's mover inputs:value for the avar,
    layer name), with None for the path when that layer does not animate
    the avar yet. None when no layer stack holds the avar.
    """
    avarPath = Sdf.Path(avarPath)
    if stage is None or not Layerable(stage.GetAttributeAtPath(avarPath)):
        return None
    stack = Find(stage, avarPath)
    if stack is None or not stack.Layers():
        return None
    layer = stack.Layer(stack.ActiveKey())
    mover = layer.Movers().get(avarPath)
    return (mover.GetPath().AppendProperty(VALUE) if mover is not None
            else None, layer.name)


def IsStackChange(paths):
    """Whether a change to `paths` can change the curves LayerCurve
    gives: the active layer, a layer's name, or a layer or mover made or
    removed. A key on a layer's curve, a property change, is not one."""
    for path in paths:
        path = Sdf.Path(path)
        if path.IsPropertyPath():
            continue
        if any(ancestor.name == SCOPE_NAME
               for ancestor in path.GetAncestorsRange()):
            return True
    return False


def Warn(message):
    if message:
        Tf.Warn(message)
