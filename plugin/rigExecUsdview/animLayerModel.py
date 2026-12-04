#
# RigExec usdview animation layers: the layer stack on a USD stage, with
# no Qt.
#
# USD does not blend layers: for each attribute the strongest layer with
# an opinion wins outright. Animation layers need a MIX -- a base pass
# under a correction under an exaggeration, each with its own influence
# -- so the mix is computed here and written back as plain USD:
#
#   * Every animation layer is its own Sdf layer, holding keys (splines or
#     time samples) for the channels it animates, at their stage paths.
#     These layers are NOT in the stage's layer stack, so USD never
#     composes them directly.
#   * One MIX layer is. It holds the stack's manifest (layer order, names,
#     colours, blend modes, influence, mute, solo, lock, the active layer)
#     in its customLayerData, and the mixed value of every animated
#     channel as time samples. It sits in the session layer's sublayers,
#     so it is stronger than the shot's own layers, and RigExec, Hydra and
#     every other reader see the mixed animation as ordinary samples.
#   * Any change to a layer -- a key, a blend mode, a mute -- rewrites the
#     mix samples of the channels it touches. The mix is a bake: per frame
#     of the stage range, plus every key time.
#
# Nothing here changes RigExec, its schemas or the .rigexec format: the
# stack is a tooling-side convention, and what reaches the engine is
# time samples on the channels the rig already reads. The blend rules
# live in animLayerMath, which imports neither pxr nor Qt.
#
# Tested headlessly by tests/python/test_anim_layer_model.py.
#
import bisect
import math
import os
import re
import weakref

from pxr import Sdf, Tf, Usd

import animLayerMath as alm
import rigExecUndo

MANIFEST_KEY = "usdRigAnimLayers"
MANIFEST_VERSION = 1
MIX_TAG = "animLayerMix.usda"
LAYER_TAG = "animLayer.usda"
BASE_NAME = "Base"

# Layer colours a new layer cycles through, as "#rrggbb".
COLORS = ("#5b8def", "#e8a33d", "#58b368", "#d95f6a", "#9b6fd6",
          "#3fb6b2", "#c9c14a", "#e27fbf")

_SETTINGS = ("name", "color", "blend", "influence", "mute", "solo", "lock")
_SCALE_AVARS = frozenset(("avars:sx", "avars:sy", "avars:sz"))
_STEP_AVARS = frozenset(("avars:rotationOrder", "avars:unitScaleFactor"))
_NUMERIC = frozenset(("double", "float", "GfHalf", "pxr_half::half"))
_COLOR = re.compile(r"^#[0-9a-fA-F]{6}$")


# Channels

def ChannelKind(name, typeName):
    """
    How a channel blends (an animLayerMath KIND_*), from its attribute
    name and Sdf.ValueTypeName.

    Quaternions compose; scales (xformOp:scale*, avars:s?) multiply;
    every other floating-point scalar or vector adds, Euler rotations
    included; everything else -- bools, tokens, ints, matrices, arrays --
    is a step channel that switches rather than blends.
    """
    if typeName.isArray:
        return alm.KIND_STEP
    cpp = typeName.type.typeName
    if cpp.startswith("GfQuat"):
        return alm.KIND_QUAT
    floating = cpp in _NUMERIC or (
        cpp.startswith("GfVec") and cpp[-1] in "dfh")
    if not floating or name in _STEP_AVARS:
        return alm.KIND_STEP
    base = name.split(":", 1)[1] if name.startswith("xformOp:") else None
    if name in _SCALE_AVARS or (base is not None and
                                base.startswith("scale")):
        return alm.KIND_MULTIPLY
    return alm.KIND_ADD


def ToMath(value):
    """A USD value as animLayerMath takes it: a float, a tuple of floats
    ((real, i, j, k) for a quaternion), or the value itself for a step
    channel."""
    if value is None or isinstance(value, (bool, str)):
        return value
    if hasattr(value, "GetReal") and hasattr(value, "GetImaginary"):
        im = value.GetImaginary()
        return (float(value.GetReal()), float(im[0]), float(im[1]),
                float(im[2]))
    if isinstance(value, (int, float)):
        return value
    try:
        return tuple(float(part) for part in value)
    except (TypeError, ValueError):
        return value


def FromMath(value, typeName):
    """ToMath's inverse, for an attribute of Sdf.ValueTypeName
    `typeName`."""
    if value is None:
        return None
    pyClass = typeName.type.pythonClass
    if pyClass is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, tuple):
        return pyClass(*value)
    return pyClass(value)


def _Zero(kind, typeName):
    """The natural rest of a channel with no default: 0, 1 or identity."""
    if kind == alm.KIND_STEP:
        return None
    if kind == alm.KIND_QUAT:
        return (1.0, 0.0, 0.0, 0.0)
    fill = 1.0 if kind == alm.KIND_MULTIPLY else 0.0
    pyClass = typeName.type.pythonClass
    try:
        size = len(pyClass())
    except TypeError:
        return fill
    return tuple(fill for _ in range(size))


# Reading one layer

def _Spline(spec):
    try:
        if spec.HasSpline():
            spline = spec.GetSpline()
            if len(spline.GetKnots()):
                return spline
    except AttributeError:          # a USD without splines
        pass
    return None


def Animates(layer, path):
    """True when `layer` has a value for the attribute at `path`."""
    spec = layer.GetAttributeAtPath(path) if layer is not None else None
    if spec is None:
        return False
    return (_Spline(spec) is not None or
            bool(layer.ListTimeSamplesForPath(path)) or
            spec.HasDefaultValue())


def KeyTimes(layer, path):
    """The times `layer` keys the attribute at `path`, sorted."""
    spec = layer.GetAttributeAtPath(path)
    if spec is None:
        return []
    spline = _Spline(spec)
    if spline is not None:
        return sorted(knot.GetTime() for knot in spline.GetKnots().values())
    return sorted(layer.ListTimeSamplesForPath(path))


def LayerValue(layer, path, time, kind):
    """
    The attribute's value in `layer` alone at `time`, as ToMath gives it,
    or None when the layer does not animate it. A spline is evaluated;
    time samples are interpolated the way USD would (held at the ends);
    a lone default is constant.
    """
    spec = layer.GetAttributeAtPath(path)
    if spec is None:
        return None
    spline = _Spline(spec)
    if spline is not None:
        return ToMath(spline.Eval(float(time)))
    times = sorted(layer.ListTimeSamplesForPath(path))
    if times:
        i = bisect.bisect_left(times, time)
        if i < len(times) and times[i] == time:
            return ToMath(layer.QueryTimeSample(path, times[i]))
        if i == 0:
            return ToMath(layer.QueryTimeSample(path, times[0]))
        if i == len(times):
            return ToMath(layer.QueryTimeSample(path, times[-1]))
        lo, hi = times[i - 1], times[i]
        return alm.Interpolate(kind,
                               ToMath(layer.QueryTimeSample(path, lo)),
                               ToMath(layer.QueryTimeSample(path, hi)),
                               (time - lo) / float(hi - lo))
    if spec.HasDefaultValue():
        return ToMath(spec.default)
    return None


def AnimatedPaths(layer):
    """Every attribute path `layer` holds a value for, sorted."""
    paths = []

    def visit(path):
        if path.IsPropertyPath() and Animates(layer, path):
            paths.append(path)
    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    return sorted(paths)


def _EnsureSpec(layer, path, typeName):
    spec = layer.GetAttributeAtPath(path)
    if spec is not None:
        return spec
    primSpec = Sdf.CreatePrimInLayer(layer, path.GetPrimPath())
    return Sdf.AttributeSpec(primSpec, path.name, typeName)


def _RemoveSpec(layer, path):
    spec = layer.GetAttributeAtPath(path)
    if spec is not None:
        spec.owner.RemoveProperty(spec)


def AuthorKey(layer, path, typeName, time, value):
    """
    Key `value` at `time` on `layer`. A channel the layer already keys
    with time samples stays sampled; otherwise a float channel gets a
    spline knot (graphModel.AuthorKnot, so it shapes like every other key
    in usdRig) and anything else a time sample.
    """
    from pxr import Ts
    spec = _EnsureSpec(layer, path, typeName)
    sampled = bool(layer.ListTimeSamplesForPath(path))
    splineable = (not sampled and not isinstance(value, (bool, str)) and
                  Ts.Spline.IsSupportedValueType(typeName.type))
    if not splineable:
        layer.SetTimeSample(path, time, value)
        return
    # Imported here: graphModel imports gizmoTargets, which imports this
    # module to route keys, so a top-level import would be a cycle.
    import graphModel
    existing = _Spline(spec)
    spline = Ts.Spline(existing) if existing is not None else \
        Ts.Spline(typeName.type.typeName)
    graphModel.AuthorKnot(spline, time, value)
    spec.SetSpline(spline)


# The stack

class AnimLayer(object):
    """One layer of the stack, as the manifest describes it."""

    def __init__(self, key, layer, settings):
        self.key = key
        self.layer = layer
        self.name = settings.get("name", key)
        self.color = settings.get("color", COLORS[0])
        self.blend = settings.get("blend", alm.BLEND_REPLACE)
        self.influence = float(settings.get("influence", 1.0))
        self.mute = bool(settings.get("mute", False))
        self.solo = bool(settings.get("solo", False))
        self.lock = bool(settings.get("lock", False))
        self.asset = settings.get("asset", "")

    @property
    def missing(self):
        return self.layer is None

    def __repr__(self):
        return "AnimLayer(%r, %r)" % (self.key, self.name)


# Mix layer identifier -> AnimLayerStack, the stack Find last made.
_LIVE = {}

# Mix layer identifier -> {identifier: Sdf.Layer}: the mix and every
# animation layer it has opened. An anonymous layer lives only while
# something holds it, and nothing else holds an animation layer (it is
# not in any layer stack), so this does, for the life of the process --
# also across a stack Find rebuilds, which would otherwise drop them.
_HELD = {}


def Find(stage):
    """The stage's animation layer stack, or None.

    The stack is wherever a layer in the stage's layer stack (session
    layers included) carries the manifest: the anonymous mix this session
    made, or a saved mix sublayered into the shot.
    """
    if stage is None:
        return None
    for layer in stage.GetLayerStack(includeSessionLayers=True):
        if MANIFEST_KEY not in layer.customLayerData:
            continue
        stack = _LIVE.get(layer.identifier)
        if stack is None or stack.stage is None or stack.stage != stage:
            stack = AnimLayerStack(stage, layer)
            _LIVE[layer.identifier] = stack
        return stack
    return None


def Create(stage, restructure=None):
    """
    Give the stage an animation layer stack and return it: an anonymous
    mix layer, inserted as the strongest sublayer of the session layer,
    with one empty "Base" layer that is active.

    `restructure(change)` runs `change(stage)`; the RigExec container's
    MuteLayers releases the rig's evaluation around a sublayer edit, which
    resyncs the whole stage. With none, the change runs directly.
    """
    existing = Find(stage)
    if existing is not None:
        return existing
    mix = Sdf.Layer.CreateAnonymous(MIX_TAG)
    stack = AnimLayerStack(stage, mix)
    stack._WriteManifest(dict(version=MANIFEST_VERSION, active="",
                              keyAnimatingLayer=False, layers={}))
    stack.AddLayer(BASE_NAME)
    _LIVE[mix.identifier] = stack

    def insert(s):
        s.GetSessionLayer().subLayerPaths.insert(0, mix.identifier)
    (restructure or (lambda change: change(stage)))(insert)
    return stack


class AnimLayerStack(object):

    def __init__(self, stage, mixLayer):
        self._stage = weakref.ref(stage) if _Weakable(stage) else \
            (lambda s=stage: s)
        self.mix = mixLayer
        self._held = _HELD.setdefault(mixLayer.identifier, {})
        self._held[mixLayer.identifier] = mixLayer

    @property
    def stage(self):
        return self._stage()

    # -- manifest ------------------------------------------------------

    def _Manifest(self):
        data = dict(self.mix.customLayerData.get(MANIFEST_KEY, {}))
        data["layers"] = {k: dict(v) for k, v in
                          dict(data.get("layers", {})).items()}
        return data

    def _WriteManifest(self, manifest):
        custom = dict(self.mix.customLayerData)
        custom[MANIFEST_KEY] = manifest
        self.mix.customLayerData = custom

    def _Open(self, asset):
        if not asset:
            return None
        layer = self._held.get(asset)
        if layer is not None:
            return layer
        layer = Sdf.Layer.Find(asset)
        if layer is None and not Sdf.Layer.IsAnonymousLayerIdentifier(asset):
            path = asset
            if not self.mix.anonymous:
                path = Sdf.ComputeAssetPathRelativeToLayer(self.mix, asset)
            layer = Sdf.Layer.FindOrOpen(path)
        if layer is not None:
            self._held[asset] = layer
        return layer

    def Layers(self):
        """The stack's layers, bottom first."""
        entries = sorted(self._Manifest()["layers"].items(),
                         key=lambda item: (int(item[1].get("index", 0)),
                                           item[0]))
        return [AnimLayer(key, self._Open(settings.get("asset", "")),
                          settings) for key, settings in entries]

    def Layer(self, key):
        for layer in self.Layers():
            if layer.key == key:
                return layer
        raise KeyError(key)

    def ActiveKey(self):
        layers = self.Layers()
        active = self._Manifest().get("active", "")
        if any(l.key == active for l in layers):
            return active
        return layers[-1].key if layers else ""

    def ActiveIndex(self):
        active = self.ActiveKey()
        for i, layer in enumerate(self.Layers()):
            if layer.key == active:
                return i
        return None

    def SetActive(self, key):
        self.Layer(key)
        manifest = self._Manifest()
        manifest["active"] = key
        self._WriteManifest(manifest)

    def KeyAnimatingLayer(self):
        return bool(self._Manifest().get("keyAnimatingLayer", False))

    def SetKeyAnimatingLayer(self, on):
        manifest = self._Manifest()
        manifest["keyAnimatingLayer"] = bool(on)
        self._WriteManifest(manifest)

    def _Reindex(self, manifest, order):
        for index, key in enumerate(order):
            manifest["layers"][key]["index"] = index

    def _Order(self, manifest):
        return [key for key, _ in sorted(
            manifest["layers"].items(),
            key=lambda item: (int(item[1].get("index", 0)), item[0]))]

    def _NewKey(self, manifest):
        n = len(manifest["layers"]) + 1
        while "layer%d" % n in manifest["layers"]:
            n += 1
        return "layer%d" % n

    # -- structure -----------------------------------------------------

    def AddLayer(self, name=None, above=None, layer=None, settings=None):
        """
        A new empty layer, above `above` (a key) or on top, made active.
        Returns its key.
        """
        manifest = self._Manifest()
        key = self._NewKey(manifest)
        if layer is None:
            layer = Sdf.Layer.CreateAnonymous(LAYER_TAG)
        self._held[layer.identifier] = layer
        order = self._Order(manifest)
        entry = dict(name=name or "Layer %d" % (len(order) + 1),
                     color=COLORS[len(order) % len(COLORS)],
                     blend=alm.BLEND_REPLACE if not order
                     else alm.BLEND_COMBINE,
                     influence=1.0, mute=False, solo=False, lock=False)
        entry.update(settings or {})
        entry["asset"] = layer.identifier
        manifest["layers"][key] = entry
        at = order.index(above) + 1 if above in order else len(order)
        order.insert(at, key)
        self._Reindex(manifest, order)
        manifest["active"] = key
        self._WriteManifest(manifest)
        self.Rebuild(AnimatedPaths(layer))
        return key

    def DuplicateLayer(self, key):
        """A copy of layer `key` directly above it, made active."""
        source = self.Layer(key)
        copy = Sdf.Layer.CreateAnonymous(LAYER_TAG)
        if source.layer is not None:
            copy.TransferContent(source.layer)
        settings = {name: getattr(source, name) for name in _SETTINGS}
        settings["name"] = "%s copy" % source.name
        settings["solo"] = False
        return self.AddLayer(above=key, layer=copy, settings=settings)

    def RemoveLayer(self, key):
        """Drop layer `key` from the stack. The last layer stays."""
        manifest = self._Manifest()
        if key not in manifest["layers"]:
            raise KeyError(key)
        if len(manifest["layers"]) == 1:
            raise ValueError("the stack keeps at least one layer")
        layer = self._Open(manifest["layers"][key].get("asset", ""))
        order = [k for k in self._Order(manifest) if k != key]
        del manifest["layers"][key]
        self._Reindex(manifest, order)
        if manifest.get("active") == key:
            manifest["active"] = order[-1]
        self._WriteManifest(manifest)
        self.Rebuild(AnimatedPaths(layer) if layer is not None else None)

    def MoveLayer(self, key, delta):
        """Move layer `key` up (+) or down (-) the stack."""
        manifest = self._Manifest()
        order = self._Order(manifest)
        i = order.index(key)
        j = max(0, min(len(order) - 1, i + delta))
        if i == j:
            return
        order.insert(j, order.pop(i))
        self._Reindex(manifest, order)
        self._WriteManifest(manifest)
        self.Rebuild(self._PathsOf([key]))

    def SetLayerSettings(self, key, **settings):
        """Change a layer's name, color, blend, influence, mute, solo or
        lock, and remix what it touches."""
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
            settings["influence"] = max(0.0, min(1.0,
                                                 float(settings["influence"])))
        for flag in ("mute", "solo", "lock"):
            if flag in settings:
                settings[flag] = bool(settings[flag])
        manifest = self._Manifest()
        if key not in manifest["layers"]:
            raise KeyError(key)
        manifest["layers"][key].update(settings)
        self._WriteManifest(manifest)
        if set(settings) & {"blend", "influence", "mute", "solo"}:
            # A solo changes what every other layer contributes.
            self.Rebuild(None if "solo" in settings or "mute" in settings
                         else self._PathsOf([key]))

    def _PathsOf(self, keys):
        paths = set()
        for layer in self.Layers():
            if layer.key in keys and layer.layer is not None:
                paths.update(AnimatedPaths(layer.layer))
        return sorted(paths)

    # -- evaluation ----------------------------------------------------

    def Channels(self):
        """Every attribute path a layer animates, or the mix holds."""
        paths = set(AnimatedPaths(self.mix))
        for layer in self.Layers():
            if layer.layer is not None:
                paths.update(AnimatedPaths(layer.layer))
        return sorted(paths)

    def _TypeName(self, path):
        attr = self.stage.GetAttributeAtPath(path)
        if attr:
            return attr.GetTypeName()
        for layer in [self.mix] + [l.layer for l in self.Layers()]:
            spec = layer.GetAttributeAtPath(path) if layer else None
            if spec is not None:
                return spec.typeName
        return None

    def _Default(self, path, kind, typeName):
        """What the bottom layer blends with: the channel's authored
        default (the rig's rest), its schema fallback, or 0/1/identity."""
        attr = self.stage.GetAttributeAtPath(path)
        if attr:
            value = attr.Get(Usd.TimeCode.Default())
            if value is None:
                definition = attr.GetPrim().GetPrimDefinition()
                if definition is not None:
                    try:
                        value = definition.GetAttributeFallbackValue(
                            attr.GetName())
                    except Exception:
                        value = None
            if value is not None:
                return ToMath(value)
        return _Zero(kind, typeName)

    def _Contributions(self, layers, audible, path, time, kind, skip=None):
        return [alm.Contribution(
            LayerValue(l.layer, path, time, kind)
            if audible[i] and i != skip and l.layer is not None else None,
            l.blend, l.influence) for i, l in enumerate(layers)]

    def Evaluate(self, path, time):
        """The mixed value of the channel at `path` at `time`, as a USD
        value, or None when no audible layer animates it."""
        path = Sdf.Path(path)
        typeName = self._TypeName(path)
        if typeName is None:
            return None
        kind = ChannelKind(path.name, typeName)
        layers = self.Layers()
        contributions = self._Contributions(
            layers, alm.Audible(layers), path, time, kind)
        if not alm.Animated(contributions):
            return None
        return FromMath(alm.Evaluate(
            kind, self._Default(path, kind, typeName), contributions),
            typeName)

    def Frames(self, path):
        """The times the mix samples a channel at: every frame of the
        stage range, plus every key time on any layer."""
        frames = set()
        for layer in self.Layers():
            if layer.layer is not None:
                frames.update(KeyTimes(layer.layer, path))
        stage = self.stage
        if stage.HasAuthoredTimeCodeRange():
            lo, hi = stage.GetStartTimeCode(), stage.GetEndTimeCode()
        elif frames:
            lo, hi = min(frames), max(frames)
        else:
            return []
        frames.update(range(int(math.floor(lo)), int(math.ceil(hi)) + 1))
        return sorted(float(t) for t in frames)

    def Rebuild(self, paths=None):
        """
        Rewrite the mix for `paths` (default: every channel). A channel no
        audible layer animates leaves the mix, so the shot's own value
        shows through, as if the stack were not there.
        """
        paths = self.Channels() if paths is None else \
            sorted(set(Sdf.Path(p) for p in paths))
        layers = self.Layers()
        audible = alm.Audible(layers)
        with Sdf.ChangeBlock():
            for path in paths:
                self._RebuildOne(path, layers, audible)

    def _RebuildOne(self, path, layers, audible):
        typeName = self._TypeName(path)
        if typeName is None:
            _RemoveSpec(self.mix, path)
            return
        kind = ChannelKind(path.name, typeName)
        default = self._Default(path, kind, typeName)
        samples = []
        for time in self.Frames(path):
            contributions = self._Contributions(
                layers, audible, path, time, kind)
            if not alm.Animated(contributions):
                continue
            value = FromMath(alm.Evaluate(kind, default, contributions),
                             typeName)
            if value is not None:
                samples.append((time, value))
        if not samples:
            _RemoveSpec(self.mix, path)
            return
        spec = _EnsureSpec(self.mix, path, typeName)
        if spec.HasDefaultValue():
            spec.ClearDefaultValue()
        for time in list(self.mix.ListTimeSamplesForPath(path)):
            self.mix.EraseTimeSample(path, time)
        for time, value in samples:
            self.mix.SetTimeSample(path, time, value)

    # -- keying --------------------------------------------------------

    def Key(self, attr, value, time):
        """
        Key `value` on `attr` at `time` (a Usd.TimeCode or a number) so
        that the MIX shows `value`, and return the key of the layer that
        took it.

        The layer is chosen by animLayerMath.ChooseKeyLayer, and the value
        stored on it is solved so the layers above and below still mix to
        what the artist set. A channel the shot animates outside the stack
        is first adopted into the bottom layer, so the first key does not
        flatten the rest of its curve. Raises animLayerMath.LayerLocked or
        KeyBlocked when the key cannot be made; nothing is written then.
        """
        t = time.GetValue() if hasattr(time, "GetValue") else float(time)
        path = attr.GetPath()
        typeName = attr.GetTypeName()
        kind = ChannelKind(path.name, typeName)
        layers = self.Layers()
        animating = [i for i, l in enumerate(layers)
                     if l.layer is not None and Animates(l.layer, path)]
        index = alm.ChooseKeyLayer(layers, self.ActiveIndex(), animating,
                                   self.KeyAnimatingLayer())
        audible = alm.Audible(layers)
        own = layers[index]
        if not audible[index]:
            raise alm.KeyBlocked("layer %r is muted, or silenced by a solo"
                                 % own.name)
        if own.layer is None:
            raise alm.KeyBlocked("layer %r's file is missing" % own.name)
        adoption = [] if animating else self._AdoptionWrites(
            attr, layers, kind, typeName)
        default = self._Default(path, kind, typeName)
        contributions = self._Contributions(layers, audible, path, t, kind)
        if adoption:
            # The bottom layer will hold the shot's curve once adopted.
            contributions[0] = alm.Contribution(
                self._Adopted(attr, layers[0], t, kind, default),
                layers[0].blend, layers[0].influence)
        solved = alm.SolveKey(kind, ToMath(attr.Get(t))
                              if value is None else ToMath(value),
                              default, contributions, index, own.blend,
                              own.influence)
        with Sdf.ChangeBlock():
            for write in adoption:
                write()
            AuthorKey(own.layer, path, typeName, t,
                      FromMath(solved, typeName))
            self._RebuildOne(path, self.Layers(), alm.Audible(self.Layers()))
        return own.key

    def _Adopted(self, attr, bottom, t, kind, default):
        """The bottom layer's value at `t` once the shot's curve is
        adopted into it."""
        composed = ToMath(attr.Get(t))
        if bottom.blend == alm.BLEND_REPLACE and bottom.influence >= 1.0:
            return composed
        return alm.SolveKey(kind, composed, default,
                            [alm.Contribution(None)], 0, bottom.blend,
                            bottom.influence)

    def _AdoptionWrites(self, attr, layers, kind, typeName):
        """
        Writes copying the shot's own animation of `attr` into the bottom
        layer, or [] when the channel is not animated outside the stack.

        A full-influence replace bottom layer takes the curve as it is,
        spline tangents and all. Any other bottom layer takes, at each key
        time, the value that reproduces the shot's curve through that
        layer's own blend.
        """
        try:
            hasSpline = attr.HasSpline()
        except AttributeError:
            hasSpline = False
        if not hasSpline and not attr.GetNumTimeSamples():
            return []
        bottom = layers[0]
        if bottom.layer is None or bottom.lock:
            return []
        path = attr.GetPath()
        if hasSpline and bottom.blend == alm.BLEND_REPLACE and \
                bottom.influence >= 1.0:
            from pxr import Ts
            spline = Ts.Spline(attr.GetSpline())

            def copySpline():
                _EnsureSpec(bottom.layer, path, typeName).SetSpline(spline)
            return [copySpline]
        if hasSpline:
            spline = attr.GetSpline()
            times = sorted(k.GetTime() for k in spline.GetKnots().values())
        else:
            times = list(attr.GetTimeSamples())
        default = self._Default(path, kind, typeName)
        values = [(t, FromMath(self._Adopted(attr, bottom, t, kind, default),
                               typeName)) for t in times]

        def copySamples():
            _EnsureSpec(bottom.layer, path, typeName)
            for t, value in values:
                bottom.layer.SetTimeSample(path, t, value)
        return [copySamples]

    # -- merging -------------------------------------------------------

    def MergeDown(self, key):
        """
        Bake layer `key` into the layer below it, as Blender's first cut
        does: per frame, the two layers' mix (with everything under them)
        becomes the lower layer's value, the lower layer becomes a
        full-influence replace layer, and `key` leaves the stack.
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
        if upper.layer is None or lower.layer is None:
            raise ValueError("a layer's file is missing")
        below = layers[:index + 1]
        live = [not l.mute for l in below]
        paths = sorted(set(AnimatedPaths(upper.layer)) |
                       set(AnimatedPaths(lower.layer)))
        baked = {}
        for path in paths:
            typeName = self._TypeName(path)
            if typeName is None:
                continue
            kind = ChannelKind(path.name, typeName)
            default = self._Default(path, kind, typeName)
            times = sorted(set(KeyTimes(upper.layer, path)) |
                           set(KeyTimes(lower.layer, path)) |
                           set(self.Frames(path)))
            baked[path] = (typeName, [
                (t, FromMath(alm.Evaluate(kind, default, self._Contributions(
                    below, live, path, t, kind)), typeName)) for t in times])
        with Sdf.ChangeBlock():
            for path, (typeName, samples) in baked.items():
                _RemoveSpec(lower.layer, path)
                _EnsureSpec(lower.layer, path, typeName)
                for t, value in samples:
                    if value is not None:
                        lower.layer.SetTimeSample(path, t, value)
            manifest = self._Manifest()
            manifest["layers"][lower.key].update(
                blend=alm.BLEND_REPLACE, influence=1.0)
            self._WriteManifest(manifest)
            self.RemoveLayer(upper.key)
            self.SetActive(lower.key)
            # The lower layer now replaces at full influence, which
            # changes the mix of channels only it animates too.
            self.Rebuild(paths)
        return lower.key

    # -- adopting ------------------------------------------------------

    def AdoptAnimation(self, attrs):
        """Copy the shot's own animation of `attrs` into the bottom layer,
        for the channels the stack does not animate yet. Returns how many
        channels were adopted."""
        layers = self.Layers()
        count = 0
        with Sdf.ChangeBlock():
            for attr in attrs:
                path = attr.GetPath()
                if any(l.layer is not None and Animates(l.layer, path)
                       for l in layers):
                    continue
                typeName = attr.GetTypeName()
                writes = self._AdoptionWrites(
                    attr, layers, ChannelKind(path.name, typeName), typeName)
                for write in writes:
                    write()
                if writes:
                    count += 1
                    self._RebuildOne(path, layers, alm.Audible(layers))
        return count

    # -- saving --------------------------------------------------------

    def Export(self, directory, stem):
        """
        Write the stack to `directory`: one `<stem>_<layer>.usda` per
        layer and `<stem>_mix.usda`, whose manifest names the layer files
        relative to itself. Sublayer the mix file into a shot to bring the
        stack back. The live session keeps its in-memory layers. Returns
        the mix file's path.
        """
        manifest = self._Manifest()
        used = set()
        for key in self._Order(manifest):
            entry = manifest["layers"][key]
            layer = self._Open(entry.get("asset", ""))
            if layer is None:
                continue
            base = re.sub(r"[^A-Za-z0-9_]+", "_", entry.get("name", key))
            name = "%s_%s.usda" % (stem, base.strip("_") or key)
            while name in used:
                name = "%s_%s_%s.usda" % (stem, base, key)
            used.add(name)
            layer.Export(os.path.join(directory, name))
            entry["asset"] = "./" + name
        mixPath = os.path.join(directory, "%s_mix.usda" % stem)
        out = Sdf.Layer.CreateAnonymous(MIX_TAG)
        out.TransferContent(self.mix)
        custom = dict(out.customLayerData)
        custom[MANIFEST_KEY] = manifest
        out.customLayerData = custom
        out.Export(mixPath)
        return mixPath

    # -- undo ----------------------------------------------------------

    def AllLayers(self):
        """The mix and every animation layer that is open."""
        return [self.mix] + [l.layer for l in self.Layers()
                             if l.layer is not None]


def _Weakable(obj):
    try:
        weakref.ref(obj)
        return True
    except TypeError:
        return False


class StackEdit(object):
    """
    One undoable edit to the stack: the whole content of the mix and of
    every animation layer, before and after. A structural edit (add,
    remove, reorder, merge, settings) touches the manifest and many
    channels at once, so the layers are copied whole; they are small.
    """

    def __init__(self, label, before, after, restructure=None):
        self.label = label
        self._before = before
        self._after = after
        # Replacing a layer's whole content resyncs the stage that uses
        # it, which OpenExec's listener does not take; the RigExec
        # container's MuteLayers releases the rig's evaluation around it.
        self._restructure = restructure

    @staticmethod
    def Capture(layers):
        copies = []
        for layer in layers:
            copy = Sdf.Layer.CreateAnonymous("animLayerUndo.usda")
            copy.TransferContent(layer)
            copies.append((layer, copy))
        return copies

    @staticmethod
    def _Restore(copies):
        with Sdf.ChangeBlock():
            for layer, copy in copies:
                layer.TransferContent(copy)

    def _Replay(self, copies):
        if self._restructure is None:
            self._Restore(copies)
        else:
            self._restructure(lambda stage: self._Restore(copies))

    def Undo(self):
        self._Replay(self._before)

    def Redo(self):
        self._Replay(self._after)


class Recording(object):
    """
    `with Recording(stack, undoStack, "Label"):` around a stack edit.
    Pushes one StackEdit on exit; an exception puts the layers back.
    `restructure` is passed to the StackEdit (see there).
    """

    def __init__(self, stack, undoStack, label, restructure=None):
        self._stack = stack
        self._undo = undoStack
        self._label = label
        self._restructure = restructure
        self._before = None

    def __enter__(self):
        self._before = StackEdit.Capture(self._stack.AllLayers())
        return self

    def __exit__(self, excType, exc, tb):
        if excType is not None:
            StackEdit(self._label, self._before, None,
                      self._restructure).Undo()
            return False
        # Layers added inside the edit had no "before": an undo empties
        # them, which is what "never existed" means for an unlisted layer.
        known = set(id(layer) for layer, _ in self._before)
        before = list(self._before)
        for layer in self._stack.AllLayers():
            if id(layer) not in known:
                before.append((layer, Sdf.Layer.CreateAnonymous(
                    "animLayerUndo.usda")))
        after = StackEdit.Capture([layer for layer, _ in before])
        if self._undo is not None:
            self._undo.Push(StackEdit(self._label, before, after,
                                      self._restructure))
        return False


# Routing keys from the other editors

def RoutedWrites(attr, value, time):
    """
    The writes that key `attr` through the stage's animation layer stack,
    as (writes, warning), or None when the stage has no stack (or the key
    is not one a stack takes: a default, or a uniform attribute) and the
    caller should author as it always has.

    `warning` is a callable read after the writes: None, or why the key
    could not be made (a locked layer, a replace layer above). The writes
    are then empty.
    """
    if time is None or (hasattr(time, "IsDefault") and time.IsDefault()):
        return None
    if attr.GetVariability() == Sdf.VariabilityUniform:
        return None
    stack = Find(attr.GetStage())
    if stack is None:
        return None
    outcome = {}

    def write():
        try:
            outcome["layer"] = stack.Key(attr, value, time)
        except (alm.KeyBlocked, alm.LayerLocked) as error:
            outcome["error"] = "%s: not keyed on an animation layer: %s" % (
                attr.GetPath(), error)
            return
        if ClearHidingOpinion(attr, stack):
            stack.Rebuild([attr.GetPath()])

    return [write], lambda: outcome.get("error")


def ClearHidingOpinion(attr, stack):
    """
    Remove the edit target's own value for `attr` when the edit target is
    stronger than the mix -- usdview's session layer is, since the mix is
    one of its sublayers. USD resolves the strongest opinion of any kind,
    so a session default, spline or sample would hide the mixed
    animation on every frame. Key() has adopted that animation into the
    bottom layer by then, so nothing is lost; the caller's undo snapshots
    the edit target's spec. Returns whether anything was cleared.
    """
    stage = attr.GetStage()
    target = stage.GetEditTarget()
    layer = target.GetLayer()
    if layer != stage.GetSessionLayer() or layer == stack.mix:
        return False
    spec = layer.GetAttributeAtPath(target.MapToSpecPath(attr.GetPath()))
    if spec is None:
        return False
    cleared = False
    with Sdf.ChangeBlock():
        if spec.HasDefaultValue():
            spec.ClearDefaultValue()
            cleared = True
        if _Spline(spec) is not None:
            spec.ClearSpline()
            cleared = True
        for t in list(layer.ListTimeSamplesForPath(spec.path)):
            layer.EraseTimeSample(spec.path, t)
            cleared = True
    return cleared


def _TrackedSpecs(stage, paths):
    """rigExecUndo tracker: the specs a routed key may write."""
    stack = Find(stage)
    if stack is None:
        return []
    return [(layer, Sdf.Path(path)) for layer in stack.AllLayers()
            for path in paths]


rigExecUndo.AddSpecTracker(_TrackedSpecs)


def Warn(message):
    if message:
        Tf.Warn(message)
