"""Control normalization: the units an animator poses a control in.

A normalized control keeps two sets of units. The animator authors its
translation and rotation avars in control units; the rig reads them in rig
units. The conversion is an offset: a per-axis scale, then a rotation by
half turns about the axes, which mirrors pairs of axes. For a translation
avar that is a signed factor per axis, and for a rotation avar a sign.

The conversion is authored as ordinary property revisions: one
RigExecFloatMathMover per converted avar, multiplying it by its factor,
under a prim the control names with ``rigExec:normalization``. Evaluation
runs them like any other mover, so the control's frame, everything that
follows it and every evaluator see rig units. A connection to a converted
avar reads the authored number unless it declares a read phase;
``set_control_normalization`` declares the normalization prim as the phase
of every such connection, so those readers get rig units too.

``calibrate_control`` finds the factor that makes a number of control
units produce a measured amount. It evaluates through interactive overrides
and authors nothing; authoring is ``set_control_normalization``'s job alone.
"""

from dataclasses import dataclass
import math
import struct

NORMALIZATION_REL = "rigExec:normalization"
READ_PHASE = "rigExecReadPhase"
TRANSLATION_AVARS = ("avars:tx", "avars:ty", "avars:tz")
ROTATION_AVARS = ("avars:rx", "avars:ry", "avars:rz")
CONVERTED_AVARS = TRANSLATION_AVARS + ROTATION_AVARS

_MOVES = "rigExec:moves"
_OPERATION = "rigExec:operation"
_VALUE = "inputs:value"
_MOVER_TYPE = "RigExecFloatMathMover"
_MOVER_API = "RigExecMoverAPI"
_LAYER_TYPE = "RigExecAnimLayer"
_ROOT_TYPE = "RigExecRoot"
_CONTROL_TYPE = "RigExecControl"
_SCOPE_NAME = "Normalization"
_IDENTITY = (1.0, 1.0, 1.0)


@dataclass(frozen=True)
class Normalization:
    """A control's conversion. ``translate`` is rig units per control unit
    on each axis, signed; ``rotate`` is +1 or -1 per rotation avar. ``prim``
    is the path of the prim holding the movers, or None."""
    translate: tuple = _IDENTITY
    rotate: tuple = _IDENTITY
    prim: object = None

    @property
    def factors(self):
        """The six factors in CONVERTED_AVARS order."""
        return tuple(self.translate) + tuple(self.rotate)

    @property
    def identity(self):
        return self.factors == _IDENTITY + _IDENTITY


@dataclass(frozen=True)
class NormalizationEdit:
    """What ``set_control_normalization`` did and what it left to the caller.

    ``value_scale`` maps each converted avar to the number its stored
    values were multiplied by (absent when unchanged); apply it to values
    kept outside the stage, such as saved poses. ``rescaled`` are the
    attribute specs changed and ``untouched`` the opinions in layers that
    were not edited, as (layer identifier, path). ``declared`` are the
    connections given the normalization prim as their read phase,
    ``phased`` those that already declared one and were left alone, and
    ``proxies`` avars of other controls connected to a converted avar.
    ``writers`` are the rig's other movers that revise a converted avar,
    and ``writers_before`` those of them that run before the conversion and
    so have their result converted with it. ``layers`` are animation layer
    movers on a converted avar, which hold control units, and
    ``layers_after`` those of them that run after the conversion and so
    are read as rig units.
    """
    control: object
    previous: Normalization
    normalization: Normalization
    value_scale: dict
    rescaled: tuple
    untouched: tuple
    declared: tuple
    phased: tuple
    proxies: tuple
    writers: tuple
    writers_before: tuple
    layers: tuple
    layers_after: tuple


@dataclass(frozen=True)
class Calibration:
    """What ``calibrate_control`` found: ``factor`` is the channel's rig
    units per control unit at which ``units`` change the measured quantity
    by ``measured``."""
    control: object
    channel: str
    previous: float
    factor: float
    measured: float
    target: float
    converged: bool
    evaluations: int


def _finite_nonzero(value, what):
    value = float(value)
    if not math.isfinite(value) or abs(value) < 1e-12:
        raise ValueError("%s must be finite and not zero, got %r" % (what, value))
    return value


def _single(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def _requested(stored):
    """The shortest decimal a factor's single-precision ``stored`` value
    rounds from, so a re-expression divides by the factor as requested."""
    for digits in range(1, 10):
        value = float("%.*g" % (digits, stored))
        if _single(value) == stored:
            return value
    return stored


def _control(prim):
    if not prim or prim.GetTypeName() != _CONTROL_TYPE:
        raise ValueError("%s is not a RigExecControl" % (
            prim.GetPath() if prim else "an invalid prim"))
    return prim


def offset_factors(scale=1.0, rotate=(0.0, 0.0, 0.0)):
    """The per-avar factors of an offset: ``(translate, rotate)``.

    ``scale`` is one number or three, in rig units per control unit.
    ``rotate`` is the offset's XYZ rotation in degrees and must be a
    multiple of 180 on each axis: such a rotation mirrors pairs of axes,
    which converts each avar on its own. Any other rotation mixes the axes
    and is refused.
    """
    if isinstance(scale, (int, float)):
        scale = (scale,) * 3
    scale = tuple(_finite_nonzero(s, "scale") for s in scale)
    if len(scale) != 3 or len(tuple(rotate)) != 3:
        raise ValueError("scale and rotate take three components")
    turns = []
    for degrees in rotate:
        half = float(degrees) / 180.0
        if not math.isfinite(half) or abs(half - round(half)) > 1e-9:
            raise ValueError(
                "an offset rotation must be a multiple of 180 degrees on "
                "each axis, got %r" % (tuple(rotate),))
        turns.append(int(round(half)) % 2)
    # A half turn about one axis negates the other two.
    signs = tuple(
        -1.0 if (turns[(axis + 1) % 3] + turns[(axis + 2) % 3]) % 2 else 1.0
        for axis in range(3))
    return tuple(s * sign for s, sign in zip(scale, signs)), signs


def _moves(prim):
    relationship = prim.GetRelationship(_MOVES)
    return relationship.GetTargets() if relationship else []


def _conversion_movers(control, holder):
    """The normalization movers under ``holder``, by converted avar."""
    movers = {}
    if not holder:
        return movers
    for child in holder.GetChildren():
        if child.GetTypeName() != _MOVER_TYPE:
            continue
        targets = _moves(child)
        if len(targets) != 1 or targets[0].GetPrimPath() != control.GetPath():
            continue
        name = targets[0].name
        operation = child.GetAttribute(_OPERATION)
        value = child.GetAttribute(_VALUE)
        if (name in CONVERTED_AVARS and operation
                and operation.Get() == "multiply" and value
                and not value.HasAuthoredConnections()):
            movers[name] = child
    return movers


def _holder(control):
    relationship = control.GetRelationship(NORMALIZATION_REL)
    targets = relationship.GetTargets() if relationship else []
    return control.GetStage().GetPrimAtPath(targets[0]) if targets else None


def control_normalization(prim):
    """The control's ``Normalization``, read from the movers it names."""
    control = _control(prim)
    holder = _holder(control)
    movers = _conversion_movers(control, holder)
    if not movers:
        return Normalization(prim=holder.GetPath() if holder else None)

    def factor(name):
        mover = movers.get(name)
        value = mover.GetAttribute(_VALUE).Get() if mover else None
        return 1.0 if value is None else float(value)

    return Normalization(tuple(factor(n) for n in TRANSLATION_AVARS),
                         tuple(-1.0 if factor(n) < 0.0 else 1.0
                               for n in ROTATION_AVARS),
                         holder.GetPath())


def avar_users(stage):
    """Who reads or revises each translation and rotation avar by name.

    A dict from the avar's path to ``(readers, writers)``: the attributes
    connected to it and the movers whose ``rigExec:moves`` names it. Build
    it once and pass it as ``users`` when normalizing many controls.
    """
    users = {}

    def entry(path):
        return users.setdefault(path, ([], []))

    for prim in stage.Traverse():
        for attribute in prim.GetAuthoredAttributes():
            if not attribute.HasAuthoredConnections():
                continue
            for source in attribute.GetConnections():
                if source.name in CONVERTED_AVARS:
                    entry(source)[0].append(attribute.GetPath())
        for target in _moves(prim):
            if target.IsPropertyPath() and target.name in CONVERTED_AVARS:
                entry(target)[1].append(prim.GetPath())
    return users


def _scale_knot(knot, scale):
    knot.SetValue(knot.GetValue() * scale)
    if knot.IsDualValued():
        knot.SetPreValue(knot.GetPreValue() * scale)
    knot.SetPreTanSlope(knot.GetPreTanSlope() * scale)
    knot.SetPostTanSlope(knot.GetPostTanSlope() * scale)
    return knot


def _scale_extrapolation(extrapolation, scale):
    from pxr import Ts
    if extrapolation.mode == Ts.ExtrapSloped:
        extrapolation.slope = extrapolation.slope * scale
    return extrapolation


def _scaled_spline(spline, scale):
    from pxr import Ts
    result = Ts.Spline(spline)
    for knot in spline.GetKnots().values():
        result.SetKnot(_scale_knot(Ts.Knot(knot), scale))
    result.SetPreExtrapolation(
        _scale_extrapolation(spline.GetPreExtrapolation(), scale))
    result.SetPostExtrapolation(
        _scale_extrapolation(spline.GetPostExtrapolation(), scale))
    if spline.HasInnerLoops():
        loops = spline.GetInnerLoopParams()
        loops.valueOffset = loops.valueOffset * scale
        result.SetInnerLoopParams(loops)
    return result


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _scaled_limits(limits, scale):
    """The ``limits`` customData with each range in the new units; a
    negative scale swaps a range's ends."""
    result = dict(limits)
    for which, entry in limits.items():
        if not isinstance(entry, dict):
            continue
        low, high = entry.get("minimum"), entry.get("maximum")
        if not (_is_number(low) and _is_number(high)):
            continue
        ends = sorted((low * scale, high * scale))
        result[which] = dict(entry, minimum=ends[0], maximum=ends[1])
    return result


def _scale_spec(spec, scale):
    """Multiplies the spec's default, time samples, spline and limits by
    ``scale``; whether it held any of them."""
    layer, path, held = spec.layer, spec.path, False
    if spec.HasInfo("default") and _is_number(spec.default):
        spec.default = spec.default * scale
        held = True
    for time in layer.ListTimeSamplesForPath(path):
        value = layer.QueryTimeSample(path, time)
        if _is_number(value):
            layer.SetTimeSample(path, time, value * scale)
            held = True
    if spec.HasInfo("spline"):
        spline = spec.GetInfo("spline")
        if not spline.IsEmpty():
            spec.SetInfo("spline", _scaled_spline(spline, scale))
            held = True
    limits = spec.customData.get("limits")
    if isinstance(limits, dict):
        spec.customData["limits"] = _scaled_limits(limits, scale)
        held = True
    return held


def _holds_values(spec):
    return ((spec.HasInfo("default") and _is_number(spec.default))
            or bool(spec.layer.ListTimeSamplesForPath(spec.path))
            or spec.HasInfo("spline")
            or isinstance(spec.customData.get("limits"), dict))


def _rig_root(prim):
    ancestor = prim
    while ancestor and ancestor.GetTypeName() != _ROOT_TYPE:
        ancestor = ancestor.GetParent()
    if not ancestor:
        raise ValueError("%s is not under a RigExecRoot" % prim.GetPath())
    return ancestor


def _runs_before(first, second):
    """Whether the mover at ``first`` runs before the one at ``second``:
    movers run in reverse sibling order, descendants before their parent."""
    stage = first.GetStage()
    a, b = first.GetPath(), second.GetPath()
    if a == b:
        return False
    if a.HasPrefix(b):
        return True
    if b.HasPrefix(a):
        return False
    common = a.GetCommonPrefix(b)
    depth = common.pathElementCount
    names = stage.GetPrimAtPath(common).GetChildrenNames()
    return (names.index(a.GetPrefixes()[depth].name)
            > names.index(b.GetPrefixes()[depth].name))


def _order_before_layers(root, scope):
    """Moves ``scope``, a child of ``root``, ahead of the root's children
    that hold animation layers, so the layers, which hold control units,
    run before it. Authors nothing when it is already there."""
    names = list(root.GetChildrenNames())
    for index, name in enumerate(names):
        child = root.GetChild(name)
        if any(prim.GetTypeName() == _LAYER_TYPE
               for prim in [child] + list(child.GetChildren())):
            if names.index(scope.GetName()) > index:
                names.remove(scope.GetName())
                names.insert(index, scope.GetName())
                root.SetChildrenReorder(names)
            return


def _define_holder(control, parent):
    from pxr import Tf
    stage = control.GetStage()
    if parent is None:
        parent = stage.DefinePrim(
            _rig_root(control).GetPath().AppendChild(_SCOPE_NAME), "Scope")
    relative = control.GetPath().MakeRelativePath(
        _rig_root(control).GetPath())
    name = Tf.MakeValidIdentifier(str(relative).replace("/", "_"))
    holder = stage.DefinePrim(parent.GetPath().AppendChild(name), "Scope")
    control.CreateRelationship(NORMALIZATION_REL, custom=False).SetTargets(
        [holder.GetPath()])
    return holder


def _author_mover(control, holder, name, factor):
    from pxr import Sdf
    stage = control.GetStage()
    mover = stage.DefinePrim(
        holder.GetPath().AppendChild(name.split(":")[1]), _MOVER_TYPE)
    mover.AddAppliedSchema(_MOVER_API)
    mover.CreateRelationship(_MOVES, custom=False).SetTargets(
        [control.GetPath().AppendProperty(name)])
    mover.CreateAttribute(_OPERATION, Sdf.ValueTypeNames.Token, custom=False,
                          variability=Sdf.VariabilityUniform).Set("multiply")
    mover.CreateAttribute(_VALUE, Sdf.ValueTypeNames.Float,
                          custom=False).Set(factor)
    return mover


def set_control_normalization(prim, scale=1.0, rotate=(0.0, 0.0, 0.0), *,
                              preserve=True, layers=None, users=None,
                              parent=None):
    """Gives the control the offset ``scale`` then ``rotate``
    (``offset_factors``), replacing any normalization it has.

    With ``preserve`` the control's stored translation and rotation values
    (defaults, time samples, splines and ``limits`` customData) are
    re-expressed in the new control units, so every result the rig
    evaluates stays where it was and only the numbers an animator reads
    change: a factor of 0.2 turns a limit of 2 into 10. Without it the
    values stand and the control's effect scales.

    ``layers`` are the layers whose opinions are re-expressed; by default
    the stage's edit target layer alone. The movers go under ``parent``, by
    default a scope added as the last child of the control's RigExecRoot.
    Without ``parent``, each call moves the holder's child of the root
    ahead of any root child holding animation layers, so its movers run
    before the rig's and after the layers'.

    Each connection to a converted avar that declares no read phase is
    given the normalization prim as its phase, so it reads rig units. A
    converted avar that is a proxy of another control's is refused under
    ``preserve``: its values belong to that control.

    What it authors, beyond the control's prim:

    - at the edit target: the holder scope under ``parent`` (and the
      default scope, with the RigExecRoot's child order when it moves),
      a mover per converted avar, the control's ``rigExec:normalization``,
      and ``rigExecReadPhase`` on each reader it declares, on any prim of
      the stage;
    - with ``preserve``, in each of ``layers``: the converted avars'
      defaults, time samples, splines and ``limits``.

    Nothing is recorded for undo, and the edits are not one change block,
    since the call reads what it authors: a caller that offers undo
    snapshots those layers first. Returns a ``NormalizationEdit``.
    """
    control = _control(prim)
    stage = control.GetStage()
    translate, rotation = offset_factors(scale, rotate)
    wanted = dict(zip(CONVERTED_AVARS, translate + rotation))
    previous = control_normalization(control)
    before = {name: _requested(factor)
              for name, factor in zip(CONVERTED_AVARS, previous.factors)}
    changed = {name for name in CONVERTED_AVARS
               if _single(before[name]) != _single(wanted[name])}
    value_scale = {}
    if preserve:
        value_scale = {name: before[name] / wanted[name]
                       for name in CONVERTED_AVARS if name in changed}
    if layers is None:
        layers = (stage.GetEditTarget().GetLayer(),)
    identifiers = {layer.identifier for layer in layers}

    for name in value_scale:
        attribute = control.GetAttribute(name)
        if attribute and attribute.HasAuthoredConnections():
            raise ValueError(
                "%s is connected: normalize the control it reads instead"
                % attribute.GetPath())
    from pxr import Usd
    rescaled, untouched = [], []
    for name, ratio in value_scale.items():
        attribute = control.GetAttribute(name)
        if not attribute:
            continue
        for spec in attribute.GetPropertyStack(Usd.TimeCode.Default()):
            where = (spec.layer.identifier, spec.path)
            if spec.layer.identifier not in identifiers:
                if _holds_values(spec):
                    untouched.append(where)
            elif _scale_spec(spec, ratio):
                rescaled.append(where)

    holder = _holder(control)
    movers = _conversion_movers(control, holder)
    for name in CONVERTED_AVARS:
        if name in movers:
            if name in changed:
                movers[name].GetAttribute(_VALUE).Set(wanted[name])
        elif wanted[name] != 1.0:
            if not holder:
                holder = _define_holder(control, parent)
            movers[name] = _author_mover(control, holder, name, wanted[name])
    converted = set(movers)
    if parent is None and holder:
        root = _rig_root(control)
        depth = root.GetPath().pathElementCount
        if holder.GetPath().HasPrefix(root.GetPath()) and holder != root:
            _order_before_layers(root, stage.GetPrimAtPath(
                holder.GetPath().GetPrefixes()[depth]))

    if users is None:
        users = avar_users(stage)
    declared, phased, proxies, writers, writers_before = [], [], [], [], []
    layered, layers_after = [], []
    own = {mover.GetPath() for mover in movers.values()}
    for name in CONVERTED_AVARS:
        found = users.get(control.GetPath().AppendProperty(name))
        if not found or name not in converted:
            continue
        for reader in found[0]:
            attribute = stage.GetAttributeAtPath(reader)
            if (attribute.GetPrim().GetTypeName() == _CONTROL_TYPE
                    and attribute.GetName().startswith("avars:")):
                proxies.append(reader)
            elif attribute.HasAuthoredMetadata(READ_PHASE):
                phased.append(reader)
            else:
                attribute.SetMetadata(READ_PHASE, str(holder.GetPath()))
                declared.append(reader)
        for writer in found[1]:
            if writer in own:
                continue
            prim = stage.GetPrimAtPath(writer)
            before = _runs_before(prim, movers[name])
            if prim.GetParent().GetTypeName() == _LAYER_TYPE:
                layered.append(writer)
                if not before:
                    layers_after.append(writer)
            else:
                writers.append(writer)
                if before:
                    writers_before.append(writer)
    return NormalizationEdit(
        control.GetPath(), previous, control_normalization(control),
        value_scale, tuple(rescaled), tuple(untouched), tuple(declared),
        tuple(phased), tuple(proxies), tuple(writers), tuple(writers_before),
        tuple(layered), tuple(layers_after))


def calibrate_control(rig, control, channel, units, target, measure, *,
                      time=-1.0, tolerance=1e-6, max_iterations=8):
    """The channel factor at which ``units`` of ``channel`` change
    ``measure`` by ``target``.

    ``rig`` is a compiled ``rigexec.Rig``, ``control`` a prim of its stage
    and ``channel`` one of its translation or rotation avars
    (``"avars:ty"`` or ``"ty"``). ``measure(pose)`` returns one number from
    an evaluated pose: a frame coordinate, an angle, a distance, a moved
    property. It may follow the control's frame or a connection to the
    avar.

    The rig is evaluated at ``time`` with the channel at zero and at trial
    values through interactive overrides, refining the value until the
    change is within ``tolerance`` of ``target`` (relative to its size) or
    ``max_iterations`` refinements pass, which covers a response that is
    not linear. The factor is the channel's current one times that value
    over ``units``; a negative one means the channel is mirrored. Nothing
    is authored and the rig's overrides are cleared on return.
    """
    prim = _control(control)
    if not channel.startswith("avars:"):
        channel = "avars:" + channel
    if channel not in CONVERTED_AVARS:
        raise ValueError(
            "%s is not a translation or rotation avar" % channel)
    units = _finite_nonzero(units, "units")
    target = _finite_nonzero(target, "target")
    path = str(prim.GetPath())
    previous = dict(zip(
        CONVERTED_AVARS, control_normalization(prim).factors))[channel]
    evaluations = 0

    def measured(value):
        nonlocal evaluations
        rig.set_interactive_overrides([(path, channel, value)])
        pose = rig.evaluate(time)
        evaluations += 1
        if not pose.valid:
            raise RuntimeError("the rig did not evaluate: %s"
                               % "; ".join(pose.diagnostics))
        result = float(measure(pose))
        if not math.isfinite(result):
            raise RuntimeError("the measured quantity is not finite")
        return result

    try:
        base = measured(0.0)
        value, change = units, measured(units) - base
        lastValue, lastChange = 0.0, 0.0
        accept = tolerance * abs(target)
        converged = abs(change - target) <= accept
        refinements = 0
        while not converged and refinements < max_iterations:
            slope = (change - lastChange) / (value - lastValue)
            if abs(slope) < 1e-12:
                raise ValueError(
                    "%s of %s does not change the measured quantity"
                    % (channel, path))
            lastValue, lastChange = value, change
            value = _finite_nonzero(value + (target - change) / slope,
                                    "the calibrated value")
            change = measured(value) - base
            converged = abs(change - target) <= accept
            refinements += 1
    finally:
        rig.clear_interactive_overrides()
    return Calibration(prim.GetPath(), channel, previous,
                       previous * value / units, change, target, converged,
                       evaluations)
