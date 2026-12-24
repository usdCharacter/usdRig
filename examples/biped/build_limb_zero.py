"""Build Biped_limb_zero.usda: the limb controls' shared zero.

    cd <repo> && source bin/_env.sh
    "$PY" examples/biped/build_limb_zero.py

rewrites, next to this file,

    Biped_limb_zero.usda   the strongest sublayer of Biped_body.usda: with
                           every arm and leg control at zero the limbs
                           stand in a T pose, and the right side's FK
                           controls are the behaviour mirrors of the left's
    Biped.usda             the same opinions, copied into the flat body rig,
                           which composes no layer of its own

Deterministic: the layer is cleared first, so the rig is measured without
it, and re-running rewrites identical files.

The bind pose becomes the controls' default values, so the character still
opens in it and the skin is unchanged. IK and pole controls work in rig
space on both sides. A value the rig writes into a turned control's
translation is re-expressed in the control's new frame.
"""

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BODY = os.path.join(HERE, "Biped_body.usda")
FLAT = os.path.join(HERE, "Biped.usda")
LAYER_NAME = "Biped_limb_zero.usda"
RIG = "/Biped/Rig"

DOC = """The limb controls' shared zero. With every arm and leg control at
zero the limbs stand in a T pose: arms along +X and -X, legs along
-Y. The bind pose is the controls' default values, so the
character still opens in it and the skin is unchanged.

FK controls: the right side's frames are the behaviour mirrors of
the left's, so equal values pose both sides as mirror images. IK
and pole controls work in rig space on both sides."""

# Per limb: the girdle control, the FK controls under it root first, the IK
# and pole controls, and the chain's Euler XYZ rotation at zero, in degrees
# in rig space, for the left side; the right side's is its mirror.
LIMBS = (
    ("Shldr", ("UpArmSwing", "UpArm", "LoArm", "Hand"), "ArmIK", "ArmPV",
     (-90.0, 0.0, 0.0)),
    ("Hip", ("UpLegSwing", "UpLeg", "LoLeg", "Foot"), "LegIK", "LegPV",
     (90.0, 0.0, -90.0)),
)
SIDES = (("L", 1.0), ("R", -1.0))


def _np(matrix):
    import numpy
    return numpy.array(matrix).reshape(4, 4)


def _rotation(matrix):
    import numpy
    out = numpy.eye(4)
    out[:3, :3] = matrix[:3, :3]
    return out


def _is_provider(prim):
    return prim.GetTypeName() in ("RigExecControl", "RigExecJoint")


def _rest_world(prim):
    """Rest frame in rig space: the product of the providers' rest:space,
    leaf first (row vectors)."""
    import numpy
    world = numpy.eye(4)
    while prim and not prim.IsPseudoRoot():
        if _is_provider(prim):
            value = prim.GetAttribute("rest:space").Get()
            if value is not None:
                world = world @ _np(value)
        prim = prim.GetParent()
    return world


def _controls(stage):
    """Every RigExecControl under the rig, by name."""
    from pxr import Usd
    found = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(RIG)):
        if prim.GetTypeName() == "RigExecControl":
            if prim.GetName() in found:
                raise RuntimeError("two controls are named %s"
                                   % prim.GetName())
            found[prim.GetName()] = prim
    return found


def _effector(stage, ik_path):
    """The provider under the IK control the solver aims at."""
    from pxr import Usd
    found = [str(p.GetPath()) for p in Usd.PrimRange(
        stage.GetPrimAtPath(ik_path)) if _is_provider(p) and (
            p.GetName().endswith("_ikOrient")
            or (p.GetName().startswith("ankle")
                and p.GetName().endswith("_ikTarget")))]
    if len(found) != 1:
        raise RuntimeError("%s has %d effectors" % (ik_path, len(found)))
    return found[0]


def _limbs(stage):
    found = _controls(stage)

    def path(name):
        if name not in found:
            raise RuntimeError("no control named %s" % name)
        return str(found[name].GetPath())

    limbs = []
    for girdle, fk, ik, pole, orientation in LIMBS:
        for side, sign in SIDES:
            ik_path = path("%s_%s" % (side, ik))
            limbs.append(dict(
                side=side,
                girdle=path("%s_%s" % (side, girdle)),
                fk=[path("%s_%s" % (side, n)) for n in fk],
                ik=ik_path, effector=_effector(stage, ik_path),
                pole=path("%s_%s" % (side, pole)),
                orientation=tuple(sign * a if a else 0.0
                                  for a in orientation)))
    return limbs


def _float_math(stage):
    from pxr import Usd
    return [p for p in Usd.PrimRange(stage.GetPrimAtPath(RIG))
            if p.GetTypeName() == "RigExecFloatMathMover"]


def _keep_default_translation_writers(stage, movers, previous_to_new):
    """A rig-written default:t on a turned control keeps its direction."""
    import numpy
    for mover in movers:
        if mover.GetAttribute("rigExec:operation").Get() != "multiply":
            continue
        for target in mover.GetRelationship("rigExec:moves").GetTargets():
            match = re.match(r"default:t([xyz])$", target.name)
            if not match or target.GetPrimPath() not in previous_to_new:
                continue
            axis = "xyz".index(match.group(1))
            back = numpy.linalg.inv(previous_to_new[target.GetPrimPath()])
            if abs(abs(back[axis][axis]) - 1.0) > 1e-9:
                raise RuntimeError("%s is not turned about its own axes"
                                   % target)
            value = mover.GetAttribute("inputs:value")
            if back[axis][axis] < 0.0 and not value.GetConnections():
                value.Set(-value.Get())


def _swing_writers(movers, swing):
    """The add movers that write the swing's translation avars, by axis."""
    writers = {}
    for mover in movers:
        for target in mover.GetRelationship("rigExec:moves").GetTargets():
            if target.GetPrimPath() == swing.GetPath() and re.match(
                    r"avars:t[xyz]$", target.name):
                writers[target.name[-1]] = mover
    return writers


def _re_express_swing_writers(stage, limb, report, before, movers):
    """The rig's additions to a swing's translation avars keep their
    direction in rig space now that the swing reads them in its zero frame.

    Each addition is a carrier control's avars:slide times a gain; the
    gains of the three axes are re-expressed together, and a carrier is
    added for an axis that now needs one."""
    import numpy
    from pxr import Sdf
    swing = stage.GetPrimAtPath(limb["fk"][0])
    writers = _swing_writers(movers, swing)
    if not writers:
        return
    rest_old, units_old = before
    units_new = swing.GetAttribute("avars:unitScaleFactor").Get() or 1.0
    zero_local = (_rotation(numpy.array(report["zero_frames"][0]))[:3, :3]
                  @ numpy.linalg.inv(
                      _rotation(_rest_world(swing.GetParent()))[:3, :3]))
    carry = rest_old @ numpy.linalg.inv(zero_local) * (units_old / units_new)
    gains, multiplies = {}, {}
    for axis, add in writers.items():
        carrier = add.GetAttribute("inputs:value").GetConnections()[0]
        for p in add.GetParent().GetChildren():
            if (p.GetTypeName() == "RigExecFloatMathMover"
                    and p.GetAttribute("rigExec:operation").Get() == "multiply"
                    and carrier in p.GetRelationship(
                        "rigExec:moves").GetTargets()):
                multiplies[axis] = p
                gains[axis] = p.GetAttribute("inputs:value").Get()
    if set(gains) != set(writers):
        raise RuntimeError("%s: a translation writer has no gain"
                           % swing.GetPath())
    new = {c: sum(gains[a] * carry["xyz".index(a)]["xyz".index(c)]
                  for a in gains) for c in "xyz"}
    for c in "xyz":
        if c in multiplies:
            multiplies[c].GetAttribute("inputs:value").Set(float(new[c]))
            continue
        if abs(new[c]) < 1e-12:
            continue
        source = sorted(writers)[0]
        add = writers[source]
        scope = add.GetParent()
        carrier = add.GetAttribute("inputs:value").GetConnections()[0]
        carrier_prim = stage.GetPrimAtPath(carrier.GetPrimPath())
        twin = stage.DefinePrim(
            carrier_prim.GetPath().GetParentPath().AppendChild(
                carrier_prim.GetName()[:-1] + c), "RigExecControl")
        twin.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(
            prependedItems=["RigExecControlAPI"]))
        slide = twin.CreateAttribute("avars:slide", Sdf.ValueTypeNames.Double)
        slide.Set(0.0)
        for name in ("guide:scaleX", "guide:scaleY", "guide:scaleZ"):
            twin.GetAttribute(name).Set(0.0)
        twin.GetAttribute("rest:space").Set(
            carrier_prim.GetAttribute("rest:space").Get())
        by_operation = {}
        for p in scope.GetChildren():
            if p.GetTypeName() != "RigExecFloatMathMover":
                continue
            if p == add or carrier in p.GetRelationship(
                    "rigExec:moves").GetTargets():
                by_operation[p.GetAttribute("rigExec:operation").Get()] = p

        def clone(operation, moves, value=None, connect=None, phase=None):
            name = by_operation[operation].GetName().replace(
                "_t%s_" % source, "_t%s_" % c)
            mover = stage.DefinePrim(scope.GetPath().AppendChild(name),
                                     "RigExecFloatMathMover")
            mover.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(
                prependedItems=["RigExecMoverAPI"]))
            input_ = mover.GetAttribute("inputs:value")
            if value is not None:
                input_.Set(float(value))
            if connect:
                input_.SetConnections([connect])
            if phase:
                input_.SetMetadata("rigExecReadPhase", phase)
            mover.GetRelationship("rigExec:moves").SetTargets([moves])
            mover.GetAttribute("rigExec:operation").Set(operation)

        clone("add", swing.GetPath().AppendProperty("avars:t" + c),
              connect=slide.GetPath(), phase="final")
        clone("multiply", slide.GetPath(), value=new[c])
        clone("blend", slide.GetPath(), connect=by_operation[
            "blend"].GetAttribute("inputs:value").GetConnections()[0])


def apply(stage):
    """Authors the zero pose and the mirrored frames at the edit target."""
    import numpy
    from pxr import Gf, Sdf
    import rigexec

    limbs = _limbs(stage)
    before = {}
    for limb in limbs:
        swing = stage.GetPrimAtPath(limb["fk"][0])
        local = _np(swing.GetAttribute("rest:space").Get())
        before[limb["fk"][0]] = (
            local[:3, :3].copy(),
            swing.GetAttribute("avars:unitScaleFactor").Get() or 1.0)

    for limb in limbs:
        for key in ("ik", "pole"):
            sign = stage.GetPrimAtPath(limb[key]).GetAttribute(
                "avars:rotationSign")
            if sign.HasAuthoredValue():
                sign.Set(Gf.Vec3d(1, 1, 1))

    pairs = []
    for limb in limbs:
        if limb["side"] == "R":
            for path in [limb["girdle"]] + limb["fk"]:
                pairs.append((path.replace("/R_", "/L_"), path))
    mirrored = rigexec.mirror_control_frames(stage, pairs)
    for path in mirrored["reoriented"]:
        if any(path == limb["girdle"] for limb in limbs):
            raise RuntimeError("%s was turned: the girdles are already "
                               "mirror images" % path)
    previous_to_new = {
        Sdf.Path(p): numpy.array(q) for p, q in zip(
            mirrored["reoriented"], mirrored["previous_to_new"])}

    movers = _float_math(stage)
    _keep_default_translation_writers(stage, movers, previous_to_new)

    reports = [rigexec.set_limb_zero_pose(
        stage, limb["fk"], limb["orientation"], ik_control=limb["ik"],
        ik_effector=limb["effector"], pole_control=limb["pole"])
        for limb in limbs]
    for limb, report in zip(limbs, reports):
        _re_express_swing_writers(stage, limb, report, before[limb["fk"][0]],
                                  movers)
    return mirrored, reports


def _ensure_sublayer():
    """Lists the layer first in the body's sublayers, editing the text so the
    rest of the file keeps its bytes."""
    with open(BODY, "r", encoding="utf-8", newline="") as handle:
        text = handle.read()
    entry = "@./%s@" % LAYER_NAME
    if entry in text:
        return
    marker = "subLayers = ["
    start = text.index(marker) + len(marker)
    end = text.index("@", start)
    text = text[:start] + text[start:end] + entry + "," + text[start:end] \
        + text[end:]
    with open(BODY, "w", encoding="utf-8", newline="") as handle:
        handle.write(text)


def _open_layer():
    from pxr import Sdf
    path = os.path.join(HERE, LAYER_NAME)
    layer = Sdf.Layer.FindOrOpen(path) if os.path.exists(path) else None
    if layer is None:
        layer = Sdf.Layer.CreateNew(path)
    layer.Clear()
    layer.documentation = DOC
    layer.Save()
    return layer


# Set when a spec is created; the rest are copied one by one.
_REQUIRED_FIELDS = ("specifier", "typeName", "custom", "variability")
_PATH_LISTS = {"targetPaths": "targetPathList",
               "connectionPaths": "connectionPathList"}


def _copy_path_list(source, target):
    if source.isExplicit:
        target.explicitItems = list(source.explicitItems)
        return
    target.ClearEdits()
    for kind in ("prependedItems", "appendedItems", "deletedItems"):
        setattr(target, kind, list(getattr(source, kind)))


def copy_opinions(source, target, added=()):
    """Writes the opinions of ``source`` into ``target``, over the ones
    ``target`` holds. Only prims ``target`` already has are edited; of the
    prims ``target`` lacks, only those in ``added`` are created, with what
    is under them. An opinion on anything else belongs to a layer
    ``target`` does not hold, and is left out."""
    from pxr import Sdf
    added = [Sdf.Path(p) for p in added]
    paths = []
    source.Traverse(Sdf.Path.absoluteRootPath, paths.append)
    for path in sorted(paths, key=lambda p: p.pathElementCount):
        if path == Sdf.Path.absoluteRootPath:
            continue
        spec = source.GetObjectAtPath(path)
        existing = target.GetObjectAtPath(path)
        if isinstance(spec, Sdf.PrimSpec):
            if existing is None:
                parent = target.GetObjectAtPath(path.GetParentPath())
                if parent is None or not any(
                        path.HasPrefix(p) for p in added):
                    continue
                existing = Sdf.PrimSpec(parent, path.name, spec.specifier,
                                        spec.typeName)
            else:
                if spec.specifier == Sdf.SpecifierDef:
                    existing.specifier = Sdf.SpecifierDef
                if spec.typeName:
                    existing.typeName = spec.typeName
        elif isinstance(spec, (Sdf.AttributeSpec, Sdf.RelationshipSpec)):
            owner = target.GetObjectAtPath(path.GetPrimPath())
            if owner is None:
                continue
            if existing is None:
                if isinstance(spec, Sdf.AttributeSpec):
                    existing = Sdf.AttributeSpec(
                        owner, path.name, spec.typeName, spec.variability,
                        spec.custom)
                else:
                    existing = Sdf.RelationshipSpec(
                        owner, path.name, spec.custom, spec.variability)
        else:
            continue
        for field in spec.ListInfoKeys():
            if field in _PATH_LISTS:
                _copy_path_list(getattr(spec, _PATH_LISTS[field]),
                                getattr(existing, _PATH_LISTS[field]))
            elif field == "default":
                existing.default = spec.default
            elif field not in _REQUIRED_FIELDS:
                existing.SetInfo(field, spec.GetInfo(field))


def build():
    from pxr import Sdf, Usd

    _ensure_sublayer()
    layer = _open_layer()
    stage = Usd.Stage.Open(BODY)
    stage.SetEditTarget(layer)
    mirrored, reports = apply(stage)
    layer.Save()

    flat = Sdf.Layer.FindOrOpen(FLAT)
    copy_opinions(layer, flat, mirrored["offset_joints"])
    flat.Save()

    print("turned %s" % ", ".join(
        p.rsplit("/", 1)[1] for p in mirrored["reoriented"]))
    print("retargeted %s" % ", ".join(
        p.rsplit("/", 1)[1] for p in mirrored["retargeted_chains"]))
    print("wrote %s and %s: %d limbs" % (LAYER_NAME, os.path.basename(FLAT),
                                         len(reports)))
    return 0


if __name__ == "__main__":
    sys.exit(build())
