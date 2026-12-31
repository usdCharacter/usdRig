"""Build Biped_face_normalization.usda: the face controls' own units.

    cd <repo> && source bin/_env.sh
    "$PY" examples/biped/build_face_normalization.py

rewrites, next to this file,

    Biped_face_normalization.usda   the conversion of every face control in
                                    TABLE, as the strongest sublayer of
                                    Biped_stack.usda

Deterministic: re-running rewrites an identical file. The layer is cleared
first, so the rig is measured in rig units every time.

The layer holds everything the normalization needs and edits no other rig
layer: the conversion movers, each control's rigExec:normalization, the read
phase of every connection to a converted avar, and the limits of the
converted avars in control units, as opinions over the ones the rig layers
keep in rig units. Muting it gives the rig back in rig units.

The eyelids are measured, not listed: their factor is the one at which ten
units turn the lid forty degrees. Every other factor is a constant of the
character's control set.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
STACK = os.path.join(HERE, "Biped_stack.usda")
LAYER_NAME = "Biped_face_normalization.usda"
RIG = "/Biped/Rig"
HALF_TURN_X = (180.0, 0.0, 0.0)
NO_TURN = (0.0, 0.0, 0.0)

DOC = """The face controls' own units.

    A conversion per translation avar, and per mirrored rotation avar, of
    each face control: the animator's number is multiplied into the rig's
    units before anything reads it. The limits here are in control units,
    over the rig layers' own, which stay in rig units. Mute this layer for
    the rig in rig units. Written by build_face_normalization.py."""

# Ten units of an eyelid turn it this many degrees.
LID_UNITS = 10.0
LID_DEGREES = 40.0

# The lids' measured quantity: the prim and attribute the lid's avars:ty
# drives, per lid name without its side.
LID_MEASURES = {
    "UpLid": ("blinkUpper_%s_pivot", "face:driverRx"),
    "LoLid": ("blinkLower_%s_pivot", "face:collisionRx"),
}
LID_TURNS = {"UpLid": NO_TURN, "LoLid": HALF_TURN_X}

_TWEAKER = 0.167
_LID_TWEAKERS = (
    ["UpLid%d" % i for i in range(1, 6)]
    + ["LoLid%d" % i for i in range(1, 6)]
    + ["UpSocket%d" % i for i in range(1, 6)]
    + ["LoSocket%d" % i for i in range(1, 6)]
    + ["InLid", "OutLid", "InSocket", "OutSocket"])
_LIP_TWEAKERS = (["UpLip%d" % i for i in range(1, 4)]
                 + ["LoLip%d" % i for i in range(1, 4)] + ["OutLip"])

# Rig units per control unit on X, Y and Z, by control name without its
# side; every entry applies to the L_ and R_ control, by _sided_offset.
SIDED = {
    "Mouth": (0.3, 0.3, 2.0),
    "Brow": (0.2, 0.25, 2.0),
    "InBrow": (0.2, 0.25, 2.0),
    "MidBrow": (0.25, 0.25, 2.0),
    "BrowTense": (0.07, 0.2, 2.0),
    "UpLip": 0.25,
    "LoLip": 0.25,
    "Cheek": 0.15,
    "CheekPuff": 0.2,
    "Sneer": 0.1,
    "UpSocketLine": (0.1, 0.17, 0.17),
    "Eye": 0.17,
}
SIDED.update({name: _TWEAKER for name in _LID_TWEAKERS + _LIP_TWEAKERS})

# Controls that keep the rig's units on both sides. Only the right one's Z is
# converted.
RIG_UNITS = ("EyeSocket", "LowSocketLine", "CheekInner", "Ear", "MaskFlare",
             "Nostril")

# The center controls. M_Jaw, M_Chin and M_Mouth already stand in their
# posing frames, so only their scale is left to apply.
CENTER = {
    "M_UpLip": 0.25,
    "M_LoLip": 0.25,
    "M_Jaw": 0.21,
    "M_Chin": 0.2,
    "M_Mouth": 0.2,
    "M_LookRot": 0.17,
    "M_UpLipMid": _TWEAKER,
    "M_LoLipMid": _TWEAKER,
}

SIDES = (("L_", "l"), ("R_", "r"))

# The rig's frames mirror X and Y between the sides and not Z. These controls'
# Z is turned over, so that equal values pose both sides as mirror images.
# The lower lids share a frame turned the other way. A name added to SIDED or
# RIG_UNITS joins them; testBipedFaceMirror fails if its frames do not agree.
DEPTH_TURNED = {"R_" + name for name in SIDED if name != "Eye"}
DEPTH_TURNED.update("R_" + name for name in RIG_UNITS)
DEPTH_TURNED.update(("R_UpLid", "L_LoLid"))


def _sided_offset(name, scale, rotate):
    """The (scale, rotate) of a sided control's offset."""
    if isinstance(scale, float):
        scale = (scale,) * 3
    x, y, z = scale
    if name in DEPTH_TURNED:
        z = -z
    if name == "R_Eye":
        # Equal values turn both eyes the same way. Only the rotations turn
        # over: the scale's signs undo the half turn on the translations.
        y, z, rotate = -y, -z, HALF_TURN_X
    return (x, y, z), rotate


def _table():
    """Control name to (scale, rotate), without the measured lids."""
    table = {name: (scale, NO_TURN) for name, scale in CENTER.items()}
    for name, scale in SIDED.items():
        for prefix, _ in SIDES:
            table[prefix + name] = _sided_offset(prefix + name, scale, NO_TURN)
    for name in RIG_UNITS:
        table["R_" + name] = _sided_offset("R_" + name, 1.0, NO_TURN)
    return table


def _controls(stage, names):
    """The RigExecControl of each name under the rig, found by type."""
    from pxr import Usd
    found = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(RIG)):
        name = prim.GetName()
        if prim.GetTypeName() == "RigExecControl" and name in names:
            if name in found:
                raise RuntimeError("two controls are named %s" % name)
            found[name] = prim
    missing = sorted(set(names) - set(found))
    if missing:
        raise RuntimeError("no control named %s" % ", ".join(missing))
    return found


def _prim_named(stage, name):
    from pxr import Usd
    for prim in Usd.PrimRange(stage.GetPrimAtPath(RIG)):
        if prim.GetName() == name:
            return prim
    raise RuntimeError("no prim named %s" % name)


def _ensure_sublayer():
    """Lists the layer first in the stack's sublayers, editing the text so
    the rest of the file keeps its bytes."""
    with open(STACK, "r", encoding="utf-8", newline="") as handle:
        text = handle.read()
    entry = "@./%s@" % LAYER_NAME
    if entry in text:
        return
    marker = "subLayers = ["
    start = text.index(marker) + len(marker)
    end = text.index("@", start)
    text = text[:start] + text[start:end] + entry + "," + text[start:end] \
        + text[end:]
    with open(STACK, "w", encoding="utf-8", newline="") as handle:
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


def _calibrate_lids(stage):
    """Each lid's scale: LID_UNITS of avars:ty turn it LID_DEGREES."""
    import rigexec
    rig = rigexec.Rig(stage, RIG)
    rig.compile()
    lids = {}
    for name, (driver, attribute) in LID_MEASURES.items():
        mirrored = LID_TURNS[name] != NO_TURN
        for prefix, side in SIDES:
            control = _controls(stage, [prefix + name])[prefix + name]
            measured = "%s.%s" % (
                _prim_named(stage, driver % side).GetPath(), attribute)
            found = rigexec.calibrate_control(
                rig, control, "ty", LID_UNITS if mirrored else -LID_UNITS,
                LID_DEGREES, lambda pose: pose.moved_property(measured))
            if not found.converged or (found.factor < 0.0) != mirrored:
                raise RuntimeError("%s did not calibrate: %r"
                                   % (prefix + name, found))
            lids[prefix + name] = _sided_offset(
                prefix + name, round(abs(found.factor), 6), LID_TURNS[name])
            print("calibrated %s: %.9g (%d evaluations)" % (
                prefix + name, found.factor, found.evaluations))
    return lids


def _carry_limits(control, layer):
    """Authors the control's composed avar limits in ``layer``, where the
    normalization re-expresses them over the rig layers' own."""
    from pxr import Sdf
    import rigexec
    held = []
    for name in rigexec.normalization.CONVERTED_AVARS:
        attribute = control.GetAttribute(name)
        limits = attribute.GetCustomDataByKey("limits") if attribute else None
        if not limits:
            continue
        with Sdf.ChangeBlock():
            prim = Sdf.CreatePrimInLayer(layer, control.GetPath())
            spec = layer.GetAttributeAtPath(attribute.GetPath())
            if spec is None:
                spec = Sdf.AttributeSpec(prim, name, attribute.GetTypeName())
            spec.customData["limits"] = dict(limits)
        held.append(attribute.GetPath())
    return held


def build():
    from pxr import Usd
    import rigexec

    _ensure_sublayer()
    layer = _open_layer()
    stage = Usd.Stage.Open(STACK)
    stage.SetEditTarget(layer)

    table = _table()
    table.update(_calibrate_lids(stage))
    controls = _controls(stage, table)
    users = rigexec.avar_users(stage)

    problems = []
    for name in sorted(table):
        scale, rotate = table[name]
        control = controls[name]
        carried = set(_carry_limits(control, layer))
        edit = rigexec.set_control_normalization(
            control, scale, rotate, users=users)
        for field in ("phased", "proxies", "writers_before", "layers_after"):
            for path in getattr(edit, field):
                problems.append("%s: %s %s" % (name, field, path))
        # A rig layer's own limits stay in rig units under the carried ones.
        for identifier, path in edit.untouched:
            if path not in carried or stage.GetAttributeAtPath(
                    path).GetPropertyStack()[0].layer != layer:
                problems.append("%s: untouched %s in %s"
                                % (name, path, identifier))
        print("%-16s translate %s rotate %s: %d readers declared" % (
            name, edit.normalization.translate, edit.normalization.rotate,
            len(edit.declared)))
    if problems:
        raise RuntimeError("the normalization is not complete:\n  "
                           + "\n  ".join(problems))
    layer.Save()
    print("wrote %s: %d controls" % (LAYER_NAME, len(table)))
    return 0


if __name__ == "__main__":
    sys.exit(build())
