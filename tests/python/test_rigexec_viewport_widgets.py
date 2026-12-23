"""The viewport widget schema and its example, end to end from Python.

RigExecWidget prims say what to draw, what it moves with, which avars it drives
and which callback answers a drag. No host draws them yet; what this asserts is
that a host can rely on the composed stage for all of it:

  1. RigExecWidget has every guide: property RigExecControl has, with the same
     type and default, so one drawing routine serves both.
  2. In docs/examples/viewport_widgets.usda every target composes: drives name
     avars on the owning control, callbacks name callback prims, and sources
     name joints the evaluator poses.
  3. A widget's own range, default and drive ranges read, and setting a driven
     avar moves the frame the widget sits on.
  4. How the widgets were composed makes no difference: payloads, references
     and a flattened stage give the same widgets and the same frames.
  5. The widgets change no evaluated frame.

Usage:
    python test_rigexec_viewport_widgets.py [schema_resources_dir]
"""

import pathlib
import sys

# The environment bootstrap (USD site-packages, build-tree python directory,
# DLL directories) is shared with the main binding test.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from test_rigexec_python import _setup_environment  # noqa: E402

EXAMPLE = (
    pathlib.Path(__file__).resolve().parents[2]
    / "docs"
    / "examples"
    / "viewport_widgets.usda"
)
RIG = "/BallTail/Rig"
CONTROLS = ("Ball", "Ball/Tail")
JOINTS = ("Body", "Body/Tail1", "Body/Tail1/Tail2", "Body/Tail1/Tail2/Tail3")
WIDGETS = {"Ring1", "Ring2", "Ring3", "Curve", "Curl"}


def _open(edits=(), arc="payload"):
    """A private copy of the example, so edits never reach a shared layer."""
    from pxr import Sdf, Usd

    layer = Sdf.Layer.OpenAsAnonymous(str(EXAMPLE))
    for prim in ("Ball", "Ball/Tail"):
        spec = layer.GetPrimAtPath("%s/%s" % (RIG, prim))
        arcs = spec.payloadList.prependedItems
        # An anonymous layer has no directory to resolve ./ against.
        files = [str(EXAMPLE.parent / item.assetPath) for item in arcs]
        assert files, prim
        spec.payloadList.ClearEdits()
        if arc == "payload":
            spec.payloadList.prependedItems = [Sdf.Payload(f) for f in files]
        elif arc == "reference":
            found = [Sdf.Reference(f) for f in files]
            spec.referenceList.prependedItems = found
        else:
            assert arc is None, arc
    stage = Usd.Stage.Open(layer)
    # Over the example's keys: in its own layer a key would win.
    stage.SetEditTarget(stage.GetSessionLayer())
    for path, value in edits:
        assert stage.GetAttributeAtPath(path).Set(value), path
    return stage


def _frames(stage, time):
    import rigexec

    rig = rigexec.Rig(stage, RIG)
    rig.compile()
    pose = rig.evaluate(time)
    assert pose.valid, list(pose.diagnostics)
    frames = {}
    for joint in JOINTS:
        path = "%s/Joints/%s" % (RIG, joint)
        frames[path] = list(pose.joint_frame(path).to_matrix4())
    for control in CONTROLS:
        path = "%s/%s" % (RIG, control)
        frames[path] = list(pose.control_frame(path).to_matrix4())
    for path in pose.provider_paths():
        frames[path] = list(pose.provider_xform(path))
    assert len(frames) == len(JOINTS) + len(CONTROLS) + 4, sorted(frames)
    return frames


def _check_guide_parity():
    from pxr import Usd

    registry = Usd.SchemaRegistry()
    control = registry.FindConcretePrimDefinition("RigExecControl")
    widget = registry.FindConcretePrimDefinition("RigExecWidget")
    assert control and widget
    assert "RigExecWidgetAPI" in widget.GetAppliedAPISchemas()
    names = [n for n in control.GetPropertyNames() if n.startswith("guide:")]
    assert len(names) > 10, names
    for name in names:
        if control.GetRelationshipDefinition(name):
            assert widget.GetRelationshipDefinition(name), name
            continue
        theirs = control.GetAttributeDefinition(name)
        ours = widget.GetAttributeDefinition(name)
        assert ours, "RigExecWidget has no %s" % name
        for read in ("GetTypeName", "GetFallbackValue", "GetVariability"):
            expected = getattr(theirs, read)()
            assert getattr(ours, read)() == expected, (name, read)
        tokens = theirs.GetMetadata("allowedTokens")
        assert ours.GetMetadata("allowedTokens") == tokens, name


def _owner(prim):
    while prim and prim.GetTypeName() != "RigExecControl":
        prim = prim.GetParent()
    return prim


def _check_targets(stage):
    errors = [str(error) for error in stage.GetCompositionErrors()]
    assert not errors, errors
    found = {}
    for prim in stage.Traverse():
        if not prim.HasAPI("RigExecWidgetAPI"):
            continue
        found[prim.GetName()] = prim
        owner = _owner(prim)
        assert owner, prim.GetPath()
        drives = prim.GetRelationship("rigExec:widget:drives").GetTargets()
        assert drives, prim.GetPath()
        for target in drives:
            attribute = stage.GetAttributeAtPath(target)
            assert attribute and attribute.IsDefined(), target
            assert target.name.startswith("avars:"), target
            assert target.GetPrimPath() == owner.GetPath(), target
        calls = prim.GetRelationship("rigExec:widget:callbacks").GetTargets()
        assert calls, prim.GetPath()
        for target in calls:
            callback = stage.GetPrimAtPath(target)
            assert callback.GetTypeName() == "RigExecWidgetCallback", target
            assert callback.GetAttribute("rigExec:callback:ops").Get(), target
        if prim.GetTypeName() != "RigExecWidget":
            continue
        sources = prim.GetRelationship("guide:source").GetTargets()
        screen = prim.GetAttribute("rigExec:widget:space").Get() == "screen"
        assert screen != bool(sources), prim.GetPath()
        for target in sources:
            source = stage.GetPrimAtPath(target)
            assert source.GetTypeName() == "RigExecJoint", target
    assert set(found) == WIDGETS | {"Ball"}, sorted(found)
    return found


def _check_values(widgets):
    """A widget's own range, its default and a range for each drive."""

    def read(name, attribute):
        path = "rigExec:widget:" + attribute
        return widgets[name].GetAttribute(path).Get()

    drives = widgets["Curl"].GetRelationship("rigExec:widget:drives")
    ranges = [tuple(r) for r in read("Curl", "driveRanges")]
    assert ranges == [(-25, 25), (-50, 50), (-75, 75)], ranges
    assert len(ranges) == len(drives.GetTargets())
    assert tuple(read("Curl", "range")) == (-1, 1)
    assert read("Curl", "default") == 0
    # Unauthored: a (0, 1) range, the avars' own limits, and no default at
    # all, which is not a default of zero.
    for name in ("Ring1", "Ball"):
        assert tuple(read(name, "range")) == (0, 1)
        assert len(read(name, "driveRanges")) == 0
        default = widgets[name].GetAttribute("rigExec:widget:default")
        assert default and not default.HasValue(), name


def _check_drives_move_sources(widgets):
    rest = _frames(_open(), 1001)
    for name in sorted(WIDGETS):
        prim = widgets[name]
        drives = prim.GetRelationship("rigExec:widget:drives").GetTargets()
        sources = prim.GetRelationship("guide:source").GetTargets()
        if not sources:
            # Pinned to the screen: its avars turn the joints in order.
            sources = ["%s/Joints/%s" % (RIG, joint) for joint in JOINTS[1:]]
        for index, drive in enumerate(drives):
            posed = _frames(_open([(drive, 25.0)]), 1001)
            # A ring's avars share its one source; a curve has one of each.
            source = str(sources[min(index, len(sources) - 1)])
            assert posed[source] != rest[source], (name, drive, source)


def _widgets(stage):
    """Everything a host would read, by path."""
    found = {}
    for prim in stage.Traverse():
        kind = prim.GetTypeName()
        if not kind.startswith("RigExecWidget"):
            if not prim.HasAPI("RigExecWidgetAPI"):
                continue
        read = {"type": kind}
        for attribute in prim.GetAttributes():
            read[attribute.GetName()] = attribute.Get()
        for relationship in prim.GetRelationships():
            read[relationship.GetName()] = relationship.GetTargets()
        found[prim.GetPath()] = read
    return found


def _check_composition_is_not_read():
    from pxr import Usd

    expected = _widgets(_open())
    # The widgets, the ball itself, and the four callbacks they name.
    assert len(expected) == len(WIDGETS) + 1 + 4, sorted(expected)
    frames = _frames(_open(), 1012)
    flattened = Usd.Stage.Open(_open().Flatten())
    ball = flattened.GetPrimAtPath(RIG + "/Ball")
    assert not ball.HasAuthoredPayloads()
    for name, stage in (
        ("reference", _open(arc="reference")),
        ("flattened", flattened),
    ):
        assert _widgets(stage) == expected, name
        assert _frames(stage, 1012) == frames, name


def _check_no_effect():
    tail = RIG + "/Ball/Tail.avars:"
    ball = RIG + "/Ball.avars:"
    posed = [(tail + "curl2", 40.0), (tail + "sway1", -20.0)]
    posed += [(ball + "ty", 1.5), (ball + "ry", 30.0)]
    for edits in ((), posed):
        for time in (1001, 1006, 1012, 1024):
            with_widgets = _frames(_open(edits), time)
            without = _frames(_open(edits, arc=None), time)
            assert with_widgets == without, time


def main():
    plugin_dir = sys.argv[1] if len(sys.argv) > 1 else None
    _setup_environment()
    import rigexec

    rigexec.load_schema_plugin(plugin_dir)
    _check_guide_parity()
    widgets_stage = _open()
    widgets = _check_targets(widgets_stage)
    _check_values(widgets)
    _check_drives_move_sources(widgets)
    _check_composition_is_not_read()
    _check_no_effect()
    print("OK: viewport widgets read from the composed stage alone")


if __name__ == "__main__":
    main()
