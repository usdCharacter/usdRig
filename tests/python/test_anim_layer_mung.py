#!/usr/bin/env python3
"""
Offscreen Qt test for munging a layer's influence in the Animation Layers
panel: plugin/rigExecUsdview/mungLadder.py (the mung ladder, checked
against the node graph's own in plugin/usdNoodles/noodlesValues.py) and
animLayersUI.InfluenceField, driven with mouse and key events and wired to
an InfluenceScrub the way the panel wires it. A mung previews every sample
and commits once on release, as one undo step; Escape commits nothing.

Run: bin/test/run_python_tests.sh test_anim_layer_mung
Usage: test_anim_layer_mung.py [schema resources dir]
Requires: OpenUSD with Usdviewq. Prints test_anim_layer_mung: ok.
"""
import ast
import math
import os
import sys

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rigexec_test_env  # noqa: E402

rigexec_test_env.SetupPluginTest()

from pxr import Plug  # noqa: E402
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets  # noqa: E402

import animLayersUI  # noqa: E402
import mungLadder  # noqa: E402
import test_anim_layer_model as fixtures  # noqa: E402

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
_NOODLES_VALUES = os.path.join(_ROOT, "plugin", "usdNoodles",
                               "noodlesValues.py")

Qt = QtCore.Qt
_check = fixtures._Check
_close = fixtures._Close


# -- the ladder ------------------------------------------------------------

def TestLadderNumbers():
    for base, step in ((0.0, 0.01), (1.0, 0.01), (0.99, 0.001),
                       (0.5, 0.001), (0.05, 1e-4), (1e-9, 0.01),
                       (100.0, 1.0), (-250.0, 1.0), (1e9, 1e3)):
        _check(_close(mungLadder.Step(base), step, 1e-12),
               "Step(%g) is %g, not %g" % (base, mungLadder.Step(base), step))
    _check(mungLadder.Step(0.5, integer=True) == 1.0, "integers step 1")
    _check(mungLadder.Step("nope") == 0.01, "a non-number starts at 0.01")
    _check(mungLadder.Multiplier() == 1.0, "no modifier")
    _check(mungLadder.Multiplier(shift=True) == 10.0, "Shift x10")
    _check(_close(mungLadder.Multiplier(ctrl=True), 0.1), "Ctrl x0.1")
    _check(_close(mungLadder.Multiplier(True, True), 1.0), "both x1")


def _NoodlesLadder():
    """ladder_step and mung_multiplier, lifted out of noodlesValues.py.
    Importing the module would load the usdNoodles plugin and its editor;
    the two functions are plain arithmetic."""
    with open(_NOODLES_VALUES) as source:
        tree = ast.parse(source.read())
    wanted = [node for node in tree.body
              if isinstance(node, ast.FunctionDef)
              and node.name in ("ladder_step", "mung_multiplier")]
    _check(len(wanted) == 2, "noodlesValues.py still defines the ladder")
    names = {"math": math, "SCALAR_INT": frozenset(("int",)),
             "VEC_INT": frozenset()}
    exec(compile(ast.Module(body=wanted, type_ignores=[]), _NOODLES_VALUES,
                 "exec"), names)
    return names["ladder_step"], names["mung_multiplier"]


def TestLadderMatchesNodeGraph():
    ladderStep, mungMultiplier = _NoodlesLadder()
    for base in (0.0, 1e-7, 0.003, 0.05, 0.25, 0.5, 0.999, 1.0, 3.7, 42.0,
                 999.0, 1e5, 1e12, -0.5, -64.0):
        _check(mungLadder.Step(base) == ladderStep(base, "double"),
               "the panels step like the node graph at %g" % base)
    _check(mungLadder.Step(3.7, integer=True) == ladderStep(3.7, "int"),
           "and integers too")
    for shift in (False, True):
        for ctrl in (False, True):
            _check(mungLadder.Multiplier(shift, ctrl)
                   == mungMultiplier(shift, ctrl),
                   "and the modifiers (shift=%s ctrl=%s)" % (shift, ctrl))


def TestMungThresholdAndClamp():
    mung = mungLadder.Mung(0.5, lo=0.0, hi=1.0)
    _check(mung.Move(2.9) is None and not mung.active,
           "under the threshold the press is still a click")
    _check(_close(mung.Move(-3.0), 0.497), "at the threshold it munges")
    _check(_close(mung.Move(100.0), 0.6), "0.001 per pixel near 0.5")
    _check(_close(mung.Move(100.0, shift=True), 1.0),
           "Shift x10, clamped at 1")
    _check(_close(mung.Move(-100.0, shift=True), 0.0), "and at 0")
    _check(_close(mung.Move(0.0), 0.5),
           "back at the press, back at the start; no threshold once started")
    _check(mung.Readout() == "x0.001 /px" and
           mung.Readout(shift=True) == "x0.01 /px", "the readout")


# -- the field -------------------------------------------------------------

def _App():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


class _Recorder(object):
    def __init__(self, field):
        self.events = []
        field.mungStarted.connect(lambda: self.events.append("started"))
        field.munged.connect(lambda v: self.events.append(round(v, 6)))
        field.mungFinished.connect(lambda: self.events.append("finished"))
        field.mungCancelled.connect(lambda: self.events.append("cancelled"))
        field.typed.connect(lambda v: self.events.append(("typed",
                                                          round(v, 6))))


def _Mouse(field, kind, x, button, buttons, modifiers=Qt.NoModifier):
    local = QtCore.QPointF(x, 5.0)
    screen = QtCore.QPointF(field.mapToGlobal(QtCore.QPoint(int(x), 5)))
    event = QtGui.QMouseEvent(kind, local, screen, button, buttons, modifiers)
    QtWidgets.QApplication.sendEvent(field, event)


def _Press(field, x):
    _Mouse(field, QtCore.QEvent.MouseButtonPress, x, Qt.LeftButton,
           Qt.LeftButton)


def _Drag(field, x, modifiers=Qt.NoModifier):
    _Mouse(field, QtCore.QEvent.MouseMove, x, Qt.NoButton, Qt.LeftButton,
           modifiers)


def _Release(field, x):
    _Mouse(field, QtCore.QEvent.MouseButtonRelease, x, Qt.LeftButton,
           Qt.NoButton)


def _Key(field, key, modifiers=Qt.NoModifier):
    QtWidgets.QApplication.sendEvent(
        field, QtGui.QKeyEvent(QtCore.QEvent.KeyPress, key, modifiers))


def TestFieldMunges():
    _App()
    field = animLayersUI.InfluenceField(0.5)
    seen = _Recorder(field)
    _Press(field, 50)
    _Drag(field, 52)
    _check(seen.events == [] and not field.IsMunging(),
           "two pixels is not a mung yet")
    _Drag(field, 150)
    _check(seen.events == ["started", 0.6] and field.IsMunging(),
           "past the threshold it starts and munges: %s" % seen.events)
    _check(field.text() == "0.600", "the field shows the value")
    _Drag(field, 150, Qt.ShiftModifier)
    _Drag(field, 50, Qt.ControlModifier)
    _check(seen.events[2:] == [1.0, 0.5],
           "Shift x10 clamps at 1, Ctrl x0.1 is fine: %s" % seen.events)
    _Drag(field, 40)
    _Release(field, 40)
    _check(seen.events[4:] == [0.49, "finished"] and not field.IsMunging(),
           "release finishes the mung once: %s" % seen.events)
    _check(_close(field.Value(), 0.49), "and keeps the value")


def TestFieldClickIsNotAMung():
    _App()
    field = animLayersUI.InfluenceField(0.25)
    seen = _Recorder(field)
    _Press(field, 30)
    _Drag(field, 31)
    _Release(field, 31)
    _check(seen.events == [] and field.Value() == 0.25,
           "a click edits the text and changes nothing")


def TestFieldEscapeCancels():
    _App()
    field = animLayersUI.InfluenceField(0.5)
    seen = _Recorder(field)
    _Press(field, 50)
    _Drag(field, 150)
    _Key(field, Qt.Key_Escape)
    _check(seen.events == ["started", 0.6, "cancelled"],
           "Escape cancels the mung: %s" % seen.events)
    _check(field.Value() == 0.5 and field.text() == "0.500",
           "and puts the starting value back")
    _Drag(field, 200)
    _Release(field, 200)
    _check(seen.events[3:] == [], "the rest of that drag is ignored")


def TestFieldTyped():
    _App()
    field = animLayersUI.InfluenceField(0.5, keyed=True)
    seen = _Recorder(field)
    _check(field.text() == "◆ 0.500", "a keyed influence shows the key")
    field.setText("◆ 0.25")
    field.editingFinished.emit()
    field.setText("1.7")
    field.editingFinished.emit()
    field.setText("one")
    field.editingFinished.emit()
    _check(seen.events == [("typed", 0.25), ("typed", 1.0)],
           "typed values are parsed and clamped: %s" % seen.events)
    _check(field.text() == "◆ 1.000", "text that is no number reverts")
    field.editingFinished.emit()
    _check(len(seen.events) == 2, "an unchanged value is not sent again")


def TestFieldNudges():
    _App()
    field = animLayersUI.InfluenceField(0.5)
    seen = _Recorder(field)
    _Key(field, Qt.Key_Up)
    _Key(field, Qt.Key_Down, Qt.ShiftModifier)
    _check(seen.events == [0.501, 0.491],
           "the arrow keys step one rung: %s" % seen.events)
    field = animLayersUI.InfluenceField(1.0)
    seen = _Recorder(field)
    _Key(field, Qt.Key_Up)
    _check(seen.events == [], "already at 1: nothing to send")


# -- the field and the scrub, wired as the panel wires them -----------------

def _Wired(stack, key, value):
    host = fixtures._ScrubHost()
    field = animLayersUI.InfluenceField(value)
    field.mungStarted.connect(host.scrub.Flush)
    field.munged.connect(lambda v: host.scrub.Set(stack, key, v))
    field.mungFinished.connect(host.scrub.Flush)
    field.mungCancelled.connect(host.scrub.Cancel)
    field.typed.connect(lambda v: host.scrub.Set(stack, key, v))
    field.editingFinished.connect(host.scrub.Flush)
    return host, field


def TestMungCommitsOnce():
    _App()
    stage, stack, fix = fixtures._ScrubStage()
    host, field = _Wired(stack, fix, 1.0)
    _Press(field, 100)
    for x in (90, 80, 70, 50):
        _Drag(field, x)
    _check(len(host.pushes) == 4 and
           set(host.pushes[-1].values()) == {0.5},
           "every sample previews (0.01 per pixel near 1): %s"
           % host.pushes)
    _check(_close(fixtures._Influence(stage, fix), 1.0) and
           not host.undo.CanUndo(), "nothing is authored during the mung")
    _Release(field, 50)
    _check(_close(fixtures._Influence(stage, fix), 0.5),
           "release commits the last value")
    _check(len(host.undo._undo) == 1 and
           host.undo.UndoText() == "Set influence", "as one undo step")
    _check(host.ends == [False], "the commit publishes, not the preview")
    host.FireTimers()
    _check(len(host.undo._undo) == 1, "the scrub's timers commit nothing more")
    host.undo.Undo()
    _check(_close(fixtures._Influence(stage, fix), 1.0),
           "undo takes the whole mung back")


def TestMungCancelLeavesTheStage():
    _App()
    stage, stack, fix = fixtures._ScrubStage()
    host, field = _Wired(stack, fix, 1.0)
    _Press(field, 100)
    _Drag(field, 40)
    _Key(field, Qt.Key_Escape)
    _Release(field, 40)
    host.FireTimers()
    _check(_close(fixtures._Influence(stage, fix), 1.0) and
           not host.undo.CanUndo(), "a cancelled mung authors nothing")
    _check(host.ends == [True], "and puts the authored rig back on screen")


def TestTypedValueCommits():
    _App()
    stage, stack, fix = fixtures._ScrubStage()
    host, field = _Wired(stack, fix, 1.0)
    field.setText("0.3")
    field.editingFinished.emit()
    _check(_close(fixtures._Influence(stage, fix), 0.3) and
           len(host.undo._undo) == 1, "a typed value commits once")


def main():
    if len(sys.argv) > 1:
        Plug.Registry().RegisterPlugins(sys.argv[1])
    for name, test in sorted(globals().items()):
        if name.startswith("Test") and callable(test):
            test()
            print("  ok: %s" % name)
    print("test_anim_layer_mung: ok")


if __name__ == "__main__":
    main()
