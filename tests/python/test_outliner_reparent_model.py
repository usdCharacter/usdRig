#!/usr/bin/env python
import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Sdf, Usd  # noqa: E402

import outlinerReparentModel as model  # noqa: E402
import rigExecUndo  # noqa: E402

_USDA = """#usda 1.0
def Xform "World" {
    def Xform "A" {
        double size = 2
        def Sphere "Ball" {}
    }
    def Xform "B" {
        def Scope "A" {}
        rel target = </World/A/Ball>
    }
}
def Xform "Loose" {}
"""


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Stage():
    layer = Sdf.Layer.CreateAnonymous("reparent.usda")
    layer.ImportFromString(_USDA)
    return Usd.Stage.Open(layer)


def _Has(stage, path):
    return bool(stage.GetPrimAtPath(path))


def TestPlan():
    stage = _Stage()
    _Check(model.TopLevel(["/World/A/Ball", "/World/A", "/Loose"]) ==
           [Sdf.Path("/Loose"), Sdf.Path("/World/A")],
           "a child of a moved prim moves with it")
    _Check(model.Plan(stage, ["/World/A/Ball"], "/") ==
           [(Sdf.Path("/World/A/Ball"), Sdf.Path("/Ball"))], "into the root")
    _Check(model.Plan(stage, ["/World/A"], "/World") == [],
           "already there is no move")
    _Check(model.Plan(stage, ["/World/A"], "/World/B") ==
           [(Sdf.Path("/World/A"), Sdf.Path("/World/B/A1"))],
           "a taken name gets a number")
    for paths, parent in ((["/World"], "/World/A"), (["/World/A"], "/World/A"),
                          (["/"], "/World"), (["/Nope"], "/World"),
                          (["/Loose"], "/Nope")):
        moves, reason = model.Check(stage, paths, parent)
        _Check(not moves and reason, "refused: %s under %s" % (paths, parent))
    moves, reason = model.Check(stage, ["/Loose"], "/World/A")
    _Check(len(moves) == 1 and not reason, "a plain move is allowed")


def TestReparentAndUndo():
    stage = _Stage()
    stack = rigExecUndo.UndoStack()
    done, problem = model.Reparent(stage, ["/World/A/Ball", "/Loose"],
                                   "/World/B", stack)
    _Check(not problem and len(done) == 2, "both moved: %r %s"
           % (done, problem))
    _Check(_Has(stage, "/World/B/Ball") and _Has(stage, "/World/B/Loose") and
           not _Has(stage, "/World/A/Ball") and not _Has(stage, "/Loose"),
           "the prims are under their new parent")
    targets = stage.GetPrimAtPath("/World/B").GetRelationship(
        "target").GetTargets()
    _Check(targets == [Sdf.Path("/World/B/Ball")],
           "the relationship follows the move: %r" % targets)
    _Check(stack.UndoText() == "Move 2 prims under /World/B",
           "one labelled step: %r" % stack.UndoText())
    stack.Undo()
    _Check(_Has(stage, "/World/A/Ball") and _Has(stage, "/Loose") and
           not _Has(stage, "/World/B/Ball"), "undo puts both back")
    _Check(stage.GetPrimAtPath("/World/B").GetRelationship(
        "target").GetTargets() == [Sdf.Path("/World/A/Ball")],
        "and the relationship")
    stack.Redo()
    _Check(_Has(stage, "/World/B/Ball") and _Has(stage, "/World/B/Loose"),
           "redo moves them again")

    done, problem = model.Reparent(stage, ["/World/B/Ball"], "/", stack)
    _Check(done == [(Sdf.Path("/World/B/Ball"), Sdf.Path("/Ball"))] and
           _Has(stage, "/Ball"), "into the root")
    _Check(stack.UndoText() == "Move Ball under the root", stack.UndoText())
    done, problem = model.Reparent(stage, ["/Ball"], "/", stack)
    _Check(done == [] and not problem, "a move to where it is does nothing")
    _Check(stack.UndoText() == "Move Ball under the root",
           "and records nothing")


def _Names(stage, path):
    return list(stage.GetPrimAtPath(path).GetAllChildrenNames())


def TestReorder():
    stage = _Stage()
    stack = rigExecUndo.UndoStack()
    done, problem, warning = model.Reorder(
        stage, ["/World/B"], "/World", "A", False, stack)
    _Check(not problem and not warning and done == [],
           "a reorder: %r %r" % (problem, warning))
    _Check(_Names(stage, "/World") == ["B", "A"], _Names(stage, "/World"))
    _Check(list(stage.GetPrimAtPath("/World").GetMetadata("primOrder")) ==
           ["B", "A"], "the order is authored as primOrder")
    _Check(stack.UndoText() == "Move B before A", stack.UndoText())
    stack.Undo()
    _Check(_Names(stage, "/World") == ["A", "B"], "undo restores the order")
    _Check(not stage.GetPrimAtPath("/World").HasMetadata("primOrder"),
           "and removes the metadata")
    stack.Redo()
    _Check(_Names(stage, "/World") == ["B", "A"], "redo")

    done, problem, warning = model.Reorder(
        stage, ["/Loose"], "/World", "B", True, stack)
    _Check(done == [(Sdf.Path("/Loose"), Sdf.Path("/World/Loose"))] and
           _Names(stage, "/World") == ["B", "Loose", "A"],
           "a reparent lands where it was dropped: %r"
           % _Names(stage, "/World"))
    stack.Undo()
    _Check(_Has(stage, "/Loose") and _Names(stage, "/World") == ["B", "A"],
           "one undo step for the move and the order")

    done, problem, warning = model.Reorder(
        stage, ["/Loose"], "/", "World", False, stack)
    _Check(_Names(stage, "/") == ["Loose", "World"],
           "root prims reorder: %r" % _Names(stage, "/"))
    moves, reason = model.CheckReorder(stage, ["/World/A"], "/World", "B",
                                       True)
    _Check(moves is None and reason == "Already there", reason)


def TestRespectPrimOrder():
    stage = _Stage()
    world = stage.GetPrimAtPath("/World")
    world.SetChildrenReorder(["B", "A"])
    children = world.GetFilteredChildren(Usd.PrimAllPrimsPredicate)
    _Check([c.GetName() for c in model.DisplayOrder(world, children, True)]
           == ["B", "A"], "respected")
    _Check([c.GetName() for c in model.DisplayOrder(world, children, False)]
           == ["A", "B"], "ignored: the authored order")


def TestMaskedOrder():
    stage = _Stage()
    stage.GetSessionLayer().GetPrimAtPath("/World") or Sdf.CreatePrimInLayer(
        stage.GetSessionLayer(), "/World")
    stage.GetSessionLayer().GetPrimAtPath("/World").SetInfo(
        "primOrder", ["A", "B"])
    stage.SetEditTarget(stage.GetRootLayer())
    done, problem, warning = model.Reorder(
        stage, ["/World/B"], "/World", "A", False, None)
    _Check("hidden by a stronger primOrder" in warning and
           stage.GetSessionLayer().identifier in warning,
           "a stronger primOrder is reported: %r" % warning)


def main():
    TestPlan()
    TestReparentAndUndo()
    TestReorder()
    TestRespectPrimOrder()
    TestMaskedOrder()
    print("test_outliner_reparent_model: OK")


if __name__ == "__main__":
    main()
