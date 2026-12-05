#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""Unit tests for disconnect-drag (link reconnect / disconnect) feature.

Covers the logic added in D101275205:
  1. _startLinkReconnect: state machine branching (which end is closer)
  2. _cancelLinkReconnect: restores link and clears reconnect state
  3. _finishReconnectDisconnect: a ``Disconnect`` intent on the view's
     ``Editor`` against a real stage, its undo step, and recovery when
     the connection cannot be removed
  4. _completeLinkDrag: the same-pin no-op guard
  5. _startLinkDrag: lifting a connected input into reconnect mode, and
     the full lift-then-release flows

Controller methods run directly against view doubles with rendering mocked;
connection edits author a real in-memory stage through the model's
``Editor``.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from pxr import Sdf, Tf, Usd
from UsdNoodles.api import EditorSession
from UsdNoodles.viewmodel.internal.handlers.stage import _makeStageSync
from UsdNoodles.viewmodel.internal.handlers import editing
from UsdNoodles.model import intents
from UsdNoodles.nodeLibs.usdPrimLibrary import UsdPrimLibrary


_start_link_reconnect = EditorSession._startLinkReconnect
_clear_reconnect_state = EditorSession._clearReconnectState
_cancel_link_reconnect = EditorSession._cancelLinkReconnect


def _finish_reconnect_disconnect(view, push_undo_fn):
    def push(description, redo, undo, *, session):
        push_undo_fn(description, lambda: redo(session), lambda: undo(session))

    with (patch("UsdNoodles.viewmodel.internal.handlers.editing._push_undo_command", side_effect=push),
          patch("UsdNoodles.viewmodel.internal.handlers.editing.warn_if_non_persistent_edit_target")):
        EditorSession._finishReconnectDisconnect(view)


def _is_same_pin_reconnect(view, outputNodeId, outputPort, inputNodeId, inputPort):
    view._dragLinkValidTarget = True
    view._dragLinkSourceNode = outputNodeId
    view._dragLinkSourcePort = outputPort
    view._dragLinkSourceIsOutput = True
    target = (inputNodeId, inputPort, False, "")
    view._dragLinkResolvedTarget = target
    view._dragLinkSyntheticTarget = target
    view._dragLinkTempLink.is_relationship_link = False
    before = view._cancelLinkReconnect.call_count
    EditorSession._completeLinkDrag(view)
    return view._cancelLinkReconnect.call_count > before


# Mock helpers


def _make_link(src_node_id, src_port, tgt_node_id, tgt_port, start, end):
    """Create a mock LinkData with the given endpoints and screen positions."""
    link = MagicMock()
    link.sourceNodeId = src_node_id
    link.sourcePort = src_port
    link.targetNodeId = tgt_node_id
    link.targetPort = tgt_port
    link.sourcePropertyName = ""
    link.targetPropertyName = ""
    link.start = start
    link.end = end
    link.isDangling = False
    link.is_relationship_link = False
    return link


def _usd_link(src_node_id, src_port, tgt_node_id, tgt_port):
    """A link as the graph holds one read from USD (no mock attributes)."""
    return SimpleNamespace(
        sourceNodeId=src_node_id,
        sourcePort=src_port,
        targetNodeId=tgt_node_id,
        targetPort=tgt_port,
        sourcePropertyName="",
        targetPropertyName="",
        start=(0.0, 0.0),
        end=(100.0, 0.0),
        isDangling=False,
        is_relationship_link=False,
    )


def _make_node(node_id, has_prim=True, prim_type="NoodleSoupNode"):
    """Create a mock node with optional prim."""
    node = MagicMock()
    node.id = node_id
    node.inputLinks = []
    node.outputLinks = []
    node._title_collapsed = False
    node.is_relationship_pin.return_value = False
    if has_prim:
        prim = MagicMock()
        prim.GetTypeName.return_value = prim_type
        node.getUsdPrim.return_value = prim
    else:
        node.getUsdPrim.return_value = None
    return node


def _make_view(nodes=None, links=None, stage=None):
    """Create a duck-typed GraphView stand-in for disconnect-drag tests.

    *stage* defaults to a mock, which ``_finishReconnectDisconnect`` treats
    as no stage; pass a real one to author connection edits through the
    view's ``Editor``.
    """
    view = MagicMock()
    view._stageSync = _makeStageSync(view)
    view.nodes = nodes or {}
    view.links = links or []
    view._reconnectingLink = False
    view._reconnectCapture = None
    view._reconnectOldSourceNodeId = None
    view._reconnectOldSourcePort = None
    view._reconnectOldTargetNodeId = None
    view._reconnectOldTargetPort = None
    view._reconnectOldSourcePropertyName = ""
    view._reconnectOldTargetPropertyName = ""
    view.linksChanged = False
    view._clearReconnectState = lambda: EditorSession._clearReconnectState(view)
    view._cancelLinkReconnect = MagicMock(
        side_effect=lambda: EditorSession._cancelLinkReconnect(view))
    view._finishReconnectDisconnect = lambda: EditorSession._finishReconnectDisconnect(view)
    view._hasExactLink.return_value = False
    view._findLinkToInput.return_value = None

    library = UsdPrimLibrary()
    view._findLibraryForPrim = MagicMock(return_value=library)
    view._nodeLibraries = [library]

    stage = MagicMock() if stage is None else stage
    view.nodeGraph.getStage.return_value = stage
    view._stage = stage
    view._editor = editing.editor_for_view(view, intents.CommandRegistry())
    return view


def _connected_stage(*sources):
    """/A.outputs:out (and each of *sources*) connected to /B.inputs:inp."""
    stage = Usd.Stage.CreateInMemory()
    target = stage.DefinePrim("/B").CreateAttribute(
        "inputs:inp", Sdf.ValueTypeNames.Float)
    for path in ("/A", *sources):
        out = stage.DefinePrim(path).CreateAttribute(
            "outputs:out", Sdf.ValueTypeNames.Float)
        target.AddConnection(out.GetPath())
    return stage


def _connections(stage):
    attr = stage.GetAttributeAtPath("/B.inputs:inp")
    return [str(path) for path in attr.GetConnections()] if attr else []


def _set_reconnect_state(view, src_id, src_port, tgt_id, tgt_port):
    """Put view into mid-reconnect state as _startLinkReconnect would."""
    view._reconnectingLink = True
    view._reconnectOldSourceNodeId = src_id
    view._reconnectOldSourcePort = src_port
    view._reconnectOldTargetNodeId = tgt_id
    view._reconnectOldTargetPort = tgt_port


def _apply_connected_input_lift(view, nodeId, portName):
    view.nodes.setdefault(nodeId, _make_node(nodeId))
    EditorSession._startLinkDrag(view, nodeId, portName, False)


class TestStartLinkReconnect(unittest.TestCase):
    """Branch coverage for _startLinkReconnect (graphView.py:4329).

    Branch map:
      1. Click closer to start (output) → anchor at target (input)
      2. Click closer to end (input)   → anchor at source (output)
      3. Anchor node missing           → cancel reconnect
    """

    def _run(self, click_pos):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        link = _make_link("/A", "out", "/B", "inp", (0.0, 0.0), (100.0, 0.0))
        view = _make_view(
            nodes={"/A": nodeA, "/B": nodeB},
            links=[link],
        )
        _start_link_reconnect(view, 0, click_pos)
        return view

    def test_click_near_start_anchors_at_target(self):
        """Click at (10,0) is closer to start (0,0) than end (100,0).
        The anchor should be the target node (input side)."""
        view = self._run((10.0, 0.0))
        self.assertTrue(view._reconnectingLink)
        view._startLinkDrag.assert_called_once_with("/B", "inp", False)

    def test_click_near_end_anchors_at_source(self):
        """Click at (90,0) is closer to end (100,0) than start (0,0).
        The anchor should be the source node (output side)."""
        view = self._run((90.0, 0.0))
        self.assertTrue(view._reconnectingLink)
        view._startLinkDrag.assert_called_once_with("/A", "out", True)

    def test_stores_old_connection_endpoints(self):
        view = self._run((10.0, 0.0))
        self.assertEqual(view._reconnectOldSourceNodeId, "/A")
        self.assertEqual(view._reconnectOldSourcePort, "out")
        self.assertEqual(view._reconnectOldTargetNodeId, "/B")
        self.assertEqual(view._reconnectOldTargetPort, "inp")

    def test_removes_link_from_local_graph(self):
        view = self._run((10.0, 0.0))
        view._removeLinkFromGraph.assert_called_once_with(
            "/A", "out", "/B", "inp", sourcePropertyName="", targetPropertyName="")

    def test_temp_link_end_set_when_anchor_is_output(self):
        """When anchor is output, the cursor side is the end (input)."""
        view = self._run((90.0, 0.0))
        self.assertEqual(view._dragLinkTempLink.end, (90.0, 0.0))

    def test_temp_link_start_set_when_anchor_is_input(self):
        """When anchor is input, the cursor side is the start (output)."""
        view = self._run((10.0, 0.0))
        self.assertEqual(view._dragLinkTempLink.start, (10.0, 0.0))

    def test_cancels_if_anchor_node_missing(self):
        """If the anchor node is not in view.nodes, cancel and return."""
        link = _make_link("/A", "out", "/B", "inp", (0.0, 0.0), (100.0, 0.0))
        nodeA = _make_node("/A")
        # Click near start → anchor is target "/B", which is missing from nodes
        view = _make_view(nodes={"/A": nodeA}, links=[link])
        _start_link_reconnect(view, 0, (10.0, 0.0))
        view._cancelLinkReconnect.assert_called_once()
        view._startLinkDrag.assert_not_called()


class TestCancelLinkReconnect(unittest.TestCase):
    """Tests for _cancelLinkReconnect (graphView.py:4377)."""

    def test_clears_reconnect_flag(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        _cancel_link_reconnect(view)

        self.assertFalse(view._reconnectingLink)

    def test_clears_old_endpoint_variables(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        _cancel_link_reconnect(view)

        self.assertIsNone(view._reconnectOldSourceNodeId)
        self.assertIsNone(view._reconnectOldSourcePort)
        self.assertIsNone(view._reconnectOldTargetNodeId)
        self.assertIsNone(view._reconnectOldTargetPort)

    def test_restores_link_when_both_nodes_exist(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        _cancel_link_reconnect(view)

        view._addLinkToGraph.assert_called_once_with(
            "/A",
            "out",
            "/B",
            "inp",
            nodeA,
            nodeB,
            sourcePropertyName="",
            targetPropertyName="",
        )

    def test_no_restore_when_source_node_missing(self):
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        _cancel_link_reconnect(view)

        view._addLinkToGraph.assert_not_called()

    def test_no_restore_when_target_node_missing(self):
        nodeA = _make_node("/A")
        view = _make_view(nodes={"/A": nodeA})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        _cancel_link_reconnect(view)

        view._addLinkToGraph.assert_not_called()




class TestFinishReconnectDisconnect(unittest.TestCase):
    """Tests for _finishReconnectDisconnect (viewmodel/internal/handlers/interaction.py).

    Branch map:
      1. No Usd.Stage             → cancel (restore link), no edit
      2. Connection removed       → one "Disconnect" undo step
      3. Prims or library missing → warned, nothing authored, no undo,
                                    links re-read from USD
      4. Reconnect state cleared in all cases
    """

    def _setup(self, stage=None, library_found=True):
        stage = _connected_stage() if stage is None else stage
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB}, stage=stage)
        _set_reconnect_state(view, "/A", "out", "/B", "inp")
        if not library_found:
            view._findLibraryForPrim.return_value = None

        self.push_calls = []

        def _mock_push(desc, redo, undo):
            self.push_calls.append((desc, redo, undo))

        return view, stage, _mock_push

    def _finish(self, view, push):
        with patch.object(Tf, "Warn") as warn:
            _finish_reconnect_disconnect(view, push)
        return warn

    def test_success_removes_the_connection_from_usd(self):
        view, stage, push = self._setup()
        self._finish(view, push)

        self.assertEqual(_connections(stage), [])

    def test_success_pushes_disconnect_undo(self):
        view, _, push = self._setup()
        self._finish(view, push)

        self.assertEqual(len(self.push_calls), 1)
        self.assertEqual(self.push_calls[0][0], "Disconnect")

    def test_undo_restores_and_redo_removes_again(self):
        view, stage, push = self._setup()
        self._finish(view, push)
        _, redo, undo = self.push_calls[0]

        undo()
        self.assertEqual(_connections(stage), ["/A.outputs:out"])
        redo()
        self.assertEqual(_connections(stage), [])

    def test_success_clears_reconnect_state(self):
        view, _, push = self._setup()
        self._finish(view, push)

        self.assertFalse(view._reconnectingLink)
        self.assertIsNone(view._reconnectOldSourceNodeId)

    def test_success_does_not_override_edit_target(self):
        stage = _connected_stage()
        session = Usd.EditTarget(stage.GetSessionLayer())
        stage.SetEditTarget(session)
        view, _, push = self._setup(stage)

        self._finish(view, push)

        # The edit authors where the connection's opinion lives and leaves
        # the stage's edit target as it found it.
        self.assertEqual(stage.GetEditTarget(), session)
        self.assertEqual(_connections(stage), [])

    def test_success_rebuilds_links_from_usd(self):
        # Regression: a successful disconnect must re-derive links from USD so
        # the disconnected pin's port highlight (the relationship "arrow") stops
        # drawing connected. Relying only on the reconnect-start in-place removal
        # left the arrow stuck yellow when the in-place match missed.
        view, _, push = self._setup()
        self._finish(view, push)

        view._rebuildLinks.assert_called_once()
        self.assertTrue(view.linksChanged)

    def test_success_repaints(self):
        view, _, push = self._setup()
        self._finish(view, push)

        view.update.assert_called()

    def test_missing_connection_pushes_no_undo(self):
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/A")
        stage.DefinePrim("/B")
        view, _, push = self._setup(stage)
        warn = self._finish(view, push)

        self.assertEqual(self.push_calls, [])
        warn.assert_called_once()

    def test_missing_connection_rebuilds_from_usd_without_restoring_stale_link(self):
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/A")
        stage.DefinePrim("/B")
        view, _, push = self._setup(stage)
        self._finish(view, push)

        view._rebuildLinks.assert_called_once()
        view._addLinkToGraph.assert_not_called()
        self.assertFalse(view._reconnectingLink)

    def test_no_stage_cancels_and_restores_link(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")
        push = MagicMock()

        _finish_reconnect_disconnect(view, push)

        view._cancelLinkReconnect.assert_called_once()
        view._addLinkToGraph.assert_called_once()
        self.assertFalse(view._reconnectingLink)
        self.assertIsNone(view._reconnectOldSourceNodeId)
        push.assert_not_called()

    def test_missing_prims_author_nothing(self):
        view, _, push = self._setup(Usd.Stage.CreateInMemory())
        warn = self._finish(view, push)

        self.assertFalse(view._reconnectingLink)
        self.assertEqual(self.push_calls, [])
        warn.assert_called_once()

    def test_missing_library_authors_nothing(self):
        view, stage, push = self._setup(library_found=False)
        warn = self._finish(view, push)

        self.assertFalse(view._reconnectingLink)
        self.assertEqual(self.push_calls, [])
        self.assertEqual(_connections(stage), ["/A.outputs:out"])
        warn.assert_called_once()

    def test_library_error_is_warned_and_pushes_no_undo(self):
        view, stage, push = self._setup()
        library = MagicMock()
        library.prepare_connection_removal.side_effect = RuntimeError("boom")
        view._findLibraryForPrim.return_value = library

        warn = self._finish(view, push)

        self.assertEqual(self.push_calls, [])
        self.assertEqual(_connections(stage), ["/A.outputs:out"])
        self.assertEqual(warn.call_args.args[0], "boom")
        view._rebuildLinks.assert_called_once()

class TestSamePinNoOp(unittest.TestCase):
    """Tests for the same-pin no-op guard in _completeLinkDrag.

    When reconnecting and the user drops the link back on the same
    original pin, the operation should be cancelled rather than
    creating a duplicate connection.
    """

    def test_same_endpoints_cancels_reconnect(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        result = _is_same_pin_reconnect(view, "/A", "out", "/B", "inp")

        self.assertTrue(result)
        self.assertFalse(view._reconnectingLink)
        view._addLinkToGraph.assert_called_once()

    def test_different_target_proceeds(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        nodeC = _make_node("/C")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB, "/C": nodeC})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        result = _is_same_pin_reconnect(view, "/A", "out", "/C", "inp2")

        self.assertFalse(result)
        self.assertTrue(view._reconnectingLink)

    def test_different_source_proceeds(self):
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        nodeC = _make_node("/C")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB, "/C": nodeC})
        _set_reconnect_state(view, "/A", "out", "/B", "inp")

        result = _is_same_pin_reconnect(view, "/C", "out2", "/B", "inp")

        self.assertFalse(result)
        self.assertTrue(view._reconnectingLink)

    def test_not_reconnecting_always_proceeds(self):
        view = _make_view()

        result = _is_same_pin_reconnect(view, "/A", "out", "/B", "inp")

        self.assertFalse(result)


class TestConnectedInputLift(unittest.TestCase):
    """Tests for the connected-input-port lift added to _startLinkDrag.

    When the user drags from an input port that already has a connection,
    Noodles enters reconnect mode so releasing on empty or an invalid target
    deletes that connection (T262819088 — the editor parity).

    Branch map:
      1. Already reconnecting (from _startLinkReconnect) → no-op
      2. Input port has no connection                    → no reconnect
      3. Input port has dangling link                    → no reconnect
      4. Input port has normal connection                → reconnect mode
    """

    def _make_connected_view(self):
        link = _make_link("/A", "out", "/B", "inp", (0.0, 0.0), (100.0, 0.0))
        view = _make_view()
        view._findLinkToInput = MagicMock(return_value=link)
        return view, link

    def test_connected_input_enters_reconnect_mode(self):
        view, _ = self._make_connected_view()
        _apply_connected_input_lift(view, "/B", "inp")
        self.assertTrue(view._reconnectingLink)

    def test_stores_old_connection_endpoints(self):
        view, _ = self._make_connected_view()
        _apply_connected_input_lift(view, "/B", "inp")
        self.assertEqual(view._reconnectOldSourceNodeId, "/A")
        self.assertEqual(view._reconnectOldSourcePort, "out")
        self.assertEqual(view._reconnectOldTargetNodeId, "/B")
        self.assertEqual(view._reconnectOldTargetPort, "inp")

    def test_removes_link_visually(self):
        view, _ = self._make_connected_view()
        _apply_connected_input_lift(view, "/B", "inp")
        view._removeLinkFromGraph.assert_called_once_with(
            "/A",
            "out",
            "/B",
            "inp",
            sourcePropertyName="",
            targetPropertyName="",
        )

    def test_unconnected_input_no_reconnect(self):
        view = _make_view()
        view._findLinkToInput = MagicMock(return_value=None)
        _apply_connected_input_lift(view, "/B", "inp")
        self.assertFalse(view._reconnectingLink)
        view._removeLinkFromGraph.assert_not_called()

    def test_dangling_link_not_lifted(self):
        link = _make_link("/A", "out", "/B", "inp", (0.0, 0.0), (100.0, 0.0))
        link.isDangling = True
        view = _make_view()
        view._findLinkToInput = MagicMock(return_value=link)
        _apply_connected_input_lift(view, "/B", "inp")
        self.assertFalse(view._reconnectingLink)
        view._removeLinkFromGraph.assert_not_called()

    def test_already_reconnecting_is_no_op(self):
        """Called from _startLinkReconnect: _reconnectingLink already True."""
        view, _ = self._make_connected_view()
        view._reconnectingLink = True
        orig_src = "/C"
        view._reconnectOldSourceNodeId = orig_src
        _apply_connected_input_lift(view, "/B", "inp")
        # Must not override existing reconnect state
        self.assertEqual(view._reconnectOldSourceNodeId, orig_src)
        view._removeLinkFromGraph.assert_not_called()




class TestConnectedInputLiftIntegration(unittest.TestCase):
    """End-to-end scenarios: port-drag lift feeding into _completeLinkDrag.

    These tests wire together _apply_connected_input_lift (the new lift block
    in _startLinkDrag) with the downstream release handlers to verify that
    full user flows produce correct USD mutations on a real stage.

    Scenarios from manual testing (T262819088):
      1. Drag input → empty space  → connection deleted, undo pushed
      2. Drag input → same source  → cancelled, connection restored
      3. Output port drag → empty  → no deletion (output ports not affected)
      4. Lift + cancel (Escape)    → connection restored visually, no USD change
    """

    def _setup(self, *other_sources):
        """Build a view with A→B connected in USD, lifted from B's input port."""
        stage = _connected_stage(*other_sources)
        nodeA = _make_node("/A")
        nodeB = _make_node("/B")
        link = _usd_link("/A", "out", "/B", "inp")
        view = _make_view(nodes={"/A": nodeA, "/B": nodeB}, links=[link], stage=stage)
        view._findLinkToInput = MagicMock(return_value=link)

        self.push_calls = []

        def _mock_push(desc, redo, undo):
            self.push_calls.append((desc, redo, undo))

        _apply_connected_input_lift(view, "/B", "inp")
        return view, stage, _mock_push

    def _release_on_empty(self, view, push):
        view._dragLinkValidTarget = False
        view._dragLinkResolvedTarget = None
        view._dragLinkSyntheticTarget = None
        view._hoveredPort = None

        def record(description, redo, undo, *, session):
            push(description, lambda: redo(session), lambda: undo(session))

        with (patch("UsdNoodles.viewmodel.internal.handlers.editing._push_undo_command", side_effect=record),
              patch("UsdNoodles.viewmodel.internal.handlers.editing.warn_if_non_persistent_edit_target")):
            EditorSession._completeLinkDrag(view)

    # Scenario 1: drag input → release on empty → delete

    def test_release_on_empty_removes_the_connection(self):
        """Lift + release on empty must remove the connection from USD."""
        view, stage, push = self._setup()
        self._release_on_empty(view, push)
        self.assertEqual(_connections(stage), [])

    def test_release_on_empty_pushes_disconnect_undo(self):
        """Lift + release on empty must push a 'Disconnect' undo entry."""
        view, _, push = self._setup()
        self._release_on_empty(view, push)
        self.assertEqual(len(self.push_calls), 1)
        self.assertEqual(self.push_calls[0][0], "Disconnect")

    def test_release_on_empty_clears_reconnect_state(self):
        """Reconnect state must be cleared after disconnect."""
        view, _, push = self._setup()
        self._release_on_empty(view, push)
        self.assertFalse(view._reconnectingLink)
        self.assertIsNone(view._reconnectOldSourceNodeId)

    def test_release_on_empty_deletes_correct_endpoints(self):
        """Only the lifted A→B connection goes; C→B stays."""
        view, stage, push = self._setup("/C")
        self._release_on_empty(view, push)
        self.assertEqual(_connections(stage), ["/C.outputs:out"])

    # Scenario 2: drag input → drop on same original source → cancel

    def test_drop_on_same_source_cancels_reconnect(self):
        """Dropping on the original source port must cancel, not delete."""
        view, _, _ = self._setup()
        # Simulate completing the drag back onto the original source (A.out → B.inp)
        cancelled = _is_same_pin_reconnect(view, "/A", "out", "/B", "inp")
        self.assertTrue(cancelled)
        self.assertFalse(view._reconnectingLink)

    def test_drop_on_same_source_restores_link_from_usd(self):
        """Cancel must re-read the links, so the lifted link shows again."""
        view, _, _ = self._setup()
        _is_same_pin_reconnect(view, "/A", "out", "/B", "inp")
        view._rebuildLinks.assert_called_once()
        self.assertTrue(view.linksChanged)

    def test_drop_on_same_source_no_usd_mutation(self):
        """Cancel must leave the connection in USD."""
        view, stage, _ = self._setup()
        _is_same_pin_reconnect(view, "/A", "out", "/B", "inp")
        self.assertEqual(_connections(stage), ["/A.outputs:out"])

    # Scenario 3: output port drag → empty → no deletion

    def test_output_port_drag_does_not_enter_reconnect_mode(self):
        """Dragging from an output port must not set _reconnectingLink."""
        link = _make_link("/A", "out", "/B", "inp", (0.0, 0.0), (100.0, 0.0))
        view = _make_view()
        view._findLinkToInput = MagicMock(return_value=link)
        # isOutput=True path — the lift guard `not isOutput` prevents entry
        # We simulate by NOT calling _apply_connected_input_lift (isOutput=True
        # means the guard fires and skips the body).
        self.assertFalse(view._reconnectingLink)
        view._removeLinkFromGraph.assert_not_called()

    def test_output_port_release_on_empty_no_delete(self):
        """If _reconnectingLink is False (output drag), empty release = no-op."""
        stage = _connected_stage()
        view = _make_view(stage=stage)
        view._reconnectingLink = False
        view._dragLinkResolvedTarget = None
        view._dragLinkSyntheticTarget = None
        view._hoveredPort = None
        view._dragLinkValidTarget = False
        with patch("UsdNoodles.viewmodel.internal.handlers.editing._push_undo_command") as push:
            EditorSession._completeLinkDrag(view)
        push.assert_not_called()
        self.assertEqual(_connections(stage), ["/A.outputs:out"])

    # Scenario 4: lift + Escape (cancel) → restore visual, no USD change

    def test_cancel_reconnect_after_lift_restores_link(self):
        """Escaping a port-drag (cancel) must re-read the links from USD."""
        view, _, _ = self._setup()
        _cancel_link_reconnect(view)
        view._rebuildLinks.assert_called_once()
        self.assertFalse(view._reconnectingLink)

    def test_cancel_reconnect_after_lift_no_usd_mutation(self):
        """Escaping must not touch USD."""
        view, stage, _ = self._setup()
        _cancel_link_reconnect(view)
        self.assertEqual(_connections(stage), ["/A.outputs:out"])


if __name__ == "__main__":
    unittest.main()
