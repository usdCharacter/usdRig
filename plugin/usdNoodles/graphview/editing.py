#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""The canvas side of authored edits.

The ``Editor`` (``UsdNoodles.model``) makes every USD edit, each one an
intent; this module composes it for a view (``editor_for_view``, or
``_view_editor`` for a view that has none yet), follows its edits on the
canvas through ``ViewEditObserver`` and bridges its replays to the
per-stage history. Nothing here authors USD.
"""

import os
import sys
from contextlib import contextmanager
from dataclasses import dataclass, replace
from functools import partial

from pxr import Gf, Sdf, Tf, Usd

from .. import noodlesValues
from ..undoHistory import history_for_stage
from . import selection as _selection
from .legacy import legacy_symbol
from UsdNoodles.model import Editor, LinkKey, intents
from . import model as _model
from .stage_adapter import savedRenamePlacement
from .stage_sync import _nodeIdPrimPath


class HistoryBridge:
    """One adapter to the existing per-stage history, not another stack."""

    def __init__(self, stage):
        self.history = history_for_stage(stage)

    def push(self, description, do_func, undo_func, *, view):
        self.history.push(description, do_func, undo_func, view=view)

    def undo(self, view):
        self.history.undo(view)

    def redo(self, view):
        self.history.redo(view)


def _notice_enabled(notice):
    enabled = notice.isEnabled() if hasattr(notice, 'isEnabled') else True
    return enabled if isinstance(enabled, bool) else True


@dataclass(frozen=True)
class _Replay:
    """A history callback: ``operation(forward, adapt(view))``.

    Editor replays take an ``EditObserver``, so ``adapt`` wraps the view
    that invokes undo or redo; legacy replays take the view itself.
    """

    operation: object
    forward: bool
    adapt: object = None
    manages_edit_target = True

    def __call__(self, view):
        return self.operation(self.forward, view if self.adapt is None else self.adapt(view))


def _record(history, view, description, replay, adapt=None):
    # No callbacks invoke this view: history supplies the replaying view.
    do, undo = _Replay(replay, True, adapt), _Replay(replay, False, adapt)
    if 'UsdNoodles.graphView' in sys.modules:
        push = legacy_symbol('_push_undo_command')
        if push is not _push_undo_command:
            push(description, do, undo, view=view)
            return
    history.push(description, do, undo, view=view)


def _journal_remap(view, remap, journal):
    reverse = {new: old for old, new in remap.items()}
    selections = None
    if hasattr(view, 'nodes'):
        selections = (frozenset(getattr(view, '_selectedNodes', ())),
                      frozenset(getattr(getattr(view, '_selection', None), 'link_keys', ())))

    def restore():
        view._remapMovedNodes(reverse)
        if selections is not None:
            _restore_selection(view, *selections)

    journal.before(restore)


def _refresh_prim_handles(view, stage, new_ids):
    """Repoint remapped nodes at their composed prims after the commit."""
    nodes = getattr(view, 'nodes', None)
    if not nodes:
        return
    for new_id in new_ids:
        node = nodes.get(new_id)
        if node is not None and getattr(node, '_prim', None) is not None:
            node._prim = stage.GetPrimAtPath(new_id)


def _remap_and_refresh(view, stage, journal, remap):
    applied = view._remapMovedNodes(dict(remap))
    if applied:
        journal.defer(partial(_refresh_prim_handles, view, stage, tuple(applied.values())))
    return applied


def _finish_rename(view, old, new, placement):
    with _model.transaction_for(view):
        node_id = view._adoptRenamedPrim(old, new, *placement)
        view.clearSelection()
        if node_id:
            _selection.select_node(view, node_id)


@dataclass(frozen=True)
class VisualState:
    nodes: tuple
    links: tuple
    selected_nodes: frozenset
    selected_links: frozenset
    owned_links: tuple
    sync: bool
    z_order: int

    @classmethod
    def capture(cls, view):
        return cls(tuple(view.nodes.items()), tuple(view.links),
                   frozenset(getattr(view, '_selectedNodes', ())),
                   frozenset(LinkKey.from_link(view.links[i])
                             for i in getattr(view, '_selectedLinks', ())
                             if 0 <= i < len(view.links)),
                   tuple((key, tuple(getattr(node, 'inputLinks', ())),
                          tuple(getattr(node, 'outputLinks', ())))
                         for key, node in view.nodes.items()),
                   bool(getattr(view.nodeGraph, 'syncSelectionToPrimTree', False)),
                   getattr(view, '_nextZOrder', 0))

    def restore(self, view, *, repaint=False):
        view.nodes.clear()
        view.nodes.update(self.nodes)
        view.links[:] = self.links
        for key, inputs, outputs in self.owned_links:
            node = view.nodes[key]
            for field, links in (('inputLinks', inputs), ('outputLinks', outputs)):
                if hasattr(node, field):
                    getattr(node, field)[:] = links
        view.nodeGraph.syncSelectionToPrimTree = self.sync
        if hasattr(view, '_nextZOrder'):
            view._nextZOrder = self.z_order
        _restore_selection(view, self.selected_nodes, self.selected_links)
        _refresh_visual_state(view, repaint=repaint)


def _restore_selection(view, nodes, links):
    if hasattr(view, '_selection'):
        view._selection.update('replace', nodes, links)
    elif hasattr(view, '_selectedNodes'):
        view._selectedNodes.clear()
        view._selectedNodes.update(nodes)
    for key, node in view.nodes.items():
        node.selected = key in nodes
    for link in getattr(view, "links", ()):
        link.selected = LinkKey.from_link(link) in links
    if hasattr(view, "_linksNeedSync"):
        view._linksNeedSync = True
        view._portHighlightsDirty = True


def _refresh_visual_state(view, *, repaint=True):
    from .model import state_for_view

    state = state_for_view(view)
    if state is not None:
        state._refresh_derived()
    if hasattr(view, 'linksChanged'):
        view.linksChanged = True
        view.textChanged = True
    if repaint and hasattr(view, 'update'):
        view.update()


def _remove_visual(view, intent, *, rebuild=True):
    nodes = set(intent.node_ids) & view.nodes.keys()
    keys = set(intent.link_keys)
    for node_id in nodes:
        del view.nodes[node_id]
        if hasattr(view, '_spatialIndex'):
            view._spatialIndex.removeNode(node_id)
    rebuilt = rebuild and nodes and hasattr(view, '_rebuildLinks')
    if rebuilt:
        view._rebuildLinks()
    removed = [link for link in view.links if LinkKey.from_link(link) in keys or (
        not rebuilt and (link.sourceNodeId in nodes or link.targetNodeId in nodes))]
    if removed:
        removed_ids = {id(link) for link in removed}
        view.links[:] = [link for link in view.links if id(link) not in removed_ids]
        for link in removed:
            for node_id, field in ((link.sourceNodeId, 'outputLinks'),
                                   (link.targetNodeId, 'inputLinks')):
                owned = getattr(view.nodes.get(node_id), field, None)
                if owned is not None:
                    owned[:] = [item for item in owned if item is not link]
    _restore_selection(view, set(getattr(view, '_selectedNodes', ())) - nodes,
                       set(getattr(getattr(view, '_selection', None), 'link_keys', ())) - keys)
    _refresh_visual_state(view)


def _restore_visual_delta(view, source, result, journal):
    current = VisualState.capture(view)
    journal.before(partial(current.restore, view))
    nodes = _merge_visual(current.nodes, source.nodes, result.nodes, lambda pair: pair[0])
    links = _merge_visual(current.links, source.links, result.links, LinkKey.from_link)
    source_owned = {key: (inputs, outputs) for key, inputs, outputs in source.owned_links}
    result_owned = {key: (inputs, outputs) for key, inputs, outputs in result.owned_links}
    current_owned = {key: (inputs, outputs) for key, inputs, outputs in current.owned_links}
    empty = ((), ())
    links_by_key = {LinkKey.from_link(link): link for link in links}
    owned = tuple((key, *(
        tuple(links_by_key.get(LinkKey.from_link(link), link) for link in
              _merge_visual(live, old, new, LinkKey.from_link))
        for live, old, new in zip(current_owned.get(key, empty),
                                  source_owned.get(key, empty), result_owned.get(key, empty))
    )) for key, _ in nodes)
    result = replace(current, nodes=nodes, links=links, owned_links=owned,
                     selected_nodes=current.selected_nodes & dict(nodes).keys(),
                     selected_links=current.selected_links &
                     {LinkKey.from_link(link) for link in links})
    result.restore(view, repaint=True)


def _merge_visual(current, source, result, key):
    old = {key(item) for item in source}
    new = {key(item) for item in result}
    removed = old - new
    merged = [item for item in current if key(item) not in removed]
    present = old | {key(item) for item in merged}
    for index, item in enumerate(result):
        identity = key(item)
        if identity not in present:
            merged.insert(min(index, len(merged)), item)
            present.add(identity)
    return tuple(merged)


def _finish_create_visual(view, stage, result, identifier):
    if not _select_created(view, stage.GetPrimAtPath(result), stage, identifier):
        raise RuntimeError(f'Failed to add {identifier} to graph')
    view.update()


def _apply_view_model(view, intent, result, journal):
    stage = view.nodeGraph.getStage()
    if isinstance(intent, intents.Create):
        if not (hasattr(view, '_addNewNodeFast') and hasattr(view, 'links')):
            return
        before = VisualState.capture(view)
        journal.before(partial(before.restore, view))
        if str(result) in view.nodes:
            raise RuntimeError(f'Failed to add {intent.type} to graph')
        journal.defer(partial(_finish_create_visual, view, stage, result, intent.type))
    elif isinstance(intent, intents.Rename):
        old = str(Sdf.Path(intent.parent).AppendChild(intent.old))
        new = str(result)
        _remap_and_refresh(view, stage, journal, {old: new})
        view.clearSelection()
        if new in view.nodes:
            _selection.select_node(view, new)
            view._afterUsdviewRefresh(view._syncSelectionToPrimtree)


def _restore_notices(sync, notice):
    enabled = _notice_enabled(notice)
    token = sync.acquireSuppression() if sync is not None else None
    if notice is not None:
        notice.setEnabled(False)

    def restore():
        if notice is not None:
            notice.setEnabled(enabled)
        if token is not None:
            token.release()

    return restore


class ViewEditObserver:
    """The ``EditObserver`` for one view: what the canvas does around an edit.

    ``model`` is the initiating edit's model hook (``_apply_view_model`` for
    a GraphView): it runs for ``Activate``, ``Create`` and ``Rename`` once
    the USD edit is authored. Replays build an observer without one.
    """

    def __init__(self, view, model=None):
        self.view = view
        self.model = model

    def stage(self):
        return self.view.nodeGraph.getStage()

    @contextmanager
    def suppressed(self):
        view = self.view
        sync = getattr(view, '_stageSync', None)
        restore = _restore_notices(
            sync, getattr(view, '_noticeHandler', None) if sync is None else None)
        try:
            yield
        finally:
            restore()

    def activated(self, intent, paths, journal):
        if self.model:
            self.model(self.view, intent, paths, journal)

    def created(self, intent, path, journal):
        if self.model:
            self.model(self.view, intent, path, journal)

    def create_replay(self, path, forward):
        view = self.view
        if not (hasattr(view, '_addNewNodeFast') and hasattr(view, 'links')):
            return None
        stage = self.stage()
        prim = stage.GetPrimAtPath(path) if forward else None

        def show(journal):
            before = VisualState.capture(view)
            journal.before(partial(before.restore, view))
            if forward:
                if str(path) not in view.nodes and not _select_created(
                        view, prim, stage, path.name):
                    raise RuntimeError(f'Failed to add {path.name} to graph')
            else:
                _remove_visual(view, intents.RemoveVisual((str(path),)))

        return show

    def rename(self, remap, intent=None, result=None):
        return _RenameVisual(self, remap, intent, result)

    def value_changed(self, path):
        _refresh_value(path, self.view)

    def reload(self):
        _reload_schema_graph(self.view)

    def link_order(self):
        return tuple(map(LinkKey.from_link, self.view.links))

    def connections_changed(self, order=()):
        _refresh_connections(self.view, order)

    def remove_visual(self, intent, journal):
        view = self.view
        before = VisualState.capture(view)
        journal.before(partial(before.restore, view))
        _remove_visual(view, intent)
        after = VisualState.capture(view)
        removed = len(before.nodes) - len(after.nodes)
        if before.nodes != after.nodes or before.links != after.links:
            return before, after, removed
        return None, None, removed

    def capture_visual(self, journal):
        visual = VisualState.capture(self.view)
        journal.before(partial(visual.restore, self.view))
        return visual

    def link_removed(self, record):
        source_id, source_port, target_id, target_port, source_name, target_name = record
        self.view._removeLinkFromGraph(
            source_id, source_port, target_id, target_port,
            sourcePropertyName=source_name, targetPropertyName=target_name)

    def deleted(self, paths, changed, journal):
        view = self.view
        if paths:
            _remove_visual(view, intents.RemoveVisual(paths), rebuild=False)
        view.clearLinkSelection()
        if not changed:
            return None
        view.linksChanged = True
        view.textChanged = True
        view._clearRenderCache()
        view.update()
        return VisualState.capture(view)

    def replay_visual(self, source, result, journal):
        _restore_visual_delta(self.view, source, result, journal)

    def node_position(self, node_id):
        node = self.view.nodes.get(node_id)
        return None if node is None else tuple(node.position)

    def positions_begin(self, starts, journal):
        for key, pos in starts:
            node = self.view.nodes[key]
            journal.before(partial(_restore_drag_state, node, Gf.Vec2d(*pos),
                                   node._dragging, node._dragPosition))

    def positions_written(self, positions):
        """Show authored positions: end the drag, or re-bake after a layout."""
        view = self.view
        for key, pos in positions:
            node = view.nodes.get(key)
            if node is not None:
                node._dragging, node._dragPosition = False, None
                node.setDisplayPosition(Gf.Vec2d(*pos))
        for node in view.nodes.values():
            if node.selected and getattr(node, '_dragging', False):
                node._dragging, node._dragPosition = False, None
        if hasattr(view, '_resetRenderCachesAfterBulkMove'):
            view._resetRenderCachesAfterBulkMove(rebuild_links=False)
        if hasattr(view, 'update'):
            view.update()

    def positions_replayed(self, positions, journal):
        view = self.view
        for node_id, pos in positions:
            node = view.nodes.get(node_id)
            if node is not None:
                journal.before(partial(node.setDisplayPosition, Gf.Vec2d(node.position)))
                node.setDisplayPosition(Gf.Vec2d(*pos))
        view._resetRenderCachesAfterBulkMove(rebuild_links=False)
        view.update()


class _RenameVisual:
    """The canvas half of one rename: journal the remap, then follow it.

    A GraphView adopts the renamed prim (``_adoptRenamedPrim``) once the
    edit composes; other views remap their nodes in place. The initiating
    edit hands the result to the model hook instead, when there is one.
    """

    def __init__(self, observer, remap, intent, result):
        view = observer.view
        self.observer, self.remap, self.intent, self.result = observer, remap, intent, result
        self.adopts = hasattr(view, '_adoptRenamedPrim')
        self.placements = [(old, new, savedRenamePlacement(view.nodes, old))
                           for old, new in remap.items()] if self.adopts else ()

    def begin(self, journal):
        if not self.adopts:
            _journal_remap(self.observer.view, self.remap, journal)

    def finish(self, journal):
        view, stage = self.observer.view, self.observer.stage()
        if self.adopts:
            for old, new, placement in self.placements:
                journal.defer(partial(_finish_rename, view, old, new, placement))
        if self.intent is None:
            if not self.adopts:
                _remap_and_refresh(view, stage, journal, self.remap)
            if hasattr(view, '_afterUsdviewRefresh'):
                view._afterUsdviewRefresh(view._syncSelectionToPrimtree)
        elif self.adopts:
            view._afterUsdviewRefresh(view._syncSelectionToPrimtree)
        elif self.observer.model:
            self.observer.model(view, self.intent, self.result, journal)
        else:
            _remap_and_refresh(view, stage, journal, self.remap)


def _warn_edit_target(stage):
    legacy_symbol('warn_if_non_persistent_edit_target')(stage)


def view_editor(view, *, stage=None, model=None, history=None, registry=None,
                edit_target=None, author=None):
    """Compose the model's ``Editor`` for *view* (a callable returning it).

    History pushes go through ``_record`` (so the legacy
    ``graphView._push_undo_command`` hook still sees them) and replays are
    handed a ``ViewEditObserver`` of the view that undoes or redoes. Without
    a shared *registry*, ``DeleteSelection`` is registered here too.
    """
    stage = stage or (lambda: view().nodeGraph.getStage())

    def record(stage, description, replay):
        _record(history or HistoryBridge(stage), view(), description, replay,
                adapt=ViewEditObserver)

    editor = Editor(stage=stage, observer=lambda: ViewEditObserver(view(), model),
                    record=record,
                    library_for=lambda prim: view()._findLibraryForPrim(prim),
                    warn=_warn_edit_target, edit_target=edit_target, author=author,
                    registry=registry)
    if registry is None:
        editor.registry.register(intents.DeleteSelection,
                                 lambda _intent: _delete_selection(view()))
    return editor


def editor_for_view(view, registry):
    return view_editor(lambda: view, model=_apply_view_model, registry=registry)


def _view_editor(view):
    editor = getattr(view, '_editor', None)
    if editor is None:
        return editor_for_view(view, intents.CommandRegistry())
    return editor


def _initUndoTracking(view, stage):
    """Bind this view to the stage's history without resetting other views."""
    view._undoHistory = HistoryBridge(stage).history


def edit_node_positions(view, positions, description, apply, *, old_display=None,
                        warn=False):
    """Author ``{node_id: (x, y)}`` as one ``SetPositions`` edit.

    *apply* runs only without a stage; the Editor authors the positions and
    ``ViewEditObserver.positions_written`` shows them. *warn* gives the
    per-node edit-target warning a drag's ``endDrag`` gave.
    """
    stage = view.nodeGraph.getStage()
    if not stage:
        return apply()
    starts = old_display or {}
    _view_editor(view).execute(intents.SetPositions(
        tuple((key, tuple(pos)) for key, pos in positions.items()), description,
        tuple((key, tuple(pos)) for key, pos in starts.items()), warn))


def persist_title_fold(view, node):
    """Author *node*'s title fold as a ``SetExpansion`` intent.

    The fold already shows; the write records no history step and never
    raises, so a stage that refuses it costs only the persisted state.
    """
    prim = node.getUsdPrim()
    if not prim or not prim.IsValid() or not view.nodeGraph.getStage():
        return False
    return _view_editor(view).execute(
        intents.SetExpansion(str(prim.GetPath()), node.is_title_collapsed))


def auto_layout_nodes(view):
    """Arrange every node left-to-right by connection (L / context menu).

    Layered layout over every rendered link (see :mod:`nodeLayout`):
    sources left, sinks right, cycles sharing a column, over-full
    layers wrapped into sub-columns, components tiled into rows and
    unwired nodes parked in a grid below. Attribute and relationship
    links rank alike -- any noodle on the canvas is a connection the
    user reads, so all of them lay out. Only dangling links (an
    endpoint off the canvas) are skipped. The new positions are
    authored to USD as a single undo step.

    Each link also carries the y offset of its own two endpoints,
    taken from the endpoints the renderer already resolved: on a node
    two thousand pixels tall, "line the boxes up" still leaves the
    noodle sweeping the whole height, so the layout lines up the
    PINS. A link whose endpoints are not resolved yet falls back to
    the plain pair, which aims at the node centres instead.
    """
    if not view.nodes:
        return

    sizes = {
        node_id: (float(node.size[0]), float(node.size[1]))
        for node_id, node in view.nodes.items()
    }
    edges = []
    for link in view.links:
        src = link.sourceNodeId
        dst = link.targetNodeId
        if src not in sizes or dst not in sizes:
            continue
        start = getattr(link, "start", None)
        end = getattr(link, "end", None)
        try:
            start_y = float(start[1])
            end_y = float(end[1])
        except (TypeError, IndexError, ValueError):
            edges.append((src, dst))
            continue
        source_node = view.nodes[src]
        target_node = view.nodes[dst]
        edges.append(
            (
                src,
                dst,
                start_y - float(source_node.position[1]),
                end_y - float(target_node.position[1]),
            )
        )
    positions = legacy_symbol("layout_graph")(sizes, edges)
    if not positions:
        return

    # The whole arrange is one SetPositions step (as a drag's release is);
    # the Editor captures where each node starts.
    new_positions = {}
    for node_id in view.nodes:
        new_pos = positions.get(node_id)
        if new_pos is None:
            continue
        new_positions[node_id] = (new_pos[0], new_pos[1])

    if not new_positions:
        return

    edit_node_positions(view, new_positions, "Auto Layout",
                        lambda: show_node_positions(view, new_positions))

    view.frameAll()


def _restore_drag_state(node, position, dragging, drag_position):
    node.setDisplayPosition(position)
    node._dragging, node._dragPosition = dragging, drag_position


def show_node_positions(view, positions):
    """Show ``{nodeId: (x, y)}`` without authoring, and re-bake the drawables.

    A stage-less arrange: with a stage, ``SetPositions`` authors the
    positions and its observer shows them. Only positions changed (not
    connections), so the moved links' endpoints refresh incrementally on
    the next paint instead of through a full ``_rebuildLinks``.
    """
    for node_id, pos in positions.items():
        node = view.nodes.get(node_id)
        if node is not None:
            node.setDisplayPosition(Gf.Vec2d(pos[0], pos[1]))
    view._resetRenderCachesAfterBulkMove(rebuild_links=False)
    view.update()


def _performUndo(view):
    """Execute undo in this view's stage history."""
    mgr = view._undoHistory
    if mgr is None:
        return
    if not mgr.canUndo():
        Tf.Status("Undo: nothing to undo")
        return

    Tf.Status(f"Undo: executing '{mgr.undoDescription()}'")
    # A bridged backend reloads every view after its replay; reload
    # here only on failure.
    bridged = getattr(mgr, "bridged", lambda: False)()
    failed = False
    reconciled = False
    try:
        reconciled = mgr.undo(view)
    except Exception as e:
        failed = True
        Tf.Warn(f"Undo callback failed: {e}")
    # Legacy callbacks rely on reload; journaled callbacks reconcile in place.
    if failed or (not bridged and not reconciled):
        view._reloadCurrentGraph()


def _performRedo(view):
    """Execute redo in this view's stage history."""
    mgr = view._undoHistory
    if mgr is None:
        return
    if not mgr.canRedo():
        return

    bridged = getattr(mgr, "bridged", lambda: False)()
    failed = False
    reconciled = False
    try:
        reconciled = mgr.redo(view)
    except Exception as e:
        failed = True
        Tf.Warn(f"Redo callback failed: {e}")
    # Always reload so the visual state matches the USD layer state,
    # even when the redo callback raised an exception.
    if failed or (not bridged and not reconciled):
        view._reloadCurrentGraph()


def _persistNodePositions(view, stage, layer):
    """Flush every node's position into *layer* ahead of saving it.

    Positions live in the session layer during interactive edits; the
    ``SavePositions`` intent authors them into the saved layer so they
    survive reload. It records no history step, and a failed write
    restores the layer and raises.
    """
    positions = tuple(
        (str(prim.GetPath()), (float(node.position[0]), float(node.position[1])))
        for node in view.nodes.values()
        if (prim := node.getUsdPrim()) and prim.IsValid())
    _view_editor(view).execute(intents.SavePositions(layer.identifier, positions))


def _saveLayerAsSpelled(layer):
    """Save `layer`, keeping each path spelled as it was typed.

    A plain ``layer.Save()`` writes every relationship target and
    connection absolute -- USD anchors relative paths the moment they
    are authored -- so a relative path typed in the RigExec Layer
    Opinions panel, or read from the file, would be rewritten by this
    save.  The RigExec plugin's pathSpelling module keeps the spelling;
    it is on the path whenever that plugin is loaded, and without it
    there is no spelling to keep.
    """
    try:
        import pathSpelling
    except ImportError:
        layer.Save()
        return
    report = pathSpelling.SaveLayer(layer)
    if report.note:
        Tf.Warn("Save Stage: %s" % report)


def _saveStage(view):
    """Save the current edit target layer to disk.

    Saves whichever layer is currently selected as the Edit Target.
    Triggered by Ctrl+S (Cmd+S on Mac).
    """
    stage = view.nodeGraph.getStage() if view.nodeGraph else None
    if not stage:
        view._showPopupMessage("No stage to save")
        return

    try:
        layer = stage.GetEditTarget().GetLayer()

        if not layer:
            view._showPopupMessage("No edit target layer to save")
            return

        if layer.anonymous:
            view._showPopupMessage(
                f"Layer '{layer.identifier}' is anonymous — use File > Save As"
            )
            return

        view._persistNodePositions(stage, layer)
        view._saveLayerAsSpelled(layer)

        # Warn if other layers have unsaved edits that this save didn't cover.
        unsaved = []
        try:
            for otherLayer in stage.GetLayerStack(includeSessionLayers=False):
                if otherLayer and otherLayer != layer and otherLayer.dirty:
                    unsaved.append(
                        os.path.basename(otherLayer.identifier)
                        or otherLayer.identifier
                    )
        except Exception:
            pass
        if unsaved:
            names = ", ".join(unsaved[:3])
            suffix = f" (+{len(unsaved) - 3} more)" if len(unsaved) > 3 else ""
            view._showPopupMessage(
                f"Saved layer: {layer.identifier}\n"
                f"⚠ Unsaved changes on: {names}{suffix}"
            )
        else:
            view._showPopupMessage(f"Saved layer: {layer.identifier}")

    except Exception as e:
        view._showPopupMessage(f"Save failed: {e}")
        import traceback

        traceback.print_exc()


def _deleteAllSelected(view):
    return _delete_selection(view)


def _selected_node_pairs(view):
    return [(key, node) for key, node in view.nodes.items() if node.selected]


_RECORD_FIELDS = ('sourceNodeId', 'sourcePort', 'targetNodeId', 'targetPort',
                  'sourcePropertyName', 'targetPropertyName')


def _link_removals(view, stage, links):
    """The ``LinkRemoval`` for each serialized link record, matched to the canvas."""
    prepared = []
    matched = set()
    for data in links:
        record = view._deserializeLinkRecord(data)
        link = next((link for link in view.links if id(link) not in matched and
                     all(getattr(link, field, '') == value
                         for field, value in record.items())), None)
        if link is not None:
            matched.add(id(link))
            ends = _ends_from_link(link)
        else:
            ends = intents.LinkEndpoints(*(record[field] for field in _RECORD_FIELDS))
        # Legacy records lack owner metadata; retain their layer routing.
        layer_id = ''
        if not ends.owner_property:
            source = stage.GetPrimAtPath(_nodeIdPrimPath(ends.source_id))
            dest = stage.GetPrimAtPath(_nodeIdPrimPath(ends.target_id))
            if source and dest:
                layer_id = view._findConnectionAuthoringLayer(
                    dest, ends.target_port, source, ends.source_port) or ''
        prepared.append(intents.LinkRemoval(
            ends, layer_id, tuple(record[field] for field in _RECORD_FIELDS)))
    return tuple(prepared)


def _delete_selection(view, *, links_only_when_incident=False):
    selected = _selected_node_pairs(view)
    links = [] if links_only_when_incident else view._collectSelectedLinkData()
    if selected:
        links.extend(view._collectIncidentLinkKeys({key for key, _ in selected}, links))
    if not (selected or links):
        return 0, 0
    stage = view.nodeGraph.getStage()
    if not stage:
        return 0, 0
    paths = tuple(str(prim.GetPath()) for _, node in selected
                  if (prim := node.getUsdPrim()) and prim.IsValid())
    node_count, link_count = _view_editor(view).execute(
        intents.Delete(paths, _link_removals(view, stage, links)))
    if not links_only_when_incident and (node_count or link_count):
        parts = []
        if node_count:
            parts.append(f"{node_count} node(s)")
        if link_count:
            parts.append(f"{link_count} connection(s)")
        msg = "Deleted " + " and ".join(parts)
        view._showPopupMessage(msg)
        Tf.Status(f"[DELETE] {msg}")
    return node_count, link_count


def deleteSelectedNodes(view):
    """Delete all selected nodes (and their incident links) from USD.

    Nodes are deactivated via ``prim.SetActive(False)`` on the stage's
    current edit target. Incident links are removed from whichever layer
    authored the connection (determined via
    ``_findConnectionAuthoringLayer``) so they do not persist as dangling
    links after deactivation.
    """
    if not view.nodes:
        return

    selectedNodes = [
        (nodeId, node) for nodeId, node in view.nodes.items() if node.selected
    ]
    if not selectedNodes:
        Tf.Status("[DELETE] No nodes selected to delete")
        return

    Tf.Status(f"[DELETE] Deleting {len(selectedNodes)} selected node(s)")

    stage = view.nodeGraph.getStage()
    if not stage:
        Tf.Warn("Cannot delete nodes: no stage available")
        return

    legacy_symbol("warn_if_non_persistent_edit_target")(stage)
    deletedCount, _ = _delete_selection(view, links_only_when_incident=True)
    if deletedCount > 0:
        view._showPopupMessage(f"Deleted {deletedCount} node(s)")
        Tf.Status(f"[DELETE] Deleted {deletedCount} node(s)")
    else:
        view._showPopupMessage("No nodes deleted")
        Tf.Status("[DELETE] No nodes were deleted")


def screen_to_world(screen_pos, zoom, pan):
    """Graph-space ``(x, y)`` for a screen ``(x, y)``: ``screen / zoom + pan``.

    Plain floats, so the edit layer needs no Qt point type.
    """
    return (float(screen_pos[0]) / zoom + float(pan[0]),
            float(screen_pos[1]) / zoom + float(pan[1]))


def _createNodeFromHotbox(view, node_data, screen_pos):
    """Create a new node using the appropriate library.

    API schema entries are not node types: choosing one applies the schema
    to the selected prims instead of creating a prim.

    Args:
        node_data: Dict with 'identifier', 'library' and 'kind' keys from
            the hotbox
        screen_pos: Screen position tuple (x, y) where hotbox was opened
    """
    from ..apiSchemas import API_SCHEMA_KIND

    if node_data.get("kind") == API_SCHEMA_KIND:
        view._applyApiSchemaFromHotbox(node_data["identifier"])
        return

    if not view._usdviewApi:
        view._showPopupMessage("Cannot create node: no USD stage")
        return

    stage = view._usdviewApi.stage
    if not stage:
        view._showPopupMessage("Cannot create node: no USD stage")
        return

    library = node_data["library"]
    identifier = node_data["identifier"]

    world_pos = screen_to_world(screen_pos, view.zoom, (view.panX, view.panY))

    parent_path = view._resolveParentPath(stage)
    if not parent_path:
        view._showPopupMessage("No parent prim to add the node under")
        return

    editor = _view_editor(view)
    try:
        # The library describes the prim (its NodeSpec) and the Editor
        # authors it. Keep the library out of the payload.
        with editor.creation_library(library):
            prim_path = editor.execute(intents.Create(
                str(parent_path), identifier, world_pos))
    except RuntimeError as error:
        view._showPopupMessage(str(error))
        return

    if prim_path:
        prim_name = str(prim_path).split("/")[-1]
        view._showPopupMessage(f"Created {prim_name}")


def _resolveParentPath(view, stage):
    """Resolve the parent path for node creation.

    The usdview selection wins: new prims are created under the prim
    focused in the prim tree. With nothing selected, they go at the root.
    """
    selectedParent = view._resolveSelectedParentPrim()
    if selectedParent is not None:
        return selectedParent.GetPath()
    return Sdf.Path.absoluteRootPath


def _beginRename(view, nodeId):
    """Open the inline editor on *nodeId*, seeded with its current name."""
    # A synthesized ('#') node is not backed by a prim, so there is no
    # name to change.
    if "#" in nodeId:
        view._showPopupMessage("This node is not backed by a prim")
        return

    stage = view._usdviewApi.stage if view._usdviewApi else None
    prim = stage.GetPrimAtPath(nodeId) if stage else None
    if not prim or not prim.IsValid():
        view._showWarningPopup("Cannot rename: the prim is gone")
        return

    view._renamingNodeId = nodeId
    view._renameInput.text = prim.GetName()
    view._renameInput.cursor_position = len(view._renameInput.text)
    view.update()


def _cancelRename(view):
    """Abandon the inline editor without authoring anything."""
    view._renamingNodeId = ""
    view._renameInput.clear()
    view.update()


def _commitRename(view):
    """Apply the typed name to the prim, with everything a rename implies.

    A recoverable objection -- an invalid identifier, a name a sibling
    already has -- leaves the editor open so the typo can be fixed. A
    refusal from USD closes it, because no amount of retyping changes a
    composition arc.
    """
    INVALID_NAME, NAME_TAKEN = intents.INVALID_NAME, intents.NAME_TAKEN
    RENAMED, UNCHANGED = intents.RENAMED, intents.UNCHANGED

    nodeId = view._renamingNodeId
    newName = view._renameInput.text.strip()
    if not nodeId:
        return

    stage = view._usdviewApi.stage if view._usdviewApi else None
    prim = stage.GetPrimAtPath(nodeId) if stage else None
    if not prim or not prim.IsValid():
        view._cancelRename()
        view._showWarningPopup("Cannot rename: the prim is gone")
        return

    oldName = prim.GetName()
    status, newPath, message = _view_editor(view).execute(intents.Rename(
        str(prim.GetPath().GetParentPath()), oldName, newName))

    if status == UNCHANGED:
        view._cancelRename()
        return

    if status in (INVALID_NAME, NAME_TAKEN):
        view._showWarningPopup(message)
        return  # stay open; the name is fixable

    if status != RENAMED:
        view._cancelRename()
        view._showWarningPopup(f"Cannot rename {oldName}: {message}")
        return

    view._renamingNodeId = ""
    view._renameInput.clear()

    view._showPopupMessage(f"Renamed {oldName} to {newName}")
    view.update()


def _select_created(view, prim, stage, identifier):
    newNodeId = view._addNewNodeFast(prim, stage)
    if not newNodeId:
        view._showPopupMessage(f"Failed to add {identifier} to graph")
        return False

    view.textChanged = True
    view._nodeRenderManager.invalidateAll()
    view.nodeGraph.syncSelectionToPrimTree = True

    view.clearSelection()
    if newNodeId in view.nodes:
        _selection.select_node(view, newNodeId)
        # ...and carry that into usdview, which is the other half of
        # "the new prim is selected". Marking node.selected only lights
        # it up on this canvas; the prim tree, the property editor and
        # the viewport all read dataModel.selection, and nothing else on
        # the creation path writes it.
        #
        # Every other selecting path already syncs -- click, marquee,
        # Select All, navigate-to-connected. Creation was the one that
        # did not, so a freshly made prim was the only way to end up
        # with the two halves of the app disagreeing about what is
        # selected.
        view._syncSelectionToPrimtree()

    return True


def _push_undo_command(description, do_func, undo_func, *, view):
    """Record an already applied edit in the view's stage history.

    Callbacks accept the view invoking undo/redo and capture edit data only.
    """
    if view._undoHistory is not None:
        HistoryBridge(view.nodeGraph.getStage()).push(description, do_func, undo_func, view=view)


def _finishConnectionReplacement(
    view,
    oldLink,
    outputNodeId,
    outputPortName,
    inputNodeId,
    inputPortName,
    reconnect_state=None,
    outputPropertyName="",
    inputPropertyName="",
):
    """
    Finish replacing an old connection after highlighting it.

    Args:
        oldLink: The old link to remove
        outputNodeId: ID of the new output node
        outputPortName: Name of the new output port
        inputNodeId: ID of the new input node
        inputPortName: Name of the new input port
        reconnect_state: Captured reconnect endpoints, if this was a
            reconnect drag.  Passed through to _createConnection so
            the deferred call is immune to instance-state overwrites.
    """
    oldLink.highlighted = False
    oldLink.highlightColor = None
    view._linksNeedSync = True

    if isinstance(view.nodeGraph.getStage(), Usd.Stage):
        new = intents.LinkEndpoints(outputNodeId, outputPortName, inputNodeId,
                                    inputPortName, outputPropertyName, inputPropertyName)
        old = _ends_from_link(oldLink)
        command = (intents.Reconnect(*_reconnect_command_args(reconnect_state, new, (old,)))
                   if reconnect_state is not None else intents.Replace(old, new))
        return _dispatch_connection(view, command, reconnect_state)

    view._createConnection(
        outputNodeId,
        outputPortName,
        inputNodeId,
        inputPortName,
        reconnect_state,
        sourcePropertyName=outputPropertyName,
        targetPropertyName=inputPropertyName,
    )

    # Rebuild links from USD so the UI reflects whether the old
    # connection was replaced or both coexist (multi-connection pins).
    view.linksChanged = True
    view._rebuildLinks()


def _createConnection(
    view,
    outputNodeId,
    outputPort,
    inputNodeId,
    inputPort,
    reconnect_state=None,
    *,
    sourcePropertyName="",
    targetPropertyName="",
):
    """Create a connection in USD: one ``Connect``, or ``Reconnect`` when
    a reconnect drag is in progress."""
    if not isinstance(view.nodeGraph.getStage(), Usd.Stage):
        Tf.Warn("Cannot create connection: no stage")
        return None
    new = intents.LinkEndpoints(outputNodeId, outputPort, inputNodeId, inputPort,
                                sourcePropertyName, targetPropertyName)
    if reconnect_state is None and view._reconnectingLink:
        reconnect_state = _reconnect_endpoints(view)
    command = (intents.Reconnect(*_reconnect_command_args(reconnect_state, new))
               if reconnect_state is not None else intents.Connect(new))
    return _dispatch_connection(view, command, reconnect_state)


def _deleteConnection(
    view,
    outputNodeId,
    outputPort,
    inputNodeId,
    inputPort,
    *,
    sourcePropertyName="",
    targetPropertyName="",
):
    """Delete a connection in USD as one ``Disconnect`` intent."""
    if not isinstance(view.nodeGraph.getStage(), Usd.Stage):
        return None
    return _dispatch_connection(view, intents.Disconnect(intents.LinkEndpoints(
        outputNodeId, outputPort, inputNodeId, inputPort,
        sourcePropertyName, targetPropertyName)))


def _applyApiSchemaFromHotbox(view, identifier):
    """Apply an API schema chosen in the hotbox to the selected prims.

    Prims the schema forbids (its canOnlyApplyTo types) are skipped rather
    than authored, and reported in the summary popup. Multiple-apply
    schemas get a generated instance name per prim.

    Args:
        identifier: USD schema identifier, e.g. "PhysicsRigidBodyAPI"
    """
    selectedPrims = view._resolveSelectedPrims()
    if not selectedPrims:
        view._showWarningPopup(f"Select a prim to apply {identifier}")
        return

    applied, already_present, skipped = _view_editor(view).execute(intents.Schema(
        tuple(str(prim.GetPath()) for prim in selectedPrims), identifier, 'apply'))
    view._showApiSchemaResult(identifier, applied, already_present, skipped)


def _showApiSchemaResult(view, identifier, applied, alreadyPresent, skipped):
    """Report what an API schema application did.

    Args:
        identifier: Schema identifier that was applied
        applied: List of (primPath, instanceName) pairs newly authored
        alreadyPresent: Count of prims that already carried the schema
        skipped: List of (primName, reason) pairs that were skipped
    """
    if not applied and not alreadyPresent:
        reason = skipped[0][1] if skipped else "no prims selected"
        view._showWarningPopup(f"Could not apply {identifier}: {reason}")
        return

    if applied:
        noun = "prim" if len(applied) == 1 else "prims"
        summary = f"Applied {identifier} to {len(applied)} {noun}"
    else:
        noun = "prim" if alreadyPresent == 1 else "prims"
        summary = f"{identifier} already on {alreadyPresent} {noun}"

    notes = []
    if applied and alreadyPresent:
        notes.append(f"{alreadyPresent} already had it")
    if skipped:
        names = ", ".join(name for name, _ in skipped[:3])
        if len(skipped) > 3:
            names += f", +{len(skipped) - 3} more"
        notes.append(f"skipped {len(skipped)}: {names}")

    if not notes:
        view._showPopupMessage(summary)
        return

    message = f"{summary} ({'; '.join(notes)})"
    if skipped:
        view._showWarningPopup(message)
    else:
        view._showPopupMessage(message)


def _writeValueComponents(view, state, components, warn=True):
    """Author *components*: a committed ``SetValue``, or a drag step.

    A drag step (*warn* False) is a ``PreviewValue``: it answers
    ``(ok, reason, preview)``, the preview handle to keep in the gesture
    (``STALE_PREVIEW`` when the drag must be cancelled), and refreshes
    just that node's cells.
    """
    path = str(Sdf.Path(state['primPath']).AppendProperty(state['prop']))
    if warn:
        return _view_editor(view).execute(intents.SetValue(
            path, tuple(components), view._cachedValueWriteMode, state.get('time')))
    ok, reason, preview = _view_editor(view).execute(intents.PreviewValue(
        path, tuple(components), view._cachedValueWriteMode, state.get('time'),
        state.get('opinion')))
    if ok:
        node = view.nodeGraph.nodes.get(state["nodeId"])
        if node is not None and hasattr(node, "invalidate_value_row"):
            node.invalidate_value_row(state["prop"])
    return ok, reason, preview


def _updateMung(view, event):
    """Drag a number left/right. Live preview, nothing on the undo stack."""
    state = view._mungState
    if state is None or not state["mungable"]:
        return
    dx = float(event.position().x()) - state["baseScreenX"]
    if not view._mungActive and abs(dx) < float(view._cachedMungDragThresholdPx):
        return
    try:
        if not view._mungActive:
            view._mungSuppression = view._stageSync.acquireSuppression(reconcile=True)
            view._mungActive = True
        QtCore = legacy_symbol("QtCore")
        mods = event.modifiers()
        mult = noodlesValues.mung_multiplier(
            bool(mods & QtCore.Qt.ShiftModifier),
            bool(mods & QtCore.Qt.ControlModifier),
        )
        value = state["base"] + dx * state["step"] * mult
        components = noodlesValues.apply_delta(
            state["original"], state["comp"], value, state["typeName"]
        )
        if components != state["current"]:
            opinion = state.get("opinion")
            ok, reason, preview = view._writeValueComponents(state, components, warn=False)
            if preview is intents.STALE_PREVIEW:
                view._cancelMung()
                return
            if view._mungState is not state:
                return
            if not ok:
                state["opinion"] = opinion
                view._showWarningPopup("%s: %s" % (state["prop"], reason))
                return
            state["opinion"] = preview
            state["current"] = components
    except Exception:
        if view._mungState is state:
            view._cancelMung()
        raise


def _clearMung(view):
    token, view._mungSuppression = view._mungSuppression, None
    view._mungState = None
    view._mungActive = False
    if token is not None:
        token.release()


def _finishMung(view):
    """Release: commit the drag as ONE undo entry, or open the editor."""
    state = view._mungState
    if state is None:
        return
    try:
        if not view._mungActive:
            view._beginValueEdit(state["nodeId"], state["prop"], state["comp"])
            return
        if state.get("opinion"):
            commit = state["current"] != state["original"]
            if _end_value_preview(view, state, commit) and commit:
                view._startValueFlash(state["nodeId"], state["prop"], "commit")
    finally:
        _clearMung(view)


def _end_value_preview(view, state, commit):
    """Commit the drag's preview as one step, or restore what it replaced.

    Answers whether a step was recorded. The recorded step follows the
    property across renames through the view's stage sync.
    """
    sync = view._stageSync

    def watch(stage, scene_path, target):
        return sync.watchProperty(stage, scene_path, target)

    return _view_editor(view).execute(
        intents.EndValuePreview(state["opinion"], commit, watch))


def _cancelMung(view):
    state = view._mungState
    if state is None:
        return
    try:
        if state.get("opinion"):
            _end_value_preview(view, state, False)
    finally:
        _clearMung(view)
    view.update()


def _toggleBoolValue(view, hit):
    """A checkbox: one click, one write, one undo entry."""
    old = tuple(hit.row.components)
    new = (not bool(old[0]),)
    state = {
        "nodeId": hit.nodeId,
        "primPath": hit.primPath,
        "prop": hit.propertyName,
        "time": view._currentTimeCode,
    }
    ok, reason = view._writeValueComponents(state, new, warn=True)
    if not ok:
        view._showWarningPopup("%s: %s" % (hit.propertyName, reason))
        return
    view._startValueFlash(hit.nodeId, hit.propertyName, "commit")


def _beginValueEdit(view, nodeId, propertyName, comp):
    """Open the keyboard editor on one component, seeded unelided."""
    row = view._findValueRow(nodeId, propertyName)
    if row is None or not row.editable:
        return
    if row.kind == noodlesValues.KIND_BOOL:
        return
    comp = max(0, min(int(comp), row.count - 1))
    text = noodlesValues.format_component(row.components[comp], row.type_name)
    view._valueEditTarget = (nodeId, propertyName, comp)
    view._valueEditInput.text = text
    view._valueEditInput.cursor_position = len(text)
    view._valueEditFresh = True
    view._valueEditError = False
    view.update()


def _cancelValueEdit(view):
    """Close the editor without authoring anything."""
    view._valueEditTarget = None
    view._valueEditInput.clear()
    view._valueEditFresh = True
    view._valueEditError = False
    view.update()


def _commitValueEdit(view):
    """Parse and author the typed value. False means "still open".

    A recoverable objection -- text that is not a number, a token that is
    not in ``allowedTokens`` -- leaves the editor open so the typo can be
    fixed, exactly as ``_commitRename`` does for a fixable name.
    """
    target = view._valueEditTarget
    if target is None:
        return True
    nodeId, propertyName, comp = target
    row = view._findValueRow(nodeId, propertyName)
    if row is None:
        view._cancelValueEdit()
        return True

    text = view._valueEditInput.text
    ok, value = noodlesValues.parse_component(text, row.type_name)
    if not ok:
        # The editor stays open with the error tint on its outline: the
        # typo is fixable, and closing it would throw away what was typed.
        view._valueEditError = True
        view._showWarningPopup(
            "%r is not a %s" % (text.strip(), row.type_name)
        )
        return False
    if row.kind == noodlesValues.KIND_TOKEN_ENUM and row.tokens:
        if value not in row.tokens:
            view._valueEditError = True
            view._showWarningPopup(
                "%s is not one of: %s" % (value, ", ".join(row.tokens))
            )
            return False

    old = tuple(row.components)
    new = noodlesValues.apply_delta(old, comp, value, row.type_name)
    view._valueEditTarget = None
    view._valueEditInput.clear()
    view._valueEditFresh = True
    view._valueEditError = False
    if new == old:
        view.update()
        return True

    state = {
        "nodeId": nodeId,
        "primPath": _nodeIdPrimPath(nodeId),
        "prop": propertyName,
        "time": view._currentTimeCode,
    }
    written, reason = view._writeValueComponents(state, new, warn=True)
    if not written:
        view._showWarningPopup("%s: %s" % (propertyName, reason))
        view._startValueFlash(nodeId, propertyName, "error")
        return True
    view._startValueFlash(nodeId, propertyName, "commit")
    view.update()
    return True


def _advanceValueEdit(view, backwards=False):
    """Tab: commit, then open the next editable cell, wrapping."""
    target = view._valueEditTarget
    if target is None:
        return
    nodeId, propertyName, comp = target
    if not view._commitValueEdit():
        return  # the value did not parse; stay where the typo is
    cells = view._editableValueCells(nodeId)
    if not cells:
        return
    try:
        index = cells.index((propertyName, comp))
    except ValueError:
        index = -1 if backwards else 0
    else:
        index = (index + (-1 if backwards else 1)) % len(cells)
    nextProp, nextComp = cells[index]
    view._beginValueEdit(nodeId, nextProp, nextComp)


def _commitTokenPopup(view):
    popup = view._tokenPopup
    view._tokenPopup = None
    if popup is None:
        return
    item = view._tokenPopupList.get_selected_item()
    if item is None:
        view.update()
        return
    new = (str(item.name),)
    old = tuple(popup["original"])
    if new == old:
        view.update()
        return
    ok, reason = view._writeValueComponents(popup, new, warn=True)
    if not ok:
        view._showWarningPopup("%s: %s" % (popup["prop"], reason))
        view.update()
        return
    view._startValueFlash(popup["nodeId"], popup["prop"], "commit")
    view.update()

def _refresh_value(path, view):
    node = view.nodes.get(str(path.GetPrimPath()))
    if node is not None and hasattr(node, 'invalidate_value_row'):
        node.invalidate_value_row(path.name)


def _refresh_connections(view, order=()):
    view._invalidateBackReferenceLinkDataCache()
    view.linksChanged = True
    view._rebuildLinks()
    if order:
        positions = {key: index for index, key in enumerate(order)}
        ordered = iter(sorted((link for link in view.links if LinkKey.from_link(link) in positions),
                              key=lambda link: positions[LinkKey.from_link(link)]))
        links = [next(ordered) if LinkKey.from_link(link) in positions else link
                 for link in view.links]
        if any(a is not b for a, b in zip(links, view.links)):
            view.links[:] = links
            _selection.reconcile(view)
            _refresh_visual_state(view, repaint=False)
    view.update()


def _ends_from_link(link):
    key = LinkKey.from_link(link)
    owner = getattr(link, 'propertyOwnerNodeId', '')
    return intents.LinkEndpoints(
        key.source_id, link.sourcePort, key.target_id, link.targetPort,
        getattr(link, 'sourcePropertyName', ''), getattr(link, 'targetPropertyName', ''),
        key.owner_property if owner else '', key.kind == 'relationship')


def _reload_schema_graph(view):
    view._reloadCurrentGraph()


@dataclass(frozen=True)
class ReconnectCapture:
    endpoints: intents.LinkEndpoints
    order: tuple[LinkKey, ...]


def _capture_reconnect(view, link):
    graph = getattr(view, 'nodeGraph', None)
    if graph is not None and isinstance(graph.getStage(), Usd.Stage):
        return ReconnectCapture(_ends_from_link(link), tuple(map(LinkKey.from_link, view.links)))
    return None


def _reconnect_command_args(capture, new, additional_old=()):
    if not isinstance(capture, ReconnectCapture):
        capture = ReconnectCapture(intents.LinkEndpoints(*capture), ())
    return capture.endpoints, new, additional_old, capture.order


def _reconnect_endpoints(view):
    capture = getattr(view, '_reconnectCapture', None)
    if isinstance(capture, ReconnectCapture):
        return capture
    return ReconnectCapture(intents.LinkEndpoints(
        view._reconnectOldSourceNodeId, view._reconnectOldSourcePort,
        view._reconnectOldTargetNodeId, view._reconnectOldTargetPort,
        view._reconnectOldSourcePropertyName, view._reconnectOldTargetPropertyName), ())


def _dispatch_connection(view, intent, reconnect_state=None):
    try:
        result = _view_editor(view).execute(intent)
    except (RuntimeError, Tf.ErrorException) as error:
        Tf.Warn(str(error))
        _refresh_connections(view, getattr(intent, "prior_order", ()))
        result = False
    if reconnect_state is not None and view._reconnectingLink:
        view._clearReconnectState()
    return result
