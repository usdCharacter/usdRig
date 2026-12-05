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
from contextlib import contextmanager
from dataclasses import dataclass, replace
from functools import partial

from pxr import Gf, Tf

from .... import noodlesValues
from ....nodeGraph import warn_if_non_persistent_edit_target
from ....nodeLayout import layout_graph
from ....undoHistory import history_for_stage
from . import selection as _selection
from UsdNoodles.model import Editor, LinkKey, intents
from UsdNoodles.model import node_ops as _node_ops
from . import graph as _model
from .stage import savedRenamePlacement
from UsdNoodles.model import stage_source as _stage_source


class HistoryBridge:
    """One adapter to the existing per-stage history, not another stack."""

    def __init__(self, stage):
        self.history = history_for_stage(stage)

    def push(self, description, do_func, undo_func, *, session):
        self.history.push(description, do_func, undo_func, view=session)

    def undo(self, session):
        self.history.undo(session)

    def redo(self, session):
        self.history.redo(session)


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

    def __call__(self, session):
        return self.operation(self.forward, session if self.adapt is None else self.adapt(session))


def _record(history, session, description, replay, adapt=None):
    # No callbacks invoke this view: history supplies the replaying view.
    do, undo = _Replay(replay, True, adapt), _Replay(replay, False, adapt)
    if _push_undo_command is not _REAL_PUSH_UNDO_COMMAND:
        # A test replaced this module's _push_undo_command: route through it.
        _push_undo_command(description, do, undo, session=session)
        return
    history.push(description, do, undo, session=session)


def _journal_remap(session, remap, journal):
    reverse = {new: old for old, new in remap.items()}
    selections = None
    if hasattr(session, 'nodes'):
        selections = (frozenset(getattr(session, '_selectedNodes', ())),
                      frozenset(getattr(getattr(session, '_selection', None), 'link_keys', ())))

    def restore():
        session._remapMovedNodes(reverse)
        if selections is not None:
            _restore_selection(session, *selections)

    journal.before(restore)


def _refresh_prim_handles(session, stage, new_ids):
    """Repoint remapped nodes at their composed prims after the commit."""
    nodes = getattr(session, 'nodes', None)
    if not nodes:
        return
    for new_id in new_ids:
        node = nodes.get(new_id)
        if node is not None and getattr(node, '_prim', None) is not None:
            _node_ops.rebind_prim(node, stage, new_id)


def _remap_and_refresh(session, stage, journal, remap):
    applied = session._remapMovedNodes(dict(remap))
    if applied:
        journal.defer(partial(_refresh_prim_handles, session, stage, tuple(applied.values())))
    return applied


def _finish_rename(session, old, new, placement):
    with _model.transaction_for(session):
        node_id = session._adoptRenamedPrim(old, new, *placement)
        session.clearSelection()
        if node_id:
            _selection.select_node(session, node_id)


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
    def capture(cls, session):
        return cls(tuple(session.nodes.items()), tuple(session.links),
                   frozenset(getattr(session, '_selectedNodes', ())),
                   frozenset(LinkKey.from_link(session.links[i])
                             for i in getattr(session, '_selectedLinks', ())
                             if 0 <= i < len(session.links)),
                   tuple((key, tuple(getattr(node, 'inputLinks', ())),
                          tuple(getattr(node, 'outputLinks', ())))
                         for key, node in session.nodes.items()),
                   bool(getattr(session.nodeGraph, 'syncSelectionToPrimTree', False)),
                   getattr(session, '_nextZOrder', 0))

    def restore(self, session, *, repaint=False):
        session.nodes.clear()
        session.nodes.update(self.nodes)
        session.links[:] = self.links
        for key, inputs, outputs in self.owned_links:
            node = session.nodes[key]
            for field, links in (('inputLinks', inputs), ('outputLinks', outputs)):
                if hasattr(node, field):
                    getattr(node, field)[:] = links
        session.nodeGraph.syncSelectionToPrimTree = self.sync
        if hasattr(session, '_nextZOrder'):
            session._nextZOrder = self.z_order
        _restore_selection(session, self.selected_nodes, self.selected_links)
        _refresh_visual_state(session, repaint=repaint)


def _restore_selection(session, nodes, links):
    if hasattr(session, '_selection'):
        session._selection.update('replace', nodes, links)
    elif hasattr(session, '_selectedNodes'):
        session._selectedNodes.clear()
        session._selectedNodes.update(nodes)
    for key, node in session.nodes.items():
        _node_ops.set_selected(node, key in nodes)
    for link in getattr(session, "links", ()):
        link.selected = LinkKey.from_link(link) in links
    if hasattr(session, "_linksNeedSync"):
        session._linksNeedSync = True
        session._portHighlightsDirty = True


def _refresh_visual_state(session, *, repaint=True):
    from .graph import state_for_view

    state = state_for_view(session)
    if state is not None:
        state._refresh_derived()
    if hasattr(session, 'linksChanged'):
        session.linksChanged = True
        session.textChanged = True
    if repaint and hasattr(session, 'update'):
        session.update()


def _remove_visual(session, intent, *, rebuild=True):
    nodes = set(intent.node_ids) & session.nodes.keys()
    keys = set(intent.link_keys)
    for node_id in nodes:
        del session.nodes[node_id]
        if hasattr(session, '_spatialIndex'):
            session._spatialIndex.removeNode(node_id)
    rebuilt = rebuild and nodes and hasattr(session, '_rebuildLinks')
    if rebuilt:
        session._rebuildLinks()
    removed = [link for link in session.links if LinkKey.from_link(link) in keys or (
        not rebuilt and (link.sourceNodeId in nodes or link.targetNodeId in nodes))]
    if removed:
        removed_ids = {id(link) for link in removed}
        session.links[:] = [link for link in session.links if id(link) not in removed_ids]
        for link in removed:
            for node_id, field in ((link.sourceNodeId, 'outputLinks'),
                                   (link.targetNodeId, 'inputLinks')):
                owned = getattr(session.nodes.get(node_id), field, None)
                if owned is not None:
                    owned[:] = [item for item in owned if item is not link]
    _restore_selection(session, set(getattr(session, '_selectedNodes', ())) - nodes,
                       set(getattr(getattr(session, '_selection', None), 'link_keys', ())) - keys)
    _refresh_visual_state(session)


def _restore_visual_delta(session, source, result, journal):
    current = VisualState.capture(session)
    journal.before(partial(current.restore, session))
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
    result.restore(session, repaint=True)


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


def _finish_create_visual(session, stage, result, identifier):
    if not _select_created(session, stage.GetPrimAtPath(result), stage, identifier):
        raise RuntimeError(f'Failed to add {identifier} to graph')
    session.update()


def _apply_view_model(session, intent, result, journal):
    stage = session.nodeGraph.getStage()
    if isinstance(intent, intents.Create):
        if not (hasattr(session, '_addNewNodeFast') and hasattr(session, 'links')):
            return
        before = VisualState.capture(session)
        journal.before(partial(before.restore, session))
        if str(result) in session.nodes:
            raise RuntimeError(f'Failed to add {intent.type} to graph')
        journal.defer(partial(_finish_create_visual, session, stage, result, intent.type))
    elif isinstance(intent, intents.Rename):
        old = _stage_source.child_path(intent.parent, intent.old)
        new = str(result)
        _remap_and_refresh(session, stage, journal, {old: new})
        session.clearSelection()
        if new in session.nodes:
            _selection.select_node(session, new)
            session._afterUsdviewRefresh(session._syncSelectionToPrimtree)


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

    def __init__(self, session, model=None):
        self.view = session
        self.model = model

    def stage(self):
        return self.view.nodeGraph.getStage()

    @contextmanager
    def suppressed(self):
        session = self.view
        sync = getattr(session, '_stageSync', None)
        restore = _restore_notices(
            sync, getattr(session, '_noticeHandler', None) if sync is None else None)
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
        session = self.view
        if not (hasattr(session, '_addNewNodeFast') and hasattr(session, 'links')):
            return None
        stage = self.stage()
        prim = stage.GetPrimAtPath(path) if forward else None

        def show(journal):
            before = VisualState.capture(session)
            journal.before(partial(before.restore, session))
            if forward:
                if str(path) not in session.nodes and not _select_created(
                        session, prim, stage, path.name):
                    raise RuntimeError(f'Failed to add {path.name} to graph')
            else:
                _remove_visual(session, intents.RemoveVisual((str(path),)))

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
        session = self.view
        before = VisualState.capture(session)
        journal.before(partial(before.restore, session))
        _remove_visual(session, intent)
        after = VisualState.capture(session)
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
        session = self.view
        if paths:
            _remove_visual(session, intents.RemoveVisual(paths), rebuild=False)
        session.clearLinkSelection()
        if not changed:
            return None
        session.linksChanged = True
        session.textChanged = True
        session._clearRenderCache()
        session.update()
        return VisualState.capture(session)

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
        session = self.view
        for key, pos in positions:
            node = session.nodes.get(key)
            if node is not None:
                node.endDrag()
                node.setDisplayPosition(Gf.Vec2d(*pos))
        for node in session.nodes.values():
            if node.selected and getattr(node, '_dragging', False):
                _node_ops.set_drag_state(node, False, None)
        if hasattr(session, '_resetRenderCachesAfterBulkMove'):
            session._resetRenderCachesAfterBulkMove(rebuild_links=False)
        if hasattr(session, 'update'):
            session.update()

    def positions_replayed(self, positions, journal):
        session = self.view
        for node_id, pos in positions:
            node = session.nodes.get(node_id)
            if node is not None:
                journal.before(partial(node.setDisplayPosition, Gf.Vec2d(node.position)))
                node.setDisplayPosition(Gf.Vec2d(*pos))
        session._resetRenderCachesAfterBulkMove(rebuild_links=False)
        session.update()


class _RenameVisual:
    """The canvas half of one rename: journal the remap, then follow it.

    A GraphView adopts the renamed prim (``_adoptRenamedPrim``) once the
    edit composes; other views remap their nodes in place. The initiating
    edit hands the result to the model hook instead, when there is one.
    """

    def __init__(self, observer, remap, intent, result):
        session = observer.view
        self.observer, self.remap, self.intent, self.result = observer, remap, intent, result
        self.adopts = hasattr(session, '_adoptRenamedPrim')
        self.placements = [(old, new, savedRenamePlacement(session.nodes, old))
                           for old, new in remap.items()] if self.adopts else ()

    def begin(self, journal):
        if not self.adopts:
            _journal_remap(self.observer.view, self.remap, journal)

    def finish(self, journal):
        session, stage = self.observer.view, self.observer.stage()
        if self.adopts:
            for old, new, placement in self.placements:
                journal.defer(partial(_finish_rename, session, old, new, placement))
        if self.intent is None:
            if not self.adopts:
                _remap_and_refresh(session, stage, journal, self.remap)
            if hasattr(session, '_afterUsdviewRefresh'):
                session._afterUsdviewRefresh(session._syncSelectionToPrimtree)
        elif self.adopts:
            session._afterUsdviewRefresh(session._syncSelectionToPrimtree)
        elif self.observer.model:
            self.observer.model(session, self.intent, self.result, journal)
        else:
            _remap_and_refresh(session, stage, journal, self.remap)


def _warn_edit_target(stage):
    warn_if_non_persistent_edit_target(stage)


def view_editor(session, *, stage=None, model=None, history=None, registry=None,
                edit_target=None, author=None):
    """Compose the model's ``Editor`` for *view* (a callable returning it).

    History pushes go through ``_record`` (so a test that patches this
    module's ``_push_undo_command`` still sees them) and replays are
    handed a ``ViewEditObserver`` of the view that undoes or redoes. Without
    a shared *registry* (an editor composed alone), ``DeleteSelection`` is
    registered here to the same expansion the session's registry reaches
    through ``_deleteAllSelected``: ``_delete_selection``.
    """
    stage = stage or (lambda: session().nodeGraph.getStage())

    def record(stage, description, replay):
        _record(history or HistoryBridge(stage), session(), description, replay,
                adapt=ViewEditObserver)

    editor = Editor(stage=stage, observer=lambda: ViewEditObserver(session(), model),
                    record=record,
                    library_for=lambda prim: session()._findLibraryForPrim(prim),
                    warn=_warn_edit_target, edit_target=edit_target, author=author,
                    registry=registry)
    if registry is None:
        editor.registry.register(intents.DeleteSelection,
                                 lambda _intent: _delete_selection(session()))
    return editor


def editor_for_view(session, registry):
    return view_editor(lambda: session, model=_apply_view_model, registry=registry)


def _view_editor(session):
    editor = getattr(session, '_editor', None)
    if editor is None:
        return editor_for_view(session, intents.CommandRegistry())
    return editor


def _initUndoTracking(session, stage):
    """Bind this view to the stage's history without resetting other views."""
    session._undoHistory = HistoryBridge(stage).history


def edit_node_positions(session, positions, description, apply, *, old_display=None,
                        warn=False):
    """Author ``{node_id: (x, y)}`` as one ``SetPositions`` edit.

    *apply* runs only without a stage; the Editor authors the positions and
    ``ViewEditObserver.positions_written`` shows them. *warn* gives the
    per-node edit-target warning a drag's ``endDrag`` gave.
    """
    stage = session.nodeGraph.getStage()
    if not stage:
        return apply()
    starts = old_display or {}
    _view_editor(session).execute(intents.SetPositions(
        tuple((key, tuple(pos)) for key, pos in positions.items()), description,
        tuple((key, tuple(pos)) for key, pos in starts.items()), warn))


def persist_title_fold(session, node):
    """Author *node*'s title fold as a ``SetExpansion`` intent.

    The fold already shows; the write records no history step and never
    raises, so a stage that refuses it costs only the persisted state.
    """
    prim = node.getUsdPrim()
    if not prim or not prim.IsValid() or not session.nodeGraph.getStage():
        return False
    return _view_editor(session).execute(
        intents.SetExpansion(str(prim.GetPath()), node.is_title_collapsed))


def auto_layout_nodes(session):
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
    if not session.nodes:
        return

    sizes = {
        node_id: (float(node.size[0]), float(node.size[1]))
        for node_id, node in session.nodes.items()
    }
    edges = []
    for link in session.links:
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
        source_node = session.nodes[src]
        target_node = session.nodes[dst]
        edges.append(
            (
                src,
                dst,
                start_y - float(source_node.position[1]),
                end_y - float(target_node.position[1]),
            )
        )
    positions = layout_graph(sizes, edges)
    if not positions:
        return

    # The whole arrange is one SetPositions step (as a drag's release is);
    # the Editor captures where each node starts.
    new_positions = {}
    for node_id in session.nodes:
        new_pos = positions.get(node_id)
        if new_pos is None:
            continue
        new_positions[node_id] = (new_pos[0], new_pos[1])

    if not new_positions:
        return

    edit_node_positions(session, new_positions, "Auto Layout",
                        lambda: show_node_positions(session, new_positions))

    session.frameAll()


def _restore_drag_state(node, position, dragging, drag_position):
    node.setDisplayPosition(position)
    _node_ops.set_drag_state(node, dragging, drag_position)


def show_node_positions(session, positions):
    """Show ``{nodeId: (x, y)}`` without authoring, and re-bake the drawables.

    A stage-less arrange: with a stage, ``SetPositions`` authors the
    positions and its observer shows them. Only positions changed (not
    connections), so the moved links' endpoints refresh incrementally on
    the next paint instead of through a full ``_rebuildLinks``.
    """
    for node_id, pos in positions.items():
        node = session.nodes.get(node_id)
        if node is not None:
            node.setDisplayPosition(Gf.Vec2d(pos[0], pos[1]))
    session._resetRenderCachesAfterBulkMove(rebuild_links=False)
    session.update()


def _performUndo(session):
    """Execute undo in this view's stage history."""
    mgr = session._undoHistory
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
        reconciled = mgr.undo(session)
    except Exception as e:
        failed = True
        Tf.Warn(f"Undo callback failed: {e}")
    # Legacy callbacks rely on reload; journaled callbacks reconcile in place.
    if failed or (not bridged and not reconciled):
        session._reloadCurrentGraph()


def _performRedo(session):
    """Execute redo in this view's stage history."""
    mgr = session._undoHistory
    if mgr is None:
        return
    if not mgr.canRedo():
        return

    bridged = getattr(mgr, "bridged", lambda: False)()
    failed = False
    reconciled = False
    try:
        reconciled = mgr.redo(session)
    except Exception as e:
        failed = True
        Tf.Warn(f"Redo callback failed: {e}")
    # Always reload so the visual state matches the USD layer state,
    # even when the redo callback raised an exception.
    if failed or (not bridged and not reconciled):
        session._reloadCurrentGraph()


def _persistNodePositions(session, stage, layer):
    """Flush every node's position into *layer* ahead of saving it.

    Positions live in the session layer during interactive edits; the
    ``SavePositions`` intent authors them into the saved layer so they
    survive reload. It records no history step, and a failed write
    restores the layer and raises.
    """
    positions = tuple(
        (str(prim.GetPath()), (float(node.position[0]), float(node.position[1])))
        for node in session.nodes.values()
        if (prim := node.getUsdPrim()) and prim.IsValid())
    _view_editor(session).execute(intents.SavePositions(layer.identifier, positions))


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


def _saveStage(session):
    """Save the current edit target layer to disk.

    Saves whichever layer is currently selected as the Edit Target.
    Triggered by Ctrl+S (Cmd+S on Mac).
    """
    stage = session.nodeGraph.getStage() if session.nodeGraph else None
    if not stage:
        session._showPopupMessage("No stage to save")
        return

    try:
        layer = stage.GetEditTarget().GetLayer()

        if not layer:
            session._showPopupMessage("No edit target layer to save")
            return

        if layer.anonymous:
            session._showPopupMessage(
                f"Layer '{layer.identifier}' is anonymous — use File > Save As"
            )
            return

        session._persistNodePositions(stage, layer)
        session._saveLayerAsSpelled(layer)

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
            session._showPopupMessage(
                f"Saved layer: {layer.identifier}\n"
                f"⚠ Unsaved changes on: {names}{suffix}"
            )
        else:
            session._showPopupMessage(f"Saved layer: {layer.identifier}")

    except Exception as e:
        session._showPopupMessage(f"Save failed: {e}")
        import traceback

        traceback.print_exc()


def _deleteAllSelected(session):
    return _delete_selection(session)


def _selected_node_pairs(session):
    return [(key, node) for key, node in session.nodes.items() if node.selected]


_RECORD_FIELDS = ('sourceNodeId', 'sourcePort', 'targetNodeId', 'targetPort',
                  'sourcePropertyName', 'targetPropertyName')


def _link_removals(session, stage, links):
    """The ``LinkRemoval`` for each serialized link record, matched to the canvas."""
    prepared = []
    matched = set()
    for data in links:
        record = session._deserializeLinkRecord(data)
        link = next((link for link in session.links if id(link) not in matched and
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
            source = stage.GetPrimAtPath(_stage_source.node_id_prim_path(ends.source_id))
            dest = stage.GetPrimAtPath(_stage_source.node_id_prim_path(ends.target_id))
            if source and dest:
                layer_id = session._findConnectionAuthoringLayer(
                    dest, ends.target_port, source, ends.source_port) or ''
        prepared.append(intents.LinkRemoval(
            ends, layer_id, tuple(record[field] for field in _RECORD_FIELDS)))
    return tuple(prepared)


def _delete_selection(session, *, links_only_when_incident=False):
    selected = _selected_node_pairs(session)
    links = [] if links_only_when_incident else session._collectSelectedLinkData()
    if selected:
        links.extend(session._collectIncidentLinkKeys({key for key, _ in selected}, links))
    if not (selected or links):
        return 0, 0
    stage = session.nodeGraph.getStage()
    if not stage:
        return 0, 0
    paths = tuple(str(prim.GetPath()) for _, node in selected
                  if (prim := node.getUsdPrim()) and prim.IsValid())
    node_count, link_count = _view_editor(session).execute(
        intents.Delete(paths, _link_removals(session, stage, links)))
    if not links_only_when_incident and (node_count or link_count):
        parts = []
        if node_count:
            parts.append(f"{node_count} node(s)")
        if link_count:
            parts.append(f"{link_count} connection(s)")
        msg = "Deleted " + " and ".join(parts)
        session._showPopupMessage(msg)
        Tf.Status(f"[DELETE] {msg}")
    return node_count, link_count


def deleteSelectedNodes(session):
    """Delete all selected nodes (and their incident links) from USD.

    Nodes are deactivated via ``prim.SetActive(False)`` on the stage's
    current edit target. Incident links are removed from whichever layer
    authored the connection (determined via
    ``_findConnectionAuthoringLayer``) so they do not persist as dangling
    links after deactivation.
    """
    if not session.nodes:
        return

    selectedNodes = [
        (nodeId, node) for nodeId, node in session.nodes.items() if node.selected
    ]
    if not selectedNodes:
        Tf.Status("[DELETE] No nodes selected to delete")
        return

    Tf.Status(f"[DELETE] Deleting {len(selectedNodes)} selected node(s)")

    stage = session.nodeGraph.getStage()
    if not stage:
        Tf.Warn("Cannot delete nodes: no stage available")
        return

    warn_if_non_persistent_edit_target(stage)
    deletedCount, _ = _delete_selection(session, links_only_when_incident=True)
    if deletedCount > 0:
        session._showPopupMessage(f"Deleted {deletedCount} node(s)")
        Tf.Status(f"[DELETE] Deleted {deletedCount} node(s)")
    else:
        session._showPopupMessage("No nodes deleted")
        Tf.Status("[DELETE] No nodes were deleted")


def screen_to_world(screen_pos, zoom, pan):
    """Graph-space ``(x, y)`` for a screen ``(x, y)``: ``screen / zoom + pan``.

    Plain floats, so the edit layer needs no Qt point type.
    """
    return (float(screen_pos[0]) / zoom + float(pan[0]),
            float(screen_pos[1]) / zoom + float(pan[1]))


def _createNodeFromHotbox(session, node_data, screen_pos):
    """Create a new node using the appropriate library.

    API schema entries are not node types: choosing one applies the schema
    to the selected prims instead of creating a prim.

    Args:
        node_data: Dict with 'identifier', 'library' and 'kind' keys from
            the hotbox
        screen_pos: Screen position tuple (x, y) where hotbox was opened
    """
    from ....apiSchemas import API_SCHEMA_KIND

    if node_data.get("kind") == API_SCHEMA_KIND:
        session._applyApiSchemaFromHotbox(node_data["identifier"])
        return

    if not session._usdviewApi:
        session._showPopupMessage("Cannot create node: no USD stage")
        return

    stage = session._usdviewApi.stage
    if not stage:
        session._showPopupMessage("Cannot create node: no USD stage")
        return

    library = node_data["library"]
    identifier = node_data["identifier"]

    world_pos = screen_to_world(screen_pos, session.zoom, (session.panX, session.panY))

    parent_path = session._resolveParentPath(stage)
    if not parent_path:
        session._showPopupMessage("No parent prim to add the node under")
        return

    editor = _view_editor(session)
    try:
        # The library describes the prim (its NodeSpec) and the Editor
        # authors it. Keep the library out of the payload.
        with editor.creation_library(library):
            prim_path = editor.execute(intents.Create(
                str(parent_path), identifier, world_pos))
    except RuntimeError as error:
        session._showPopupMessage(str(error))
        return

    if prim_path:
        prim_name = str(prim_path).split("/")[-1]
        session._showPopupMessage(f"Created {prim_name}")


def _resolveParentPath(session, stage):
    """Resolve the parent path for node creation.

    The usdview selection wins: new prims are created under the prim
    focused in the prim tree. With nothing selected, they go at the root.
    """
    selectedParent = session._resolveSelectedParentPrim()
    if selectedParent is not None:
        return selectedParent.GetPath()
    return _stage_source.root_path()


def _beginRename(session, nodeId):
    """Open the inline editor on *nodeId*, seeded with its current name."""
    # A synthesized ('#') node is not backed by a prim, so there is no
    # name to change.
    if "#" in nodeId:
        session._showPopupMessage("This node is not backed by a prim")
        return

    stage = session._usdviewApi.stage if session._usdviewApi else None
    prim = stage.GetPrimAtPath(nodeId) if stage else None
    if not prim or not prim.IsValid():
        session._showWarningPopup("Cannot rename: the prim is gone")
        return

    session._renamingNodeId = nodeId
    session._renameInput.text = prim.GetName()
    session._renameInput.cursor_position = len(session._renameInput.text)
    session.update()


def _cancelRename(session):
    """Abandon the inline editor without authoring anything."""
    session._renamingNodeId = ""
    session._renameInput.clear()
    session.update()


def _commitRename(session):
    """Apply the typed name to the prim, with everything a rename implies.

    A recoverable objection -- an invalid identifier, a name a sibling
    already has -- leaves the editor open so the typo can be fixed. A
    refusal from USD closes it, because no amount of retyping changes a
    composition arc.
    """
    INVALID_NAME, NAME_TAKEN = intents.INVALID_NAME, intents.NAME_TAKEN
    RENAMED, UNCHANGED = intents.RENAMED, intents.UNCHANGED

    nodeId = session._renamingNodeId
    newName = session._renameInput.text.strip()
    if not nodeId:
        return

    stage = session._usdviewApi.stage if session._usdviewApi else None
    prim = stage.GetPrimAtPath(nodeId) if stage else None
    if not prim or not prim.IsValid():
        session._cancelRename()
        session._showWarningPopup("Cannot rename: the prim is gone")
        return

    oldName = prim.GetName()
    status, newPath, message = _view_editor(session).execute(intents.Rename(
        str(prim.GetPath().GetParentPath()), oldName, newName))

    if status == UNCHANGED:
        session._cancelRename()
        return

    if status in (INVALID_NAME, NAME_TAKEN):
        session._showWarningPopup(message)
        return  # stay open; the name is fixable

    if status != RENAMED:
        session._cancelRename()
        session._showWarningPopup(f"Cannot rename {oldName}: {message}")
        return

    session._renamingNodeId = ""
    session._renameInput.clear()

    session._showPopupMessage(f"Renamed {oldName} to {newName}")
    session.update()


def _select_created(session, prim, stage, identifier):
    newNodeId = session._addNewNodeFast(prim, stage)
    if not newNodeId:
        session._showPopupMessage(f"Failed to add {identifier} to graph")
        return False

    session.textChanged = True
    session._nodeRenderManager.invalidateAll()
    session.nodeGraph.syncSelectionToPrimTree = True

    session.clearSelection()
    if newNodeId in session.nodes:
        _selection.select_node(session, newNodeId)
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
        session._syncSelectionToPrimtree()

    return True


def _push_undo_command(description, do_func, undo_func, *, session):
    """Record an already applied edit in the session's stage history.

    Callbacks accept the session invoking undo/redo and capture edit data only.
    """
    if session._undoHistory is not None:
        HistoryBridge(session.nodeGraph.getStage()).push(
            description, do_func, undo_func, session=session)


_REAL_PUSH_UNDO_COMMAND = _push_undo_command


def _finishConnectionReplacement(
    session,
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
    session._linksNeedSync = True

    if _stage_source.is_stage(session.nodeGraph.getStage()):
        new = intents.LinkEndpoints(outputNodeId, outputPortName, inputNodeId,
                                    inputPortName, outputPropertyName, inputPropertyName)
        old = _ends_from_link(oldLink)
        command = (intents.Reconnect(*_reconnect_command_args(reconnect_state, new, (old,)))
                   if reconnect_state is not None else intents.Replace(old, new))
        return _dispatch_connection(session, command, reconnect_state)

    session._createConnection(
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
    session.linksChanged = True
    session._rebuildLinks()


def _createConnection(
    session,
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
    if not _stage_source.is_stage(session.nodeGraph.getStage()):
        Tf.Warn("Cannot create connection: no stage")
        return None
    new = intents.LinkEndpoints(outputNodeId, outputPort, inputNodeId, inputPort,
                                sourcePropertyName, targetPropertyName)
    if reconnect_state is None and session._reconnectingLink:
        reconnect_state = _reconnect_endpoints(session)
    command = (intents.Reconnect(*_reconnect_command_args(reconnect_state, new))
               if reconnect_state is not None else intents.Connect(new))
    return _dispatch_connection(session, command, reconnect_state)


def _deleteConnection(
    session,
    outputNodeId,
    outputPort,
    inputNodeId,
    inputPort,
    *,
    sourcePropertyName="",
    targetPropertyName="",
):
    """Delete a connection in USD as one ``Disconnect`` intent."""
    if not _stage_source.is_stage(session.nodeGraph.getStage()):
        return None
    return _dispatch_connection(session, intents.Disconnect(intents.LinkEndpoints(
        outputNodeId, outputPort, inputNodeId, inputPort,
        sourcePropertyName, targetPropertyName)))


def _applyApiSchemaFromHotbox(session, identifier):
    """Apply an API schema chosen in the hotbox to the selected prims.

    Prims the schema forbids (its canOnlyApplyTo types) are skipped rather
    than authored, and reported in the summary popup. Multiple-apply
    schemas get a generated instance name per prim.

    Args:
        identifier: USD schema identifier, e.g. "PhysicsRigidBodyAPI"
    """
    selectedPrims = session._resolveSelectedPrims()
    if not selectedPrims:
        session._showWarningPopup(f"Select a prim to apply {identifier}")
        return

    applied, already_present, skipped = _view_editor(session).execute(intents.Schema(
        tuple(str(prim.GetPath()) for prim in selectedPrims), identifier, 'apply'))
    session._showApiSchemaResult(identifier, applied, already_present, skipped)


def _showApiSchemaResult(session, identifier, applied, alreadyPresent, skipped):
    """Report what an API schema application did.

    Args:
        identifier: Schema identifier that was applied
        applied: List of (primPath, instanceName) pairs newly authored
        alreadyPresent: Count of prims that already carried the schema
        skipped: List of (primName, reason) pairs that were skipped
    """
    if not applied and not alreadyPresent:
        reason = skipped[0][1] if skipped else "no prims selected"
        session._showWarningPopup(f"Could not apply {identifier}: {reason}")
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
        session._showPopupMessage(summary)
        return

    message = f"{summary} ({'; '.join(notes)})"
    if skipped:
        session._showWarningPopup(message)
    else:
        session._showPopupMessage(message)


def _writeValueComponents(session, state, components, warn=True):
    """Author *components*: a committed ``SetValue``, or a drag step.

    A drag step (*warn* False) is a ``PreviewValue``: it answers
    ``(ok, reason, preview)``, the preview handle to keep in the gesture
    (``STALE_PREVIEW`` when the drag must be cancelled), and refreshes
    just that node's cells.
    """
    path = _stage_source.property_path(state['primPath'], state['prop'])
    if warn:
        return _view_editor(session).execute(intents.SetValue(
            path, tuple(components), session._cachedValueWriteMode, state.get('time')))
    ok, reason, preview = _view_editor(session).execute(intents.PreviewValue(
        path, tuple(components), session._cachedValueWriteMode, state.get('time'),
        state.get('opinion'), started=lambda handle: state.__setitem__('opinion', handle)))
    if ok:
        node = session.nodeGraph.nodes.get(state["nodeId"])
        if node is not None and hasattr(node, "invalidate_value_row"):
            node.invalidate_value_row(state["prop"])
    return ok, reason, preview


def _updateMung(session, event, shift=False, ctrl=False):
    """Drag a number left/right. Live preview, nothing on the undo stack.

    *shift* and *ctrl* are the held modifiers; the canvas decodes them from
    the Qt event so this module stays free of Qt.
    """
    state = session._mungState
    if state is None or not state["mungable"]:
        return
    dx = float(event.position().x()) - state["baseScreenX"]
    if not session._mungActive and abs(dx) < float(
        session.viewModel.settings.mungDragThresholdPx):
        return
    try:
        if not session._mungActive:
            session._mungSuppression = session._stageSync.acquireSuppression(reconcile=True)
            session._mungActive = True
        mult = noodlesValues.mung_multiplier(bool(shift), bool(ctrl))
        value = state["base"] + dx * state["step"] * mult
        components = noodlesValues.apply_delta(
            state["original"], state["comp"], value, state["typeName"]
        )
        if components != state["current"]:
            opinion = state.get("opinion")
            ok, reason, preview = session._writeValueComponents(state, components, warn=False)
            if preview is intents.STALE_PREVIEW:
                session._cancelMung()
                return
            if session._mungState is not state:
                return
            if not ok:
                state["opinion"] = opinion
                session._showWarningPopup("%s: %s" % (state["prop"], reason))
                return
            state["opinion"] = preview
            state["current"] = components
    except Exception:
        if session._mungState is state:
            session._cancelMung()
        raise


def _clearMung(session):
    token, session._mungSuppression = session._mungSuppression, None
    session._mungState = None
    session._mungActive = False
    if token is not None:
        token.release()


def _finishMung(session):
    """Release: commit the drag as ONE undo entry, or open the editor."""
    state = session._mungState
    if state is None:
        return
    try:
        if not session._mungActive:
            session._beginValueEdit(state["nodeId"], state["prop"], state["comp"])
            return
        if state.get("opinion"):
            commit = state["current"] != state["original"]
            if _end_value_preview(session, state, commit) and commit:
                session._startValueFlash(state["nodeId"], state["prop"], "commit")
    finally:
        _clearMung(session)


def _end_value_preview(session, state, commit):
    """Commit the drag's preview as one step, or restore what it replaced.

    Answers whether a step was recorded. The recorded step follows the
    property across renames through the view's stage sync.
    """
    sync = session._stageSync

    def watch(stage, scene_path, target):
        return sync.watchProperty(stage, scene_path, target)

    return _view_editor(session).execute(
        intents.EndValuePreview(state["opinion"], commit, watch))


def _cancelMung(session):
    state = session._mungState
    if state is None:
        return
    try:
        if state.get("opinion"):
            _end_value_preview(session, state, False)
    finally:
        _clearMung(session)
    session.update()


def _toggleBoolValue(session, hit):
    """A checkbox: one click, one write, one undo entry."""
    old = tuple(hit.row.components)
    new = (not bool(old[0]),)
    state = {
        "nodeId": hit.nodeId,
        "primPath": hit.primPath,
        "prop": hit.propertyName,
        "time": session._currentTimeCode,
    }
    ok, reason = session._writeValueComponents(state, new, warn=True)
    if not ok:
        session._showWarningPopup("%s: %s" % (hit.propertyName, reason))
        return
    session._startValueFlash(hit.nodeId, hit.propertyName, "commit")


def _beginValueEdit(session, nodeId, propertyName, comp):
    """Open the keyboard editor on one component, seeded unelided."""
    row = session._findValueRow(nodeId, propertyName)
    if row is None or not row.editable:
        return
    if row.kind == noodlesValues.KIND_BOOL:
        return
    comp = max(0, min(int(comp), row.count - 1))
    text = noodlesValues.format_component(row.components[comp], row.type_name)
    session._valueEditTarget = (nodeId, propertyName, comp)
    session._valueEditInput.text = text
    session._valueEditInput.cursor_position = len(text)
    session._valueEditFresh = True
    session.viewModel.edit.value_error = False
    session.update()


def _cancelValueEdit(session):
    """Close the editor without authoring anything."""
    session._valueEditTarget = None
    session._valueEditInput.clear()
    session._valueEditFresh = True
    session.viewModel.edit.value_error = False
    session.update()


def _commitValueEdit(session):
    """Parse and author the typed value. False means "still open".

    A recoverable objection -- text that is not a number, a token that is
    not in ``allowedTokens`` -- leaves the editor open so the typo can be
    fixed, exactly as ``_commitRename`` does for a fixable name.
    """
    target = session._valueEditTarget
    if target is None:
        return True
    nodeId, propertyName, comp = target
    row = session._findValueRow(nodeId, propertyName)
    if row is None:
        session._cancelValueEdit()
        return True

    text = session._valueEditInput.text
    ok, value = noodlesValues.parse_component(text, row.type_name)
    if not ok:
        # The editor stays open with the error tint on its outline: the
        # typo is fixable, and closing it would throw away what was typed.
        session.viewModel.edit.value_error = True
        session._showWarningPopup(
            "%r is not a %s" % (text.strip(), row.type_name)
        )
        return False
    if row.kind == noodlesValues.KIND_TOKEN_ENUM and row.tokens:
        if value not in row.tokens:
            session.viewModel.edit.value_error = True
            session._showWarningPopup(
                "%s is not one of: %s" % (value, ", ".join(row.tokens))
            )
            return False

    old = tuple(row.components)
    new = noodlesValues.apply_delta(old, comp, value, row.type_name)
    session._valueEditTarget = None
    session._valueEditInput.clear()
    session._valueEditFresh = True
    session.viewModel.edit.value_error = False
    if new == old:
        session.update()
        return True

    state = {
        "nodeId": nodeId,
        "primPath": _stage_source.node_id_prim_path(nodeId),
        "prop": propertyName,
        "time": session._currentTimeCode,
    }
    written, reason = session._writeValueComponents(state, new, warn=True)
    if not written:
        session._showWarningPopup("%s: %s" % (propertyName, reason))
        session._startValueFlash(nodeId, propertyName, "error")
        return True
    session._startValueFlash(nodeId, propertyName, "commit")
    session.update()
    return True


def _advanceValueEdit(session, backwards=False):
    """Tab: commit, then open the next editable cell, wrapping."""
    target = session._valueEditTarget
    if target is None:
        return
    nodeId, propertyName, comp = target
    if not session._commitValueEdit():
        return  # the value did not parse; stay where the typo is
    cells = session._editableValueCells(nodeId)
    if not cells:
        return
    try:
        index = cells.index((propertyName, comp))
    except ValueError:
        index = -1 if backwards else 0
    else:
        index = (index + (-1 if backwards else 1)) % len(cells)
    nextProp, nextComp = cells[index]
    session._beginValueEdit(nodeId, nextProp, nextComp)


def _commitTokenPopup(session):
    popup = session._tokenPopup
    session._tokenPopup = None
    if popup is None:
        return
    item = session._tokenPopupList.get_selected_item()
    if item is None:
        session.update()
        return
    new = (str(item.name),)
    old = tuple(popup["original"])
    if new == old:
        session.update()
        return
    ok, reason = session._writeValueComponents(popup, new, warn=True)
    if not ok:
        session._showWarningPopup("%s: %s" % (popup["prop"], reason))
        session.update()
        return
    session._startValueFlash(popup["nodeId"], popup["prop"], "commit")
    session.update()

def _refresh_value(path, session):
    node = session.nodes.get(str(path.GetPrimPath()))
    if node is not None and hasattr(node, 'invalidate_value_row'):
        node.invalidate_value_row(path.name)


def _refresh_connections(session, order=()):
    session._invalidateBackReferenceLinkDataCache()
    session.linksChanged = True
    session._rebuildLinks()
    if order:
        positions = {key: index for index, key in enumerate(order)}
        ordered = iter(sorted((link for link in session.links if LinkKey.from_link(link) in positions),
                              key=lambda link: positions[LinkKey.from_link(link)]))
        links = [next(ordered) if LinkKey.from_link(link) in positions else link
                 for link in session.links]
        if any(a is not b for a, b in zip(links, session.links)):
            session.links[:] = links
            _selection.reconcile(session)
            _refresh_visual_state(session, repaint=False)
    session.update()


def _ends_from_link(link):
    key = LinkKey.from_link(link)
    owner = getattr(link, 'propertyOwnerNodeId', '')
    return intents.LinkEndpoints(
        key.source_id, link.sourcePort, key.target_id, link.targetPort,
        getattr(link, 'sourcePropertyName', ''), getattr(link, 'targetPropertyName', ''),
        key.owner_property if owner else '', key.kind == 'relationship')


def _reload_schema_graph(session):
    session._reloadCurrentGraph()


@dataclass(frozen=True)
class ReconnectCapture:
    endpoints: intents.LinkEndpoints
    order: tuple[LinkKey, ...]


def _capture_reconnect(session, link):
    graph = getattr(session, 'nodeGraph', None)
    if graph is not None and _stage_source.is_stage(graph.getStage()):
        return ReconnectCapture(_ends_from_link(link), tuple(map(LinkKey.from_link, session.links)))
    return None


def _reconnect_command_args(capture, new, additional_old=()):
    if not isinstance(capture, ReconnectCapture):
        capture = ReconnectCapture(intents.LinkEndpoints(*capture), ())
    return capture.endpoints, new, additional_old, capture.order


def _reconnect_endpoints(session):
    capture = getattr(session, '_reconnectCapture', None)
    if isinstance(capture, ReconnectCapture):
        return capture
    return ReconnectCapture(intents.LinkEndpoints(
        session._reconnectOldSourceNodeId, session._reconnectOldSourcePort,
        session._reconnectOldTargetNodeId, session._reconnectOldTargetPort,
        session._reconnectOldSourcePropertyName, session._reconnectOldTargetPropertyName), ())


def _dispatch_connection(session, intent, reconnect_state=None):
    try:
        result = _view_editor(session).execute(intent)
    except (RuntimeError, Tf.ErrorException) as error:
        Tf.Warn(str(error))
        _refresh_connections(session, getattr(intent, "prior_order", ()))
        result = False
    if reconnect_state is not None and session._reconnectingLink:
        session._clearReconnectState()
    return result
