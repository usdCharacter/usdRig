#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The Editor: every authored USD edit is an intent, journaled and recorded.

The Editor takes the document (a ``stage`` callable), its ports and an
intent registry. It never sees a view: what a canvas has to do around an
edit (show the new node, follow a rename, drop deleted links, refresh a
value row) goes through the ``EditObserver`` port, which the host
implements. Each handler

* captures the ``EditSite`` the edit is authored at,
* opens a ``transaction`` (notices held by the observer, the edit target
  set, every mutation journaled before it runs, so a failure rolls back),
* authors through ``authoring``, and
* hands ``record(stage, description, replay)`` a replay
  ``replay(forward, observer)`` that re-resolves the recorded site, so an
  undo from another view never follows that view's current edit target.

A replay returns True when it reconciled the invoking observer in place;
anything else asks the host to reload.
"""

from contextlib import contextmanager
from dataclasses import replace
from functools import partial
from threading import get_ident
from typing import Protocol

from pxr import Gf, Sdf, Tf, Usd

from UsdNoodles import noodlesValues
from UsdNoodles.apiSchemas import ALREADY_PRESENT, APPLIED

from . import authoring, intents
from .journal import (
    EditSite,
    Journal,
    apply_patches,
    changed,
    find_layer,
    journal_layer,
    layer_patch,
    opinion_patches,
    resolve_patches,
    transaction,
)


class EditObserver(Protocol):
    """What the host does around an edit; the Editor never sees a view.

    Every method that takes a ``journal`` registers the inverse of what it
    changes with ``journal.before`` (and post-commit work with
    ``journal.defer``), so a failed edit restores the host as well. Values
    it returns as tokens (``capture_visual``, ``remove_visual``,
    ``deleted``) are opaque to the Editor and handed back to the replays.
    """

    def stage(self): ...
    def suppressed(self): ...
    def activated(self, intent, paths, journal): ...
    def created(self, intent, path, journal): ...
    def create_replay(self, path, forward): ...
    def rename(self, remap, intent=None, result=None): ...
    def value_changed(self, path): ...
    def reload(self): ...
    def link_order(self): ...
    def connections_changed(self, order=()): ...
    def remove_visual(self, intent, journal): ...
    def capture_visual(self, journal): ...
    def link_removed(self, record): ...
    def deleted(self, paths, changed, journal): ...
    def replay_visual(self, source, result, journal): ...
    def node_position(self, node_id): ...
    def positions_begin(self, starts, journal): ...
    def positions_written(self, positions): ...
    def positions_replayed(self, positions, journal): ...


def _prim_path(node_id):
    """The prim-path half of a node id (``/Prim#pin`` -> ``/Prim``)."""
    return node_id.split("#", 1)[0]


def _no_warning(stage):
    return None


class Editor:
    """Owner-thread dispatch; ports are used only during the initiating edit.

    ``stage`` returns the document's stage, ``observer`` the current
    ``EditObserver``, and ``record(stage, description, replay)`` pushes a
    finished edit onto the stage's history. ``library_for(prim)`` is the
    node-library registry's lookup and ``warn(stage)`` the edit-target
    warning; ``edit_target`` and ``author`` default to the stage's edit
    target and ``PrimAuthor.create_node_prim``.
    """

    def __init__(self, *, stage, observer, record, library_for=None, warn=None,
                 edit_target=None, author=None, registry=None):
        self.stage = stage
        self.observer = observer
        self.record = record
        self.library_for = library_for or (lambda prim: None)
        self.warn = warn or _no_warning
        self.edit_target = edit_target or (lambda: self.stage().GetEditTarget())
        self.author = author or authoring.PrimAuthor.create_node_prim
        self.registry = registry if registry is not None else intents.CommandRegistry()
        self._thread = get_ident()
        self._handlers = {}
        for kind, handler in ((intents.Activate, self._activate),
                              (intents.Create, self._create),
                              (intents.Rename, self._rename),
                              (intents.RemoveVisual, self._remove_visual),
                              (intents.EditSticker, self._edit_sticker),
                              (intents.SetValue, self._set_value),
                              (intents.Schema, self._schema),
                              (intents.Delete, self._delete),
                              (intents.SetPositions, self._set_positions),
                              (intents.SetExpansion, self._set_expansion),
                              (intents.SavePositions, self._save_positions),
                              (intents.PreviewValue, self._preview_value),
                              (intents.EndValuePreview, self._end_value_preview),
                              *((kind, self._edit_connections)
                                for kind in (intents.Connect, intents.Disconnect,
                                             intents.Replace, intents.Reconnect))):
            self.registry.register(kind, handler)
            self._handlers[kind] = handler

    def execute(self, intent):
        # The editor's own edits bypass the shared registry, so a UI gesture
        # dispatches only the intent the UI sent.
        if get_ident() != self._thread:
            raise RuntimeError("Editor is confined to its owner thread")
        handler = self._handlers.get(type(intent))
        return handler(intent) if handler else self.registry.dispatch(intent)

    @contextmanager
    def creation_author(self, author):
        previous, self.author = self.author, author
        try:
            yield
        finally:
            self.author = previous

    def creation_library(self, library):
        """Create nodes as *library* describes them (``NodeLibrary.node_spec``).

        A library that describes no spec authors through its own
        ``create_node``, inside the same transaction.
        """
        return self.creation_author(partial(_library_author, library))

    def _context(self, paths):
        stage = self.stage()
        if not stage:
            raise RuntimeError("No stage to edit")
        site = EditSite.capture(stage, self.edit_target(), paths)
        return stage, site, self.observer()

    def _activate(self, intent):
        paths = tuple(dict.fromkeys(intent.paths))
        stage, site, observer = self._context(paths)
        target = site.resolve(stage)
        records = tuple((path, authoring.capture_activation_at(target, path), intent.state)
                        for path in paths)
        if not records:
            return
        if any(not prim or prim.IsPseudoRoot() or prim.IsInstanceProxy()
               for prim in (stage.GetPrimAtPath(path) for path in paths)):
            raise RuntimeError("Cannot author activation for this prim")
        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            for _, edit, value in records:
                journal.before(partial(authoring.activation_step, edit, edit.before))
                authoring.activation_step(edit, value)
            observer.activated(intent, paths, journal)
            self.record(stage, 'Activate Nodes' if intent.state else 'Delete Selected',
                        partial(_activate_replay, site, records))

    def _create(self, intent):
        stage, site, observer = self._context((intent.parent,))
        target = site.resolve(stage)
        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            backup = journal_layer(journal, target.GetLayer())
            path = self.author(stage, Sdf.Path(intent.parent), intent.type,
                               Gf.Vec2d(*intent.position))
            if not path:
                raise RuntimeError(f"Failed to create {intent.type}")
            path = Sdf.Path(path)
            site = EditSite.capture(stage, target, (path,))
            spec_path = target.MapToSpecPath(path)
            if not spec_path or not target.GetLayer().GetPrimAtPath(spec_path):
                raise RuntimeError("Failed to get created prim")
            edit = authoring.capture_activation_at(target, path)
            old = backup.GetPrimAtPath(edit.path)
            prior = old.GetInfo("active") if old and old.HasInfo("active") else None
            record = replace(edit, before=prior)
            observer.created(intent, path, journal)
            self.record(stage, f'Create Node: {intent.type}', partial(
                _create_replay, site, path, record))
        return path

    def _rename(self, intent):
        old = Sdf.Path(intent.parent).AppendChild(intent.old)
        stage, site, observer = self._context((old,))
        prim = stage.GetPrimAtPath(old)
        status, message = authoring.validate_new_name(prim, intent.new)
        if status != authoring.RENAMED:
            return status, None, message
        new = old.ReplaceName(intent.new)
        target = site.resolve(stage)
        site = EditSite.capture(stage, target, (old, new))
        editor, message = authoring.prepare_rename(stage, prim, intent.new)
        if editor is None:
            return authoring.REFUSED, None, message
        layers = tuple(editor.GetLayersToEdit())
        for layer in layers:
            find_layer(stage, layer.identifier)
        remap = ((str(old), str(new)),)
        visual = observer.rename(dict(remap), intent, new)
        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            visual.begin(journal)
            before = tuple(journal_layer(journal, layer) for layer in layers)
            if not editor.ApplyEdits():
                raise RuntimeError("the rename could not be applied")
            mapped_old, mapped_new = (spec_path for _, spec_path in site.paths)
            records = tuple(layer_patch(layer, backup,
                                        mapped_old if backup.GetPrimAtPath(mapped_old) else old,
                                        mapped_new if backup.GetPrimAtPath(mapped_old) else new)
                            for layer, backup in zip(layers, before))
            visual.finish(journal)
            self.record(stage, f'Rename: {intent.old} -> {intent.new}',
                        partial(_rename_replay, site, records, remap))
        return authoring.RENAMED, new, ''

    def _edit_sticker(self, intent):
        path = Sdf.Path(intent.path)
        stage, site, observer = self._context((path,))
        prim = stage.GetPrimAtPath(path)
        if not prim or prim.IsInstanceProxy():
            raise RuntimeError(f"Cannot edit backdrop {intent.path}")
        target = site.resolve(stage)
        self.warn(stage)
        with transaction(stage, target, observer.suppressed) as journal:
            layer = target.GetLayer()
            backup = journal_layer(journal, layer)
            authoring.PrimAuthor.author_backdrop(prim, intent.name, intent.position, intent.size)
            patches = opinion_patches({layer: backup})
            if changed(patches):
                # Replays reload the graph so the backdrop rereads its prim.
                self.record(stage, 'Edit Backdrop', partial(
                    _replay_opinions, (site,), patches, _reload))

    def _remove_visual(self, intent):
        stage, site, observer = self._context(())
        with transaction(stage, site.resolve(stage), observer.suppressed) as journal:
            before, after, removed = observer.remove_visual(intent, journal)
            if before is not None:
                self.record(stage, 'Remove Nodes', partial(
                    _visual_replay, site, before, after))
            return removed

    def _set_value(self, intent):
        stage = self.stage()
        if not stage:
            return False, 'no stage'
        observer = self.observer()
        path = Sdf.Path(intent.property)
        target = stage.GetEditTarget()
        try:
            site = EditSite.capture(stage, target, (path,))
            layer = target.GetLayer()
            mode, time = intent.mode, intent.time
            if time is not None and not isinstance(time, Usd.TimeCode):
                time = Usd.TimeCode(time)
            with transaction(stage, target, observer.suppressed) as journal:
                backup = journal_layer(journal, layer)
                ok, reason = authoring.write_value(
                    stage, stage.GetPrimAtPath(path.GetPrimPath()), path.name,
                    intent.components, time, mode=mode, warn=self.warn)
                if not ok:
                    journal.rollback()
                    return False, reason
                refresh = partial(_value_changed, path)
                patches = opinion_patches({layer: backup})
                if changed(patches):
                    self.record(stage, f'Set {path}', partial(
                        _replay_opinions, (site,), patches, refresh))
                journal.defer(partial(refresh, observer))
        except (RuntimeError, Tf.ErrorException) as error:
            return False, str(error)
        return True, ''

    def _schema(self, intent):
        stage = self.stage()
        observer = self.observer()
        paths = (intent.path,) if isinstance(intent.path, str) else intent.path
        target = stage.GetEditTarget()
        site = EditSite.capture(stage, target, paths)
        applied, skipped, already = [], [], 0
        with transaction(stage, target, observer.suppressed) as journal:
            layer = target.GetLayer()
            backup = journal_layer(journal, layer)
            for path in paths:
                prim = stage.GetPrimAtPath(path)
                if not prim or prim.IsInstanceProxy():
                    skipped.append((path, 'prim is not editable'))
                    continue
                if intent.action == 'remove':
                    api, _, instance = intent.api.partition(':')
                    if authoring.remove_from_prim(prim, api, instance):
                        applied.append((path, instance))
                    continue
                status, instance, reason = authoring.apply_to_prim(prim, intent.api)
                if status == APPLIED:
                    applied.append((path, instance))
                elif status == ALREADY_PRESENT:
                    already += 1
                else:
                    skipped.append((prim.GetName(), reason))
            if applied:
                patches = opinion_patches({layer: backup})
                if changed(patches):
                    self.record(stage, f'{intent.action.title()} {intent.api}', partial(
                        _replay_opinions, (site,), patches, _reload))
                journal.defer(partial(_reload, observer))
        return applied, already, skipped

    def _edit_connections(self, intent):
        stage = self.stage()
        if not stage:
            raise RuntimeError('No stage to edit')
        observer = self.observer()
        target = stage.GetEditTarget()
        if isinstance(intent, intents.Connect):
            old, new, label = (), intent.endpoints, 'Create Connection'
        elif isinstance(intent, intents.Disconnect):
            old, new, label = (intent.endpoints,), None, intent.description
        else:
            old, new = (intent.old, *getattr(intent, 'additional_old', ())), intent.new
            label = 'Reconnect' if isinstance(intent, intents.Reconnect) else 'Create Connection'
        self.warn(stage)
        writes = [write for ends in dict.fromkeys(old) if ends != new
                  for write in authoring.prepare_connection(stage, ends, False, self.library_for)]
        if new is not None:
            writes.extend(authoring.prepare_connection(stage, new, True, self.library_for))
        sites = tuple(write[0] for write in writes)
        orders = [getattr(intent, "prior_order", ()) or observer.link_order(), ()]

        def refresh(observer):
            observer.connections_changed()
            orders[1] = observer.link_order()

        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            backups = {}
            for site in sites:
                layer = site.target.GetLayer()
                if layer not in backups:
                    backups[layer] = journal_layer(journal, layer)
            for write in writes:
                authoring.write_connection(write)
            patches = opinion_patches(backups)
            if changed(patches):
                self.record(stage, label, partial(_replay_connections, sites, patches, orders))
            journal.defer(partial(refresh, observer))
        return True

    def _delete(self, intent):
        stage = self.stage()
        if not stage:
            return 0, 0
        observer = self.observer()
        target = stage.GetEditTarget()
        paths = tuple(intent.paths)
        site = EditSite.capture(stage, target, paths)
        if any(prim.IsPseudoRoot() or prim.IsInstanceProxy()
               for prim in (stage.GetPrimAtPath(path) for path in paths)):
            raise RuntimeError("Cannot author activation for this prim")
        removals = tuple(
            (link.record, authoring.prepare_connection(
                stage, link.endpoints, False, self.library_for,
                removal_target=_layer_target(stage, target, link.layer)))
            for link in intent.links)
        sites = tuple(write[0] for _, writes in removals for write in writes)
        link_count = len(removals)
        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            before = observer.capture_visual(journal)
            layers = {}
            for record, writes in removals:
                for write in writes:
                    layer = write[0].target.GetLayer()
                    if layer.identifier not in layers:
                        layers[layer.identifier] = (layer, journal_layer(journal, layer))
                    authoring.write_connection(write)
                observer.link_removed(record)
            empty = Sdf.Path.emptyPath
            patches = tuple(layer_patch(layer, backup, empty, empty)
                            for layer, backup in layers.values())
            edits = tuple((path, authoring.capture_activation_at(target, path), False)
                          for path in paths)
            for _, edit, value in edits:
                journal.before(partial(authoring.activation_step, edit, edit.before))
                authoring.activation_step(edit, value)
            after = observer.deleted(paths if edits else (), bool(edits or link_count), journal)
            if edits or link_count:
                self.record(stage, 'Delete Selected', partial(
                    _delete_replay, site, sites, edits, patches, before, after))
        return len(edits), link_count

    def _set_positions(self, intent):
        stage = self.stage()
        if not stage:
            raise RuntimeError("No stage to edit")
        observer = self.observer()
        target = stage.GetEditTarget()
        start = dict(intent.start)
        entries = []
        for key, pos in intent.positions:
            current = observer.node_position(key)
            if current is None:
                continue
            prim = stage.GetPrimAtPath(_prim_path(key))
            path = (prim.GetPath() if prim and not prim.IsPseudoRoot()
                    and not prim.IsInstanceProxy() else None)
            entries.append((key, path, tuple(start.get(key, current)), tuple(pos)))
        site = EditSite.capture(stage, target, tuple(
            path.AppendProperty(authoring.POSITION) for _, path, _, _ in entries if path))
        old = tuple(authoring.PositionOpinion.capture(target, path) if path else None
                    for _, path, _, _ in entries)
        with transaction(stage, target, observer.suppressed, batch=True) as journal:
            observer.positions_begin(tuple((key, pos) for key, _, pos, _ in entries), journal)
            for opinion in old:
                if opinion is not None:
                    journal.before(opinion.restore)
            for key, path, _, end in entries:
                # A drag warned per node, instance proxies included.
                if intent.warn and stage.GetPrimAtPath(_prim_path(key)).IsValid():
                    self.warn(stage)
                if path is not None:
                    authoring.write_node_position(stage.GetPrimAtPath(path), end)
            observer.positions_written(tuple((key, end) for key, _, _, end in entries))
            records = tuple((key, before,
                             authoring.PositionOpinion.capture(target, path) if path else None,
                             begin, end)
                            for (key, path, begin, end), before in zip(entries, old))
            if records and intent.description:
                self.record(stage, intent.description,
                            partial(_position_replay, site, records))

    def _set_expansion(self, intent):
        stage = self.stage()
        prim = stage.GetPrimAtPath(intent.path) if stage else None
        if not authoring.can_author_expansion(prim):
            return False
        self.warn(stage)
        return authoring.write_expansion_state(prim, intent.collapsed)

    def _save_positions(self, intent):
        stage = self.stage()
        if not stage:
            raise RuntimeError("No stage to edit")
        layer = Sdf.Layer.Find(intent.layer)
        if layer is None:
            raise RuntimeError(f"Layer to save is unavailable: {intent.layer}")
        previous = stage.GetEditTarget()
        with Sdf.ChangeBlock():
            stage.SetEditTarget(layer)
            journal = Journal()
            journal_layer(journal, layer)
            try:
                for path, position in intent.positions:
                    authoring.write_node_position(stage.GetPrimAtPath(path), position)
            except BaseException:
                journal.rollback()
                raise
            finally:
                stage.SetEditTarget(previous)

    def _preview_value(self, intent):
        """One drag step, authored live; the view holds notices meanwhile."""
        stage = self.stage()
        path = Sdf.Path(intent.property)
        attr = stage.GetAttributeAtPath(path) if stage else None
        target = stage.GetEditTarget() if stage else None
        preview = intent.preview
        if preview is not None:
            opinion = preview.opinion
            if (target != preview.target or not attr
                    or opinion.path != target.MapToSpecPath(attr.GetPath())
                    or not opinion.matches(opinion.path)):
                return False, '', intents.STALE_PREVIEW
            current = preview
        elif attr:
            time = noodlesValues.value_write_time(attr, intent.time, intent.mode)
            current = authoring.ValuePreview(
                authoring.ValuePreviewOpinion(target, attr, time), target,
                "default" if time.IsDefault() else "animation")
            if intent.started is not None:
                intent.started(current)
        else:
            current = None
        if not stage:
            return False, 'no stage', preview
        ok, reason = authoring.write_value(
            stage, stage.GetPrimAtPath(path.GetPrimPath()), path.name, intent.components,
            intent.time, mode=current.mode if current is not None else intent.mode,
            on_authored=current.opinion.capture if current is not None else None)
        if not ok:
            return False, reason, preview
        return True, '', current

    def _end_value_preview(self, intent):
        """Restore the preview, or record it as one step (True when recorded)."""
        preview = intent.preview
        if not intent.commit:
            try:
                preview.opinion.restore()
                return False
            except (RuntimeError, Tf.ErrorException) as error:
                Tf.Warn(f"Could not cancel value preview; recording undo: {error}")
                return self._record_preview(preview, intent.watch)
        recorded = self._record_preview(preview, intent.watch)
        if recorded:
            self.warn(self.stage())
        return recorded

    def _record_preview(self, preview, watch):
        opinion = preview.opinion
        path = opinion.path
        if opinion.preview == opinion.original or not opinion.matches(path):
            return False
        stage = self.stage()
        target = preview.target
        watched = (watch(stage, opinion.scene_path, target) if watch is not None
                   else _StaticWatch(str(opinion.scene_path)))
        self.record(stage, "Set %s" % path,
                    partial(_value_preview_replay, opinion, target, watched))
        return True


def _library_author(library, stage, parent_path, prim_type, position):
    """Author a node as *library* describes it, or let it author its own."""
    describe = getattr(library, "node_spec", None)
    spec = describe(stage, prim_type) if describe is not None else None
    if spec is not None:
        return authoring.PrimAuthor.create_from_spec(stage, parent_path, spec, position)
    return library.create_node(stage, parent_path, prim_type, position)


class _StaticWatch:
    """A property watch for an observer that follows no renames."""

    replayDeclaration = None

    def __init__(self, path):
        self.path = path


def _value_preview_replay(opinion, target, watch, forward, observer):
    scene_path = watch.path
    if not scene_path:
        return
    if forward:
        opinion.redo(observer.stage(), scene_path, watch.replayDeclaration)
    elif target.MapToSpecPath(Sdf.Path(scene_path)) == opinion.path:
        opinion.restore(watch.replayDeclaration)


def _layer_target(stage, target, layer_id):
    """The edit target for *layer_id*: *target* itself when it is that layer."""
    if not layer_id:
        return None
    layer = find_layer(stage, layer_id)
    return target if layer == target.GetLayer() else stage.GetEditTargetForLocalLayer(layer)


def _reload(observer):
    observer.reload()


def _value_changed(path, observer):
    observer.value_changed(path)


def _activate_replay(site, records, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    with transaction(stage, target, observer.suppressed, batch=True) as journal:
        for path, edit, after in records if forward else reversed(records):
            current = authoring.capture_activation_at(target, path)
            journal.before(partial(authoring.activation_step, current, current.before))
            authoring.activation_step(edit, after if forward else edit.before)


def _create_replay(site, path, edit, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    visual = observer.create_replay(path, forward)
    with transaction(stage, target, observer.suppressed, batch=True) as journal:
        current = authoring.capture_activation_at(target, path)
        if not target.GetLayer().GetPrimAtPath(edit.path):
            raise RuntimeError(f"Created spec is missing: {edit.path}")
        journal.before(partial(authoring.activation_step, current, current.before))
        authoring.activation_step(edit, forward)
        if visual is not None:
            visual(journal)
            return True


def _rename_replay(site, records, path_map, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    steps = resolve_patches(stage, records, forward)
    remap = dict(path_map) if forward else {new: old for old, new in path_map}
    visual = observer.rename(remap)
    with transaction(stage, target, observer.suppressed, batch=True) as journal:
        visual.begin(journal)
        apply_patches(steps, forward, journal)
        visual.finish(journal)
    return True


def _replay_opinions(sites, patches, refresh, forward, observer):
    stage = observer.stage()
    targets = [site.resolve(stage) for site in sites]
    steps = resolve_patches(stage, patches, forward)
    with transaction(stage, targets[0], observer.suppressed, batch=True) as journal:
        apply_patches(steps, forward, journal)
        journal.defer(partial(refresh, observer))
    return True


def _replay_connections(sites, patches, orders, forward, observer):
    def refresh(observer):
        observer.connections_changed(orders[int(forward)])

    return _replay_opinions(sites, patches, refresh, forward, observer)


def _visual_replay(site, before, after, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    source, result = (before, after) if forward else (after, before)
    with transaction(stage, target, observer.suppressed) as journal:
        observer.replay_visual(source, result, journal)
    return True


def _delete_replay(site, link_sites, edits, patches, before, after, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    for link_site in link_sites:
        link_site.resolve(stage)
    steps = resolve_patches(stage, patches, forward)
    with transaction(stage, target, observer.suppressed, batch=True) as journal:
        if forward:
            apply_patches(steps, forward, journal)
        for path, edit, value in edits if forward else reversed(edits):
            current = authoring.capture_activation_at(target, path)
            journal.before(partial(authoring.activation_step, current, current.before))
            authoring.activation_step(edit, value if forward else edit.before)
        if not forward:
            apply_patches(steps, forward, journal)
        observer.replay_visual(before if forward else after,
                               after if forward else before, journal)
    return True


def _position_replay(site, records, forward, observer):
    stage = observer.stage()
    target = site.resolve(stage)
    with transaction(stage, target, observer.suppressed, batch=True) as journal:
        for node_id, old, new, _, _ in records if forward else reversed(records):
            if old is not None:
                current = authoring.PositionOpinion.capture(target, _prim_path(node_id))
                journal.before(current.restore)
                (new if forward else old).restore()
        observer.positions_replayed(tuple(
            (node_id, after if forward else before)
            for node_id, _, _, before, after in records), journal)
    return True
