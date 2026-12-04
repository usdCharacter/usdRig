#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Edit sites, the rollback journal and layer patches.

Every authored edit runs inside ``transaction``: the stage's notices are held
by the caller's ``suppressed`` context, the edit target is set for the edit,
and each mutation registers its inverse on the ``Journal`` before it runs,
so a failure rolls the layers (and whatever the observer journaled) back to
where they started. ``EditSite`` pins a recorded edit to the layer and spec
paths it was authored at, so a replay never follows the invoking view's
current edit target. Layer patches (``layer_patch``) record field-level
before/after values of one layer, which replays apply in either direction.
"""

from contextlib import contextmanager
from dataclasses import dataclass
from functools import partial
from weakref import ref

from pxr import Sdf, Usd


@dataclass(frozen=True)
class EditSite:
    """Use the recorded mapping, never the invoking view's current target."""

    stage_ref: object
    layer_id: str
    target: object
    paths: tuple

    @classmethod
    def capture(cls, stage, target, paths):
        layer = target.GetLayer()
        if not layer:
            raise RuntimeError("No authoring layer")
        pairs = tuple((Sdf.Path(p), target.MapToSpecPath(Sdf.Path(p))) for p in paths)
        site = cls(ref(stage), layer.identifier, target, pairs)
        site.resolve(stage)
        return site

    def resolve(self, stage):
        if not stage or self.stage_ref() != stage:
            raise RuntimeError("Edit belongs to a different stage")
        layer = find_layer(stage, self.layer_id)
        if layer != self.target.GetLayer():
            raise RuntimeError(f"Authoring layer was replaced: {self.layer_id}")
        for path, mapped in self.paths:
            if not mapped or self.target.MapToSpecPath(path) != mapped:
                raise RuntimeError(f"Cannot map {path} into {self.layer_id}")
        return self.target


def find_layer(stage, identifier):
    for layer in (*stage.GetLayerStack(), *stage.GetUsedLayers()):
        if layer.identifier == identifier and not stage.IsLayerMuted(identifier):
            if not layer.permissionToEdit:
                raise RuntimeError(f"Authoring layer is not editable: {identifier}")
            return layer
    raise RuntimeError(f"Authoring layer is unavailable: {identifier}")


class Journal:
    """Register an inverse before every mutation, including the current step."""

    def __init__(self):
        self._restore = []
        self._deferred = []

    def before(self, restore):
        self._restore.append(restore)

    def defer(self, call):
        """Visual-only work for after the commit, when new prims compose."""
        self._deferred.append(call)

    def run_deferred(self):
        pending, self._deferred = self._deferred, []
        for call in pending:
            call()

    def rollback(self):
        errors = []
        pending, self._restore = self._restore, []
        self._deferred = []
        with Sdf.ChangeBlock():
            for restore in reversed(pending):
                try:
                    restore()
                except Exception as error:
                    errors.append(error)
        if errors:
            raise ExceptionGroup("Could not restore edit journal", errors)


@contextmanager
def transaction(stage, target, suppressed, *, batch=False):
    """Run one edit at *target* with notices held by *suppressed*.

    ``suppressed`` is a context manager factory (the observer's); it is
    entered before the journal opens and left after deferred work has run,
    whether the edit commits or rolls back.
    """
    journal = Journal()
    with suppressed():
        if batch:
            # Only prepared Sdf edits and model work independent of composition.
            with batched(journal), Usd.EditContext(stage, target):
                yield journal
        else:
            with Usd.EditContext(stage, target):
                try:
                    yield journal
                except BaseException:
                    journal.rollback()
                    raise
        # Notices are released and the target restored; deferred visual work
        # runs with the stage composed. SDF and history are already consistent.
        journal.run_deferred()


@contextmanager
def batched(journal):
    with Sdf.ChangeBlock():
        try:
            yield
        except BaseException:
            journal.rollback()
            raise


def backup_layer(layer):
    copy = Sdf.Layer.CreateAnonymous()
    copy.TransferContent(layer)
    return copy


def journal_layer(journal, layer):
    backup = backup_layer(layer)
    journal.before(partial(layer.TransferContent, backup))
    return backup


ABSENT = object()
LIST_FIELDS = {'targetPaths': 'targetPathList', 'connectionPaths': 'connectionPathList'}


def set_spec_field(spec, key, value):
    """Restore a single authored field, including a full Sdf path list op."""
    if isinstance(key, tuple) and key[0] == "timeSamples":
        time = key[1]
        if value is ABSENT:
            spec.layer.EraseTimeSample(spec.path, time)
        else:
            spec.layer.SetTimeSample(spec.path, time, value)
    elif key in LIST_FIELDS:
        proxy = getattr(spec, LIST_FIELDS[key])
        proxy.ClearEdits()
        if value is ABSENT:
            return
        if value.isExplicit:
            proxy.ClearEditsAndMakeExplicit()
            proxy.explicitItems = value.explicitItems
        else:
            for bucket in ('addedItems', 'prependedItems', 'appendedItems',
                           'deletedItems', 'orderedItems'):
                setattr(proxy, bucket, getattr(value, bucket))
    elif value is ABSENT:
        spec.ClearInfo(key)
    else:
        spec.SetInfo(key, value)


def _spec_fields(layer):
    return subtree_fields(layer, Sdf.Path.absoluteRootPath)


def layer_patch(layer, backup, old_path, new_path):
    """The field-level difference between *backup* and *layer*.

    A namespace move from *old_path* to *new_path* is recorded as a move,
    so its fields are compared at their new paths; pass the empty path
    twice for a patch without a move.
    """
    before, after = _spec_fields(backup), _spec_fields(layer)
    moved = old_path in before and new_path in after and old_path not in after
    changes = []
    matched = set()
    removed = set()
    for path, fields in before.items():
        new = path.ReplacePrefix(old_path, new_path) if moved else path
        if new not in after:
            removed.add(path)
            continue
        matched.add(new)
        for key in sorted(fields.keys() | after[new].keys()):
            old_value = fields.get(key, ABSENT)
            new_value = after[new].get(key, ABSENT)
            if key == 'timeSamples':
                old_samples = {} if old_value is ABSENT else old_value
                new_samples = {} if new_value is ABSENT else new_value
                for time in sorted(old_samples.keys() | new_samples.keys()):
                    previous = old_samples.get(time, ABSENT)
                    current = new_samples.get(time, ABSENT)
                    if previous != current:
                        changes.append((path, new, (key, time), previous, current))
            elif old_value != new_value:
                changes.append((path, new, key, old_value, new_value))
    created = after.keys() - matched
    existence = []
    for paths, source, added in ((removed, backup, False), (created, layer, True)):
        snapshot = Sdf.Layer.CreateAnonymous() if paths else None
        for path in sorted(paths):
            if any(prefix in paths for prefix in path.GetPrefixes()[:-1]):
                continue
            copy_spec(source, snapshot, path)
            existence.append((path, snapshot, added))
    return layer.identifier, moved, old_path, new_path, tuple(changes), tuple(existence)


def opinion_patches(backups):
    """One move-free ``layer_patch`` per ``{layer: backup}``."""
    empty = Sdf.Path.emptyPath
    return tuple(layer_patch(layer, backup, empty, empty)
                 for layer, backup in backups.items())


def changed(patches):
    """True when any patch changes a field or a spec's existence."""
    return any(record[-2] or record[-1] for record in patches)


def copy_spec(source, target, path):
    parent = path.GetParentPath()
    if parent != Sdf.Path.absoluteRootPath and not target.GetPrimAtPath(parent):
        Sdf.CreatePrimInLayer(target, parent)
    if not Sdf.CopySpec(source, path, target, path):
        raise RuntimeError(f"Cannot copy spec {path}")


def remove_spec(layer, path):
    if not layer.GetObjectAtPath(path):
        return
    batch = Sdf.BatchNamespaceEdit()
    batch.Add(path, Sdf.Path.emptyPath)
    if not layer.Apply(batch):
        raise RuntimeError(f"Cannot remove spec {path}")


def subtree_fields(layer, root):
    fields = {}

    def visit(path):
        if path.IsTargetPath():
            return  # List proxies own these child specs.
        spec = layer.GetObjectAtPath(path)
        if spec:
            fields[path] = {key: spec.GetInfo(key) for key in spec.ListInfoKeys()}

    layer.Traverse(root, visit)
    return fields


def resolve_patches(stage, records, forward):
    steps = []
    for identifier, moved, old, new, fields, existence in records if forward else reversed(records):
        layer = find_layer(stage, identifier)
        batch = None
        if moved:
            batch = Sdf.BatchNamespaceEdit()
            # ``same`` keeps the spec where it stood among its siblings, as
            # the namespace editor's own rename did; the default index
            # would move it to the end of its parent's children.
            batch.Add(old if forward else new, new if forward else old,
                      Sdf.NamespaceEdit.same)
            if not layer.CanApply(batch):
                raise RuntimeError(f"Cannot replay namespace edit on {identifier}")
        for before_path, after_path, _, _, _ in fields:
            path = before_path if forward else after_path
            if not layer.GetObjectAtPath(path):
                raise RuntimeError(f"Cannot replay fixup for {path} on {identifier}")
        steps.append((layer, batch, fields, existence))
    return steps


def apply_patches(steps, forward, journal):
    for layer, batch, fields, existence in steps:
        if batch is not None:
            journal_layer(journal, layer)
            if not layer.Apply(batch):
                raise RuntimeError(f"Could not replay namespace edit on {layer.identifier}")
        for old, new, key, before, after in fields:
            path = new if forward else old
            spec = layer.GetObjectAtPath(path)
            current = (spec.GetInfo('timeSamples').get(key[1], ABSENT)
                       if isinstance(key, tuple) else
                       spec.GetInfo(key) if spec.HasInfo(key) else ABSENT)
            journal.before(partial(_restore_field, layer, path, key, current))
            set_spec_field(spec, key, after if forward else before)
        for path, snapshot, added in existence:
            spec = layer.GetObjectAtPath(path)
            if forward == added:
                if spec:
                    raise RuntimeError(f"Cannot replace existing spec {path} on {layer.identifier}")
            elif not spec or subtree_fields(layer, path) != subtree_fields(snapshot, path):
                raise RuntimeError(f"Cannot remove modified or missing spec {path} on {layer.identifier}")
            if forward == added:
                journal.before(partial(remove_spec, layer, path))
                copy_spec(snapshot, layer, path)
            else:
                journal.before(partial(copy_spec, snapshot, layer, path))
                remove_spec(layer, path)


def _restore_field(layer, path, key, value):
    set_spec_field(layer.GetObjectAtPath(path), key, value)
