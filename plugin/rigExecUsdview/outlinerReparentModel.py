from pxr import Sdf, Usd

import rigExecUndo

ROOT = Sdf.Path.absoluteRootPath


class ReparentError(Exception):
    pass


def TopLevel(paths):
    unique = sorted(set(Sdf.Path(p) for p in paths))
    kept = []
    for path in unique:
        if not any(path.HasPrefix(other) for other in kept):
            kept.append(path)
    return kept


def _UniqueName(name, taken):
    if name not in taken:
        return name
    stem = name.rstrip("0123456789") or name
    index = 1
    while "%s%d" % (stem, index) in taken:
        index += 1
    return "%s%d" % (stem, index)


def Plan(stage, paths, parentPath):
    parentPath = Sdf.Path(parentPath)
    if parentPath != ROOT:
        parent = stage.GetPrimAtPath(parentPath)
        if not parent:
            raise ReparentError("%s is not on the stage" % parentPath)
        if parent.IsInstanceProxy() or parent.IsInPrototype():
            raise ReparentError(
                "%s is inside an instance and cannot take children"
                % parentPath)
    else:
        parent = stage.GetPseudoRoot()
    taken = set(child.GetName() for child in
                parent.GetFilteredChildren(Usd.PrimAllPrimsPredicate))
    moves = []
    for path in TopLevel(paths):
        if path == ROOT or not path.IsPrimPath():
            raise ReparentError("%s cannot be moved" % path)
        if not stage.GetPrimAtPath(path):
            raise ReparentError("%s is not on the stage" % path)
        if parentPath.HasPrefix(path):
            raise ReparentError(
                "%s cannot be moved under itself" % path)
        if path.GetParentPath() == parentPath:
            continue
        name = _UniqueName(path.name, taken)
        taken.add(name)
        moves.append((path, parentPath.AppendChild(name)))
    return moves


def _Editor(stage, old, new):
    editorType = getattr(Usd, "NamespaceEditor", None)
    if editorType is None:
        raise ReparentError("This USD has no namespace editor")
    editor = editorType(stage)
    if not editor.MovePrimAtPath(old, new):
        raise ReparentError("Cannot move %s to %s" % (old, new))
    can = editor.CanApplyEdits()
    if not can:
        reason = getattr(can, "whyNot", "") or ""
        raise ReparentError("Cannot move %s to %s%s" % (
            old, new, ": " + reason if reason else ""))
    return editor


def Check(stage, paths, parentPath):
    try:
        moves = Plan(stage, paths, parentPath)
        for old, new in moves[:1]:
            _Editor(stage, old, new)
    except ReparentError as error:
        return [], str(error)
    if not moves:
        return [], "Already there"
    return moves, ""


def _Layers(stage, editors):
    layers = [layer for layer in
              stage.GetLayerStack(includeSessionLayers=True)
              if layer is not None]
    for editor in editors:
        getLayers = getattr(editor, "GetLayersToEdit", None)
        if getLayers is None:
            continue
        try:
            found = getLayers()
        except Exception:
            continue
        for layer in found:
            if layer is not None and layer not in layers:
                layers.append(layer)
    return layers


def Label(moves, parentPath):
    where = "the root" if Sdf.Path(parentPath) == ROOT else str(parentPath)
    if len(moves) == 1:
        return "Move %s under %s" % (moves[0][0].name, where)
    return "Move %d prims under %s" % (len(moves), where)


def Reparent(stage, paths, parentPath, undoStack=None):
    from usdRigAssistant import stage_actions

    moves = Plan(stage, paths, parentPath)
    if not moves:
        return [], ""
    probes = [_Editor(stage, old, new) for old, new in moves]
    copies = [(layer, stage_actions.layer_copy(layer))
              for layer in _Layers(stage, probes)]
    del probes
    done = []
    error = None
    try:
        for old, new in moves:
            editor = _Editor(stage, old, new)
            if not editor.ApplyEdits():
                raise ReparentError("Moving %s to %s failed" % (old, new))
            done.append((old, new))
    except ReparentError as caught:
        error = caught
    entries = []
    for layer, before in copies:
        entries.extend(stage_actions.layer_delta(
            layer, before, stage_actions.layer_copy(layer)))
    if entries and undoStack is not None:
        undoStack.Push(rigExecUndo.Edit(Label(done, parentPath), entries))
    return done, str(error) if error is not None else ""
