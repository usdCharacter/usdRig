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


def _Snapshot(stage, moves, extra=()):
    from usdRigAssistant import stage_actions

    probes = [_Editor(stage, old, new) for old, new in moves]
    layers = _Layers(stage, probes)
    for layer in extra:
        if layer is not None and layer not in layers:
            layers.append(layer)
    return [(layer, stage_actions.layer_copy(layer)) for layer in layers]


def _Record(copies, label, undoStack):
    from usdRigAssistant import stage_actions

    entries = []
    for layer, before in copies:
        entries.extend(stage_actions.layer_delta(
            layer, before, stage_actions.layer_copy(layer)))
    if entries and undoStack is not None:
        undoStack.Push(rigExecUndo.Edit(label, entries))


def _Move(stage, moves):
    done = []
    try:
        for old, new in moves:
            editor = _Editor(stage, old, new)
            if not editor.ApplyEdits():
                raise ReparentError("Moving %s to %s failed" % (old, new))
            done.append((old, new))
    except ReparentError as error:
        return done, str(error)
    return done, ""


def Reparent(stage, paths, parentPath, undoStack=None):
    moves = Plan(stage, paths, parentPath)
    if not moves:
        return [], ""
    copies = _Snapshot(stage, moves)
    done, error = _Move(stage, moves)
    _Record(copies, Label(done, parentPath), undoStack)
    return done, error


def _Parent(stage, parentPath):
    parentPath = Sdf.Path(parentPath)
    return (stage.GetPseudoRoot() if parentPath == ROOT
            else stage.GetPrimAtPath(parentPath))


def UnorderedNames(prim):
    names = []
    seen = set()

    def visit(node):
        for child in reversed(list(node.children)):
            visit(child)
        if node.isInert or not node.hasSpecs:
            return
        for layer in reversed(list(node.layerStack.layers)):
            spec = layer.GetPrimAtPath(node.path)
            if not spec:
                continue
            for name in spec.nameChildren.keys():
                if name not in seen:
                    seen.add(name)
                    names.append(name)

    if prim.IsPseudoRoot():
        stage = prim.GetStage()
        for layer in reversed(stage.GetLayerStack(includeSessionLayers=True)):
            for spec in layer.rootPrims:
                if spec.name not in seen:
                    seen.add(spec.name)
                    names.append(spec.name)
        return names
    index = prim.GetPrimIndex()
    if index is not None and index.IsValid():
        visit(index.rootNode)
    return names


def DisplayOrder(prim, children, respectPrimOrder):
    if respectPrimOrder or len(children) < 2:
        return children
    rank = dict((name, i) for i, name in enumerate(UnorderedNames(prim)))
    last = len(rank)
    return sorted(children, key=lambda child: rank.get(child.GetName(), last))


def _Sorted(stage, paths):
    def key(path):
        prim = stage.GetPrimAtPath(path)
        parent = prim.GetParent() if prim else None
        names = parent.GetAllChildrenNames() if parent else []
        name = path.name
        return (str(path.GetParentPath()),
                names.index(name) if name in names else len(names))
    return sorted(paths, key=key)


def PlanReorder(stage, paths, parentPath, anchor, after):
    parentPath = Sdf.Path(parentPath)
    moves = Plan(stage, paths, parentPath)
    moved = dict(moves)
    names = []
    for path in _Sorted(stage, TopLevel(paths)):
        names.append(moved[path].name if path in moved else path.name)
    if anchor is not None and anchor in names:
        raise ReparentError("Already there")
    parent = _Parent(stage, parentPath)
    current = [n for n in parent.GetAllChildrenNames() if n not in names]
    if anchor is None:
        position = len(current)
    elif anchor in current:
        position = current.index(anchor) + (1 if after else 0)
    else:
        raise ReparentError("%s is not a child of %s" % (anchor, parentPath))
    order = current[:position] + names + current[position:]
    if not moves and order == list(parent.GetAllChildrenNames()):
        raise ReparentError("Already there")
    return moves, order


def CheckReorder(stage, paths, parentPath, anchor, after):
    try:
        moves, order = PlanReorder(stage, paths, parentPath, anchor, after)
        for old, new in moves[:1]:
            _Editor(stage, old, new)
    except ReparentError as error:
        return None, str(error)
    return (moves, order), ""


def ReorderLabel(paths, anchor, after):
    what = (Sdf.Path(paths[0]).name if len(paths) == 1
            else "%d prims" % len(paths))
    if anchor is None:
        return "Move %s to the end" % what
    return "Move %s %s %s" % (what, "after" if after else "before", anchor)


def MaskingLayers(stage, parentPath):
    parent = _Parent(stage, parentPath)
    target = stage.GetEditTarget().GetLayer()
    masking = []
    if parent.IsPseudoRoot():
        for layer in stage.GetLayerStack(includeSessionLayers=True):
            if layer == target:
                break
            if layer.rootPrimOrder:
                masking.append(layer.identifier)
        return masking
    for spec in parent.GetPrimStack():
        if spec.layer == target:
            break
        if spec.HasInfo("primOrder"):
            masking.append(spec.layer.identifier)
    return masking


def Reorder(stage, paths, parentPath, anchor, after, undoStack=None):
    parentPath = Sdf.Path(parentPath)
    moves, order = PlanReorder(stage, paths, parentPath, anchor, after)
    target = stage.GetEditTarget().GetLayer()
    copies = _Snapshot(stage, moves, [target])
    done, error = _Move(stage, moves)
    warning = ""
    if not error:
        parent = _Parent(stage, parentPath)
        parent.SetChildrenReorder(order)
        shown = [n for n in parent.GetAllChildrenNames() if n in order]
        if shown != [n for n in order if n in shown]:
            masking = MaskingLayers(stage, parentPath)
            warning = ("The new order of %s's children is hidden by a "
                       "stronger primOrder%s" % (
                           parentPath.name or "the root",
                           " in " + ", ".join(masking) if masking else ""))
    _Record(copies, ReorderLabel([p for p in TopLevel(paths)], anchor, after),
            undoStack)
    return done, error, warning
