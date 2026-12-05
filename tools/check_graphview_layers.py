#!/usr/bin/env python3
import argparse
import ast
import fnmatch
import json
import pathlib
import re
import subprocess
import sys
import tempfile

GRAPHVIEW_FILE = "plugin/usdNoodles/graphView.py"
PACKAGE_DIR = "plugin/usdNoodles/graphview"
VIEW_FILE = f"{PACKAGE_DIR}/view.py"
INVENTORY = "tools/graphViewLayers.json"
CLASS_NAME = "GraphView"
LAYERS = (
    "model",
    "intents",
    "editing",
    "interaction",
    "selection",
    "render",
    "stage_sync",
    "coordinator",
    "compat",
)
PLUGIN_CEILING = 3000
VIEW_CEILING = 800
MODEL_WRITERS = {"model", "selection", "editing", "view"}
RIG_EDITOR_MODULES = {
    f"plugin/rigExecUsdview/{name}.py" for name in (
        "gizmoFrames", "gizmoRotation", "gizmoTargets", "gizmoWidgets",
        "gizmoModel", "graphCanvas", "graphEditorModel", "volumeWeightModel",
    )
}

QT_ROOTS = {"PySide2", "PySide6", "QtCore", "QtGui", "QtWidgets", "QtOpenGL"}
GL_ROOTS = {"OpenGL"}
USDVIEWQ = "Usdviewq"


def _physical_lines(path):
    with path.open(encoding="utf-8", errors="replace") as source:
        return sum(1 for _ in source)


def _read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _graphview_definitions(root):
    """Return (definitions, direct count, class line), or None if unreadable.

    Definitions are the direct FunctionDef bodies of class GraphView, so a
    nested callback is not a layer to assign. A getter/setter pair shares its
    name and one entry, so the count of definitions and the count of unique
    names differ; the first definition seen supplies the reported line.
    """
    path = root / GRAPHVIEW_FILE
    if not path.is_file():
        return None
    tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    definitions = {}
    total = 0
    class_line = 0
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef) and node.name == CLASS_NAME:
            if not class_line:
                class_line = node.lineno
            for child in node.body:
                if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    total += 1
                    definitions.setdefault(child.name, child.lineno)
    return list(definitions.items()), total, class_line


def _package_modules(root):
    package = root / PACKAGE_DIR
    if not package.is_dir():
        return []
    return [
        path.relative_to(root).as_posix()
        for path in sorted(package.rglob("*.py"))
        if path.is_file()
    ]


def _plugin_files(root):
    if (root / ".git").exists():
        # Keep tracked files even when ignored; use the repository's ignore
        # rules for untracked files, not a separate architecture allowlist.
        paths = subprocess.check_output(
            ["git", "ls-files", "-z", "--cached", "--others",
             "--exclude-per-directory=.gitignore", "--", ":(glob)plugin/**/*.py"],
            cwd=root,
        )
        return sorted({rel for rel in paths.decode("utf-8", "surrogateescape").split("\0")
                       if rel and (root / rel).is_file()})
    return sorted(path.relative_to(root).as_posix()
                  for path in (root / "plugin").rglob("*.py") if path.is_file())


def _writer_import(node, rel):
    if isinstance(node, ast.Import):
        candidates = [alias.name for alias in node.names]
    else:
        module = node.module or ""
        if node.level:
            parent = pathlib.PurePosixPath(rel).parent.parts[2:]
            if node.level > len(parent) + 1:
                return None
            prefix = parent[:len(parent) + 1 - node.level]
            module = ".".join((*prefix, module)) if module else ".".join(prefix)
        candidates = [module, *(f"{module}.{alias.name}" for alias in node.names)]
    for candidate in candidates:
        parts = candidate.split(".")
        if parts[0].casefold() == "usdnoodles":
            parts = parts[1:]
        if len(parts) >= 2 and parts[0] == "graphview" and parts[1] in MODEL_WRITERS:
            return parts[1]
    return None


def _bound_symbols(body, receiver=None):
    """Collect direct methods and explicit descriptor bindings, not class constants."""
    names = {}
    for node in body:
        if receiver is None and isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            names.setdefault(node.name, node.lineno)
        if not isinstance(node, ast.Assign) or not isinstance(
            node.value, (ast.Name, ast.Attribute, ast.Call)
        ):
            continue
        for target in node.targets:
            if receiver is None and isinstance(target, ast.Name):
                names.setdefault(target.id, node.lineno)
            elif (isinstance(target, ast.Attribute) and isinstance(target.value, ast.Name)
                  and target.value.id == receiver):
                names.setdefault(target.attr, node.lineno)
    return names


def _composed_symbols(root):
    for module, owner, receiver in (
        ("view", CLASS_NAME, None),
        ("interaction_events", "GraphWidgetBase", None),
        ("compat", "bind_compat", "cls"),
    ):
        rel = f"{PACKAGE_DIR}/{module}.py"
        path = root / rel
        if not path.is_file():
            continue
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except SyntaxError:
            continue  # R2 reports the parse failure for checked modules.
        for node in tree.body:
            if isinstance(node, (ast.ClassDef, ast.FunctionDef)) and node.name == owner:
                yield rel, node.lineno, _bound_symbols(node.body, receiver)
                break
        else:
            yield rel, 1, {}


def _check_symbols(rel, class_line, names, symbols, *, composed=False):
    violations = []
    for name, line in names.items():
        layer = symbols.get(name)
        if layer is None:
            violations.append(
                f'{rel}:{line}: R1 {name}: no layer assigned; add "{name}": '
                f'"<layer>" to the {rel} symbols map in {INVENTORY}'
            )
        elif layer == "unassigned":
            violations.append(
                f"{rel}:{line}: R1 {name}: layer is still unassigned; "
                f"pick one of {', '.join(LAYERS)}"
            )
        elif layer not in LAYERS:
            violations.append(
                f"{rel}:{line}: R1 {name}: layer {layer!r} is not in the "
                f"vocabulary ({', '.join(LAYERS)})"
            )
        elif composed and layer == "compat":
            violations.append(
                f"{rel}:{line}: R1 {name}: record its owning layer, not the compat binding"
            )
    for name in sorted(symbols.keys() - names.keys()):
        violations.append(
            f"{rel}:{class_line}: R1 {name}: the inventory assigns a layer to a "
            f"definition GraphView no longer has; remove the stale entry"
        )
    return violations


def _forbidden_module(dotted):
    """The dotted name itself when it names Qt, OpenGL or pxr.Usdviewq.

    UsdNoodles.core, UsdNoodles.render and UsdNoodles.spatial are native
    re-exports, not UI bindings, so they never match here.
    """
    segments = dotted.split(".") if dotted else []
    if not segments:
        return None
    if segments[0] in QT_ROOTS or segments[0] in GL_ROOTS:
        return dotted
    if USDVIEWQ in segments:
        return dotted
    return None


def _forbidden_import(module, names):
    """Name of the offending Qt/GL/Usdviewq import, or None."""
    for candidate in [module or ""] + list(names):
        offending = _forbidden_module(candidate)
        if offending:
            return offending
    return None


def _retired(root, files):
    """graphView.py and its inventory entry are both gone (plan stage 7).

    The composed classes (GraphWidgetBase) are then checked on their own.
    """
    return GRAPHVIEW_FILE not in files and not (root / GRAPHVIEW_FILE).exists()


def _check(root, inventory):
    violations = []
    files = inventory.get("files") or {}

    entry = files.get(GRAPHVIEW_FILE)
    shim = (entry or {}).get("layer") == "compat"
    retired = _retired(root, files)
    if entry is not None and not shim and entry.get("class") != CLASS_NAME:
        violations.append(
            f"{GRAPHVIEW_FILE}:0: R1 {INVENTORY} records class "
            f"{entry.get('class')!r} for {GRAPHVIEW_FILE}, expected "
            f"{CLASS_NAME}"
        )
    definitions = None if retired else _graphview_definitions(root)
    if retired:
        for rel, line, bound in _composed_symbols(root):
            violations.extend(_check_symbols(
                rel, line, bound, files.get(rel, {}).get("symbols", {}), composed=True,
            ))
    elif definitions is None:
        violations.append(
            f"{GRAPHVIEW_FILE}:0: R1 {GRAPHVIEW_FILE} is missing; the "
            f"inventory cannot be verified"
        )
    else:
        names, _, class_line = definitions
        if shim:
            legacy_tree = ast.parse((root / GRAPHVIEW_FILE).read_text(encoding="utf-8"))
            reexports = any(
                isinstance(node, ast.ImportFrom)
                and node.level == 1 and node.module == "graphview.view"
                and any(alias.name == CLASS_NAME and alias.asname in (None, CLASS_NAME)
                        for alias in node.names)
                for node in legacy_tree.body
            )
            canonical = root / VIEW_FILE
            owns_class = canonical.is_file() and any(
                isinstance(node, ast.ClassDef) and node.name == CLASS_NAME
                and any(isinstance(base, ast.Name)
                        and base.id in ("GraphWidgetBase", "GraphCanvas")
                        for base in node.bases)
                for node in ast.parse(canonical.read_text(encoding="utf-8")).body
            )
            if class_line or not reexports or not owns_class:
                violations.append(
                    f"{GRAPHVIEW_FILE}:1: R1 compatibility shim must re-export "
                    f"{VIEW_FILE}'s {CLASS_NAME}(GraphCanvas) without defining it"
                )
        violations.extend(_check_symbols(
            GRAPHVIEW_FILE, class_line, dict(names), (entry or {}).get("symbols", {}),
        ))
        if shim:
            for rel, line, bound in _composed_symbols(root):
                violations.extend(_check_symbols(
                    rel, line, bound, files.get(rel, {}).get("symbols", {}), composed=True,
                ))

    plugin_files = _plugin_files(root)
    modules = set(_package_modules(root)) | RIG_EDITOR_MODULES.intersection(plugin_files)
    for rel in sorted(set(files) - modules - {GRAPHVIEW_FILE}):
        violations.append(f"{rel}:0: R2 {INVENTORY} lists a module outside the source tree")
    for rel in sorted(modules):
        path = root / rel
        module_entry = files.get(rel)
        if module_entry is None:
            violations.append(
                f"{rel}:1: R2 module has no layer entry in {INVENTORY}; "
                f'add "{rel}": {{"layer": "<layer>"}} to the files map'
            )
            continue
        layer = module_entry.get("layer")
        if layer is None:
            violations.append(
                f"{rel}:1: R2 {rel} has no layer value in {INVENTORY}"
            )
        elif layer == "unassigned":
            violations.append(
                f"{rel}:1: R2 {rel}: layer is still unassigned; pick one of "
                f"{', '.join(LAYERS)}"
            )
        elif layer not in LAYERS:
            violations.append(
                f"{rel}:1: R2 {rel}: layer {layer!r} is not in the "
                f"vocabulary ({', '.join(LAYERS)})"
            )
        if layer == "interaction":
            continue
        try:
            tree = ast.parse(
                path.read_text(encoding="utf-8", errors="replace")
            )
        except SyntaxError as error:
            violations.append(f"{rel}:{error.lineno or 1}: R2 cannot parse {rel}")
            continue
        for node in ast.walk(tree):
            if layer == "render":
                if rel.startswith(f"{PACKAGE_DIR}/") and isinstance(node, (ast.Import, ast.ImportFrom)):
                    writer = _writer_import(node, rel)
                    if writer:
                        violations.append(
                            f"{rel}:{node.lineno}: R4 {writer} imported by a render-layer "
                            "module; consume Frame records instead. A static import check "
                            "does not prove read-only behavior; behavioral version tests do."
                        )
                continue
            if isinstance(node, ast.Import):
                offending = _forbidden_import("", [alias.name for alias in node.names])
            elif isinstance(node, ast.ImportFrom):
                offending = _forbidden_import(
                    node.module or "", [alias.name for alias in node.names]
                )
            else:
                continue
            if offending:
                violations.append(
                    f"{rel}:{node.lineno}: R2 {offending} imported by a "
                    f"{layer or 'unassigned'}-layer module; Qt, OpenGL and "
                    f"pxr.Usdviewq belong to interaction and render only"
                )

    counts = {rel: _physical_lines(root / rel) for rel in plugin_files}
    for rel, count in counts.items():
        if count > PLUGIN_CEILING:
            violations.append(
                f"{rel}:{count}: R3 {count} physical lines exceeds the "
                f"{PLUGIN_CEILING}-line ceiling for plugin Python files"
            )

    ceilings = inventory.get("line_ceilings") or {}
    required = (GRAPHVIEW_FILE, VIEW_FILE) if shim or (root / VIEW_FILE).is_file() else ()
    for rel in required:
        ceiling = ceilings.get(rel)
        if type(ceiling) is not int or not 0 < ceiling <= VIEW_CEILING:
            violations.append(
                f"{rel}:0: R3 {INVENTORY} must record an explicit ceiling "
                f"of at most {VIEW_CEILING} lines"
            )

    for rel, ceiling in ceilings.items():
        path = root / rel
        if type(ceiling) is not int or ceiling <= 0:
            violations.append(
                f"{rel}:0: R3 {INVENTORY} records an invalid ceiling "
                f"{ceiling!r} for {rel}"
            )
        elif not path.is_file():
            violations.append(
                f"{rel}:0: R3 {INVENTORY} records a ceiling for {rel}, which "
                f"no longer exists"
            )
        else:
            count = counts[rel] if rel in counts else _physical_lines(path)
            if count > ceiling:
                violations.append(
                    f"{rel}:{count}: R3 {count} physical lines exceeds the "
                    f"ceiling {ceiling} recorded in {INVENTORY}; lower the "
                    f"ceiling after a move, never raise it"
                )
    return violations


def _write_inventory(root, inventory):
    added = []
    files = inventory.setdefault("files", {})
    definitions = _graphview_definitions(root)
    if definitions is not None:
        entry = files.setdefault(
            GRAPHVIEW_FILE, {"class": CLASS_NAME, "symbols": {}}
        )
        symbols = entry.setdefault("symbols", {})
        for name, _ in definitions[0]:
            if name not in symbols:
                symbols[name] = "unassigned"
                added.append(name)
    for rel in sorted(set(_package_modules(root)) | RIG_EDITOR_MODULES.intersection(_plugin_files(root))):
        if rel not in files:
            files[rel] = {"layer": "unassigned"}
            added.append(rel)
    if files.get(GRAPHVIEW_FILE, {}).get("layer") == "compat" or _retired(root, files):
        for rel, _, bound in _composed_symbols(root):
            symbols = files[rel].setdefault("symbols", {})
            for name in sorted(bound.keys() - symbols.keys()):
                symbols[name] = "unassigned"
                added.append(f"{rel}:{name}")
    if added:
        (root / INVENTORY).write_text(
            json.dumps(inventory, indent=2) + "\n", encoding="utf-8", newline="\n"
        )
    return added


# ---------------------------------------------------------------------------
# usdNoodles target layers: R5 target map, R6 ratchets, and the sealed layer
# packages (R7 direction, R8 surface, R9 public surface and API manifest,
# R10 toolkits, R11 no view parameter), plus R12: a file not yet moved imports
# pxr.Usdviewq only when its target is the host, Qt shims (qt_shims)
# excepted, and R13: Usd/Sdf write calls only in model/internal/edit/ (the
# Editor's write path); a layer package may not write, and every write in a
# file not yet moved -- including a use of the model's ``authoring`` export --
# is counted by a ratchet. tools/usdNoodlesLayers.json holds the
# map, the layer rules and the ratchet baseline; tools/usdNoodlesApi.json
# holds each sealed layer's exported names and parameter names.
# ---------------------------------------------------------------------------

NOODLES_ROOT = "plugin/usdNoodles"
NOODLES_PACKAGE = "UsdNoodles"
NOODLES_LAYERS = "tools/usdNoodlesLayers.json"
NOODLES_API = "tools/usdNoodlesApi.json"
# Layer packages directly under plugin/usdNoodles/. native/ has its own shape
# (facades over the extensions) and is not one of the sealed api/internal
# packages; the direction, toolkit and view-parameter rules still apply to it.
LAYER_PACKAGES = ("model", "viewmodel", "view", "api", "host", "native")
NATIVE_PARTS = ("core", "render")
TARGETS = ("model", "viewmodel", "view", "api", "host", "native.core",
           "native.render", "deleted")
RATCHETS = (
    "view_attributes_outside_view",
    "function_scope_imports",
    "import_cycles",
    "surface_allowlist",
    "usd_writes_outside_edit",
    "viewmodel_pxr_imports",
    "viewmodel_node_writes",
    "view_session_private",
    "canvas_port_names",
    "view_model_forwards",
    "handler_session_functions",
    "handler_session_private",
)
_RATCHET_LABELS = {
    "view_attributes_outside_view": "distinct view.* attributes outside the view layer",
    "function_scope_imports": "function-scope imports",
    "import_cycles": "import cycles",
    "surface_allowlist": "surface-rule allowlist entries",
    "usd_writes_outside_edit": "Usd/Sdf writes outside model/internal/edit",
    "viewmodel_pxr_imports": "pxr.Usd/Sdf/Gf imports under viewmodel/",
    "viewmodel_node_writes": "model-node attribute assignments under viewmodel/",
    "view_session_private": "session._* (private session name) uses under view/",
    "canvas_port_names": "CANVAS_PORT names in api/internal/session.py",
    "view_model_forwards": "VIEW_MODEL_FORWARDS names in api/internal/session.py",
    "handler_session_functions": "handler functions taking the whole session first",
    "handler_session_private": "session._* (private session name) uses under the handlers",
}
# R14 (counted, ratcheted): the view model reads no USD stage types of its
# own (pxr.Usd, pxr.Sdf; and pxr.Gf, its geometry, until it has its own) and
# assigns no field of a model node -- it asks the model's ``node_ops``. A
# node is a name ending in "node"/"Node" (``node``, ``clickedNode``), the
# spelling every handler uses for a graph node object.
_VIEWMODEL_PXR = frozenset(("Usd", "Sdf", "Gf"))
_NODE_NAME = re.compile(r"(?:^n|N)ode$")
# R15 (counted, ratcheted): the view reaches the session's private names
# only through the view model's ``SessionView``; ``session._x``,
# ``view.session._x`` and ``getattr(session, "_x")`` under view/ count.
_SESSION_PRIVATE_CALLS = frozenset(("getattr", "setattr", "hasattr", "delattr"))
# R16 (counted, ratcheted): the session's compatibility names.
SESSION_FILE = "plugin/usdNoodles/api/internal/session.py"
# R17 (counted, ratcheted): how much of the whole session the graph handlers
# still take. A handler function is a function defined at module level under
# HANDLERS_PACKAGE; it counts when its first parameter is ``session`` (the
# whole EditorSession, or a stand-in holding the same names). A use counts
# as under R15: ``session._x`` / ``x.session._x`` or getattr/setattr/hasattr/
# delattr of a constant private name on either. A handler that takes only
# what it needs (a port, the view model, plain values) counts in neither.
HANDLERS_PACKAGE = "plugin/usdNoodles/viewmodel/internal/handlers/"
# R13: the one write path. EDIT_PACKAGE is the only place a Usd/Sdf write may
# be spelled. A write is a call of a pxr authoring method (named exactly, or
# by one of the prefixes, less the reads and session calls that share them)
# or an assignment to an Sdf spec or list-op field; a use of the model's
# ``authoring`` export outside the model is a write made at one remove.
EDIT_PACKAGE = "plugin/usdNoodles/model/internal/edit/"
_WRITE_CALLS = frozenset((
    "Set", "Clear", "Block", "Define", "Remove", "Apply", "ApplyEdits", "CopySpec",
    "TransferContent", "AddTarget", "AddConnection", "AddAppliedSchema",
    "OverridePrim", "MakeVisible", "MakeInvisible",
))
_WRITE_PREFIXES = ("Set", "Clear", "Create", "Remove", "Erase", "Apply")
_NOT_WRITES = frozenset((
    "CreateAnonymous", "CreateInMemory", "CreateIdentifier", "SetEditTarget",
    "SetInterpolationType", "SetLoadRules", "SetPopulationMask", "ClearEdits",
))
_WRITE_FIELDS = frozenset((
    "explicitItems", "prependedItems", "appendedItems", "deletedItems", "addedItems",
    "orderedItems", "active", "default", "documentation", "specifier", "typeName",
    "customData", "instanceable",
))
_DYNAMIC_IMPORTERS = {"import_module", "__import__"}


def _noodles_module(rel):
    """Dotted module name for a file under plugin/usdNoodles/."""
    parts = list(pathlib.PurePosixPath(rel).with_suffix("").parts[2:])
    if parts and parts[-1] == "__init__":
        parts.pop()
    return ".".join([NOODLES_PACKAGE, *parts])


def _noodles_sources(root):
    """Non-test usdNoodles Python files, tracked or untracked-not-ignored."""
    return [rel for rel in _plugin_files(root)
            if rel.startswith(f"{NOODLES_ROOT}/")
            and pathlib.PurePosixPath(rel).parts[2] != "testenv"]


def _noodles_tests(root):
    """Test files the surface rule covers: testenv/ and the usdview suites."""
    tests = [rel for rel in _plugin_files(root)
             if rel.startswith(f"{NOODLES_ROOT}/testenv/")]
    extra = sorted(path.relative_to(root).as_posix()
                   for pattern in ("tests/testUsdviewNoodles*.py", "packaging/**/*.py")
                   for path in root.glob(pattern) if path.is_file())
    return tests + extra


def _layer_of(rel):
    """Layer of a file inside a layer package, or None for an old file."""
    parts = pathlib.PurePosixPath(rel).parts
    if len(parts) < 4 or parts[2] not in LAYER_PACKAGES:
        return None
    if parts[2] != "native":
        return parts[2]
    part = pathlib.PurePosixPath(parts[3]).stem
    return f"native.{part}" if part in NATIVE_PARTS else "native"


def _family(layer):
    return layer.split(".")[0]


def _absolute(node, rel):
    """The absolute module an import statement names, or None past the top."""
    if isinstance(node, ast.Import) or not node.level:
        return node.module if isinstance(node, ast.ImportFrom) else None
    package = _noodles_module(rel).split(".")
    if not rel.endswith("/__init__.py"):
        package = package[:-1]
    if node.level - 1 >= len(package):
        return None
    base = package[:len(package) - (node.level - 1)]
    return ".".join([*base, *([node.module] if node.module else [])])


def _import_records(tree, rel):
    """(line, dotted names, alias names, in function, dynamic) per import.

    Dotted names are absolute. A from-import yields the module and, for
    each alias, module.alias, so the caller can tell a submodule from a
    name. importlib.import_module and __import__ calls are imports too:
    a literal argument is resolved, anything else yields no names.
    """
    records = []

    def visit(node, in_function):
        for child in ast.iter_child_nodes(node):
            scoped = in_function or isinstance(
                node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda))
            if isinstance(child, ast.Import):
                records.append((child.lineno, [alias.name for alias in child.names],
                                [], scoped, False))
            elif isinstance(child, ast.ImportFrom):
                module = _absolute(child, rel)
                if module is not None:
                    names = [alias.name for alias in child.names]
                    records.append((child.lineno, [module], names, scoped, False))
            elif isinstance(child, ast.Call):
                func = child.func
                name = func.attr if isinstance(func, ast.Attribute) else (
                    func.id if isinstance(func, ast.Name) else "")
                if name in _DYNAMIC_IMPORTERS:
                    arg = child.args[0] if child.args else None
                    literal = (isinstance(arg, ast.Constant) and isinstance(arg.value, str)
                               and not arg.value.startswith("."))
                    records.append((child.lineno, [arg.value] if literal else [], [],
                                    scoped, True))
            visit(child, scoped)

    visit(tree, False)
    return records


def _parse(root, rel, violations, tag):
    try:
        return ast.parse((root / rel).read_text(encoding="utf-8", errors="replace"))
    except SyntaxError as error:
        violations.append(f"{rel}:{error.lineno or 1}: {tag} cannot parse {rel}")
        return None


def _resolve(dotted, names, index, importer):
    """Files an import explicitly loads: named submodules, else the module.

    A package that contains the importer is already being imported, so an
    import that only reaches such an ancestor (``from . import _ext``) adds
    no edge; neither does a name the index does not know (an extension).
    """
    hits = [index[f"{dotted}.{name}"] for name in names if f"{dotted}.{name}" in index]
    if hits:
        return hits
    module = _noodles_module(importer)
    if dotted in index and not (module == dotted or module.startswith(f"{dotted}.")):
        return [index[dotted]]
    return []


def _layer_reference(dotted, names):
    """(layer, deeper parts, imported names) when an import names a layer package."""
    parts = dotted.split(".")
    if parts[0] != NOODLES_PACKAGE:
        return []
    if len(parts) == 1:
        return [(name, [], []) for name in names if name in LAYER_PACKAGES]
    if parts[1] not in LAYER_PACKAGES:
        return []
    return [(parts[1], parts[2:], names)]


def _reference_layer(layer, deeper, names):
    """Native sublayer a reference resolves to; other layers are themselves."""
    if layer != "native":
        return [layer]
    if deeper:
        part = deeper[0]
        return [f"native.{part}" if part in NATIVE_PARTS else "native"]
    return [f"native.{name}" if name in NATIVE_PARTS else "native"
            for name in names] or ["native"]


def _allowed(own, target, may_import):
    if _family(own) == _family(target):
        return True
    return target in may_import or _family(target) in may_import


def _tarjan(graph):
    index, low, stack, on_stack, components = {}, {}, [], set(), []
    counter = [0]

    def strong(node):
        index[node] = low[node] = counter[0]
        counter[0] += 1
        stack.append(node)
        on_stack.add(node)
        for succ in sorted(graph.get(node, ())):
            if succ not in index:
                strong(succ)
                low[node] = min(low[node], low[succ])
            elif succ in on_stack:
                low[node] = min(low[node], index[succ])
        if low[node] == index[node]:
            component = []
            while True:
                member = stack.pop()
                on_stack.discard(member)
                component.append(member)
                if member == node:
                    break
            components.append(sorted(component))

    limit = sys.getrecursionlimit()
    sys.setrecursionlimit(max(limit, 10000))
    try:
        for node in sorted(graph):
            if node not in index:
                strong(node)
    finally:
        sys.setrecursionlimit(limit)
    return components


def _measure(root, sources, targets, trees):
    """The three ratcheted counts plus per-item detail for the report."""
    index = {_noodles_module(rel): rel for rel in sources}
    graph = {rel: set() for rel in sources}
    attributes = {}
    function_imports = []
    for rel in sources:
        tree = trees.get(rel)
        if tree is None:
            continue
        for line, dotted_names, names, scoped, dynamic in _import_records(tree, rel):
            if scoped and not dynamic:
                function_imports.append(f"{rel}:{line}")
            for dotted in dotted_names:
                for hit in _resolve(dotted, names, index, rel):
                    if hit != rel:
                        graph[rel].add(hit)
        layer = _layer_of(rel) or (targets.get(rel) or ["?"])[0]
        if layer == "view":
            continue
        for node in ast.walk(tree):
            if (isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name)
                    and node.value.id == "view"):
                attributes.setdefault(node.attr, f"{rel}:{node.lineno}")
    cycles = [component for component in _tarjan(graph) if len(component) > 1]
    writes = [f"{rel}:{line} {what}" for rel in sources if rel in trees
              and _layer_of(rel) is None
              for line, what in _usd_writes(trees[rel], rel)]
    pxr_imports, node_writes, session_private = [], [], []
    for rel in sources:
        tree = trees.get(rel)
        layer = _layer_of(rel)
        if tree is None or layer not in ("viewmodel", "view"):
            continue
        for node in ast.walk(tree):
            if layer == "viewmodel":
                pxr_imports.extend(f"{rel}:{node.lineno} {name}"
                                   for name in _viewmodel_pxr(node))
                node_writes.extend(f"{rel}:{node.lineno} {name}"
                                   for name in _node_writes(node))
            else:
                name = _session_private(node)
                if name:
                    session_private.append(f"{rel}:{node.lineno} {name}")
    port, forwards = _session_compat_counts(trees.get(SESSION_FILE))
    handler_functions, handler_private = [], []
    for rel in sources:
        tree = trees.get(rel)
        if tree is None or not rel.startswith(HANDLERS_PACKAGE):
            continue
        for node in tree.body:
            if (isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                    and (node.args.posonlyargs or node.args.args)
                    and (node.args.posonlyargs or node.args.args)[0].arg == "session"):
                handler_functions.append(f"{rel}:{node.lineno} {node.name}")
        for node in ast.walk(tree):
            name = _session_private(node)
            if name:
                handler_private.append(f"{rel}:{node.lineno} {name}")
    return {
        "view_attributes_outside_view": len(attributes),
        "function_scope_imports": len(function_imports),
        "import_cycles": len(cycles),
        "usd_writes_outside_edit": len(writes),
        "viewmodel_pxr_imports": len(pxr_imports),
        "viewmodel_node_writes": len(node_writes),
        "view_session_private": len(session_private),
        "canvas_port_names": port,
        "view_model_forwards": forwards,
        "handler_session_functions": len(handler_functions),
        "handler_session_private": len(handler_private),
    }, {"cycles": cycles, "attributes": attributes, "imports": function_imports,
        "writes": writes, "pxr_imports": pxr_imports, "node_writes": node_writes,
        "session_private": session_private,
        "handler_functions": handler_functions, "handler_private": handler_private}


def _viewmodel_pxr(node):
    """R14: the pxr.Usd/Sdf/Gf modules *node* imports."""
    if isinstance(node, ast.ImportFrom) and not node.level and node.module:
        if node.module == "pxr":
            return [alias.name for alias in node.names if alias.name in _VIEWMODEL_PXR]
        parts = node.module.split(".")
        return [parts[1]] if parts[0] == "pxr" and parts[1] in _VIEWMODEL_PXR else []
    if isinstance(node, ast.Import):
        return [parts[1] for parts in (alias.name.split(".") for alias in node.names)
                if parts[0] == "pxr" and len(parts) > 1 and parts[1] in _VIEWMODEL_PXR]
    return []


def _is_node_name(value):
    return isinstance(value, ast.Name) and bool(_NODE_NAME.search(value.id))


def _node_writes(node):
    """R14: the ``node.<field>`` assignments (and setattr calls) in *node*."""
    if isinstance(node, (ast.Assign, ast.AugAssign, ast.AnnAssign)):
        targets = node.targets if isinstance(node, ast.Assign) else [node.target]
        flat = [elt for target in targets
                for elt in (target.elts if isinstance(target, ast.Tuple) else [target])]
        return [f"{target.value.id}.{target.attr}" for target in flat
                if isinstance(target, ast.Attribute) and _is_node_name(target.value)]
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
            and node.func.id in ("setattr", "delattr") and node.args
            and _is_node_name(node.args[0])):
        return [f"{node.func.id}({node.args[0].id}, ...)"]
    return []


def _is_session(value):
    return ((isinstance(value, ast.Name) and value.id == "session")
            or (isinstance(value, ast.Attribute) and value.attr == "session"))


def _private(name):
    return name.startswith("_") and not name.startswith("__")


def _session_private(node):
    """R15: the private session name *node* reaches, or None."""
    if isinstance(node, ast.Attribute) and _is_session(node.value) and _private(node.attr):
        return node.attr
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
            and node.func.id in _SESSION_PRIVATE_CALLS and len(node.args) >= 2
            and _is_session(node.args[0]) and isinstance(node.args[1], ast.Constant)
            and isinstance(node.args[1].value, str) and _private(node.args[1].value)):
        return node.args[1].value
    return None


def _literal_names(tree, name):
    """The string items of the module-level tuple *name* in *tree*, or None."""
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name) and node.targets[0].id == name):
            return _count_entries(tree, node.value)
    return None


def _count_entries(tree, value):
    """Entries of a tuple expression: literal items, concatenated parts and
    ``tuple(... for x in NAME)`` over another module-level literal tuple."""
    if isinstance(value, ast.Tuple):
        return len(value.elts)
    if isinstance(value, ast.BinOp) and isinstance(value.op, ast.Add):
        left, right = _count_entries(tree, value.left), _count_entries(tree, value.right)
        return None if left is None or right is None else left + right
    if (isinstance(value, ast.Call) and isinstance(value.func, ast.Name)
            and value.func.id == "tuple" and len(value.args) == 1
            and isinstance(value.args[0], ast.GeneratorExp)
            and len(value.args[0].generators) == 1
            and not value.args[0].generators[0].ifs
            and isinstance(value.args[0].generators[0].iter, ast.Name)):
        return _literal_names(tree, value.args[0].generators[0].iter.id)
    return None


def _session_compat_counts(tree):
    """R16: (CANVAS_PORT names, VIEW_MODEL_FORWARDS names); an entry the
    checker cannot count statically counts as 10000 so it fails loudly."""
    if tree is None:
        return 0, 0
    counts = []
    for name in ("CANVAS_PORT", "VIEW_MODEL_FORWARDS"):
        count = _literal_names(tree, name)
        counts.append(0 if count is None and not any(
            isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets)
            for node in tree.body) else (10000 if count is None else count))
    return tuple(counts)


def _model_export_names(tree, rel, export):
    """Local names bound to the model's *export* (``authoring``, ``intents``)."""
    names = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.ImportFrom):
            continue
        module = _absolute(node, rel) if node.level else node.module
        if module not in (f"{NOODLES_PACKAGE}.model", f"{NOODLES_PACKAGE}.model.api"):
            continue
        names.update(alias.asname or alias.name for alias in node.names
                     if alias.name == export)
    return names


def _receiver(node):
    """The name a call's receiver ends in (``Tf.Type`` -> ``Type``)."""
    value = node.func.value
    return value.attr if isinstance(value, ast.Attribute) else getattr(value, "id", None)


def _usd_writes(tree, rel):
    """R13: (line, what) for each Usd/Sdf write spelled in *tree*.

    Nothing in EDIT_PACKAGE counts, and nothing in the model at all counts
    as an ``authoring`` use, since the model owns that export.
    """
    if rel.startswith(EDIT_PACKAGE):
        return []
    hits = []
    authoring = (set() if _layer_of(rel) == "model"
                 else _model_export_names(tree, rel, "authoring"))
    # Intent payloads (``intents.SetValue``) and Tf type registration
    # (``Tf.Type.Define``) share the names but write nothing.
    skip = {"Type", *_model_export_names(tree, rel, "intents")}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            name = node.func.attr
            if _receiver(node) in skip:
                continue
            if name not in _NOT_WRITES and (name in _WRITE_CALLS or (
                    name.startswith(_WRITE_PREFIXES) and name[len(
                        next(p for p in _WRITE_PREFIXES if name.startswith(p))):][:1].isupper())):
                hits.append((node.lineno, f"{name}()"))
        elif isinstance(node, (ast.Assign, ast.AugAssign, ast.AnnAssign)):
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            for target in targets:
                if (isinstance(target, ast.Attribute) and target.attr in _WRITE_FIELDS
                        and not (isinstance(target.value, ast.Name)
                                 and target.value.id == "self")):
                    hits.append((node.lineno, f".{target.attr} ="))
        elif (isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name)
              and node.value.id in authoring):
            hits.append((node.lineno, f"authoring.{node.attr}"))
    return sorted(hits)


def _signature(arguments, *, method=False):
    params = []
    positional = [*arguments.posonlyargs, *arguments.args]
    for position, arg in enumerate(positional):
        if method and position == 0:
            continue
        params.append(arg.arg)
        if arguments.posonlyargs and arg is arguments.posonlyargs[-1]:
            params.append("/")
    if arguments.vararg:
        params.append(f"*{arguments.vararg.arg}")
    elif arguments.kwonlyargs:
        params.append("*")
    params.extend(arg.arg for arg in arguments.kwonlyargs)
    if arguments.kwarg:
        params.append(f"**{arguments.kwarg.arg}")
    return params


def _describe(node):
    """Manifest record for a definition node."""
    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
        return {"kind": "function", "params": _signature(node.args)}
    if isinstance(node, ast.ClassDef):
        record = {"kind": "class", "params": [], "methods": {}}
        for child in node.body:
            if not isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)):
                continue
            static = any(isinstance(d, ast.Name) and d.id == "staticmethod"
                         for d in child.decorator_list)
            params = _signature(child.args, method=not static)
            if child.name == "__init__":
                record["params"] = params
            elif not child.name.startswith("_"):
                record["methods"][child.name] = params
        return record
    return {"kind": "value"}


def _definition(root, rel, name, depth=0):
    """Follow a name from rel through relative re-exports to its definition."""
    path = root / rel
    if depth > 4 or not path.is_file():
        return {"kind": "value"}
    tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) \
                and node.name == name:
            return _describe(node)
        if not isinstance(node, ast.ImportFrom) or not node.level:
            continue
        for alias in node.names:
            if (alias.asname or alias.name) != name:
                continue
            module = _absolute(node, rel)
            if module is None:
                return {"kind": "value"}
            base = pathlib.PurePosixPath(NOODLES_ROOT, *module.split(".")[1:])
            if (root / base.with_suffix(".py")).is_file():
                return _definition(root, base.with_suffix(".py").as_posix(),
                                   alias.name, depth + 1)
            if (root / base / f"{alias.name}.py").is_file() or \
                    (root / base / alias.name / "__init__.py").is_file():
                return {"kind": "module"}
            if (root / base / "__init__.py").is_file():
                return _definition(root, (base / "__init__.py").as_posix(),
                                   alias.name, depth + 1)
            return {"kind": "value"}
    return {"kind": "value"}


def _literal_all(tree):
    """(__all__ names, line) from one literal module-level assignment."""
    found = None
    for node in tree.body:
        targets = node.targets if isinstance(node, ast.Assign) else (
            [node.target] if isinstance(node, (ast.AnnAssign, ast.AugAssign)) else [])
        if any(isinstance(t, ast.Name) and t.id == "__all__" for t in targets):
            if found is not None or not isinstance(node, ast.Assign) or not isinstance(
                    node.value, (ast.List, ast.Tuple)) or not all(
                    isinstance(e, ast.Constant) and isinstance(e.value, str)
                    for e in node.value.elts):
                return None, node.lineno
            found = ([e.value for e in node.value.elts], node.lineno)
    return found or (None, 1)


def _is_reexport_init(tree):
    """True when the module is exactly `from .api import *` and `__all__`."""
    body = list(tree.body)
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) \
            and isinstance(body[0].value.value, str):
        body = body[1:]
    shapes = sorted(
        (node.level, node.module, tuple(alias.name for alias in node.names),
         tuple(alias.asname for alias in node.names))
        for node in body if isinstance(node, ast.ImportFrom))
    return len(body) == 2 and shapes == [
        (1, "api", ("*",), (None,)), (1, "api", ("__all__",), (None,))]


def _check_sealed(root, layer, files, manifest, violations):
    """R9: the layer package re-exports api.__all__; the rest is internal/.

    host may also hold adapter packages (host/usdview/): each is sealed the
    same way, with its own __init__.py over an internal/ tree.
    """
    package = f"{NOODLES_ROOT}/{layer}"
    present = {rel for rel in files if rel.startswith(f"{package}/")}
    adapters = set()
    for rel in sorted(present):
        inner = pathlib.PurePosixPath(rel).relative_to(package).parts
        if layer == "host" and len(inner) > 1 and inner[0] != "internal":
            owner = f"{package}/{inner[0]}"
            adapters.add(owner)
            inner = inner[1:]
            allowed = inner == ("__init__.py",) or inner[0] == "internal"
        else:
            owner = package
            allowed = inner in (("__init__.py",), ("api.py",)) or (
                len(inner) > 1 and inner[0] == "internal")
        if not allowed:
            violations.append(
                f"{rel}:1: R9 {rel} sits outside the public module and internal/ "
                f"of {owner}; a sealed layer keeps private modules in internal/")
    for adapter in sorted(adapters):
        if f"{adapter}/__init__.py" not in present:
            violations.append(f"{adapter}/__init__.py:0: R9 {adapter} has no __init__.py")
    init = f"{package}/__init__.py"
    if init not in present:
        violations.append(f"{init}:0: R9 {package} has no __init__.py")
    else:
        tree = _parse(root, init, violations, "R9")
        if tree is not None and not _is_reexport_init(tree):
            violations.append(
                f"{init}:1: R9 {init} must only re-export the public surface: "
                "`from .api import *` and `from .api import __all__`")
    api = f"{package}/api.py"
    record = (manifest.get("layers") or {}).get(layer)
    if api not in present:
        violations.append(f"{api}:0: R9 {layer} has no api.py")
        return
    if record is None:
        violations.append(f"{api}:1: R9 {NOODLES_API} has no entry for the {layer} layer")
        return
    tree = _parse(root, api, violations, "R9")
    if tree is None:
        return
    exported, line = _literal_all(tree)
    if exported is None:
        violations.append(f"{api}:{line}: R9 {api} must assign __all__ once, "
                          "to a literal list of names")
        return
    expected = record.get("exports") or {}
    for name in sorted(set(exported) - set(expected)):
        violations.append(f"{api}:{line}: R9 {layer} exports {name!r}, which "
                          f"{NOODLES_API} does not list; widening a layer is a manifest edit")
    for name in sorted(set(expected) - set(exported)):
        violations.append(f"{api}:{line}: R9 {NOODLES_API} lists {name!r}, which "
                          f"{layer}.api.__all__ no longer exports")
    for name in sorted(set(exported) & set(expected)):
        actual = _definition(root, api, name)
        if name.startswith("_"):
            violations.append(f"{api}:{line}: R9 {layer} exports the private name {name!r}")
        if actual != expected[name]:
            violations.append(
                f"{api}:{line}: R9 {layer}.{name} signature {actual} differs from "
                f"{NOODLES_API} {expected[name]}")


def _consumer_layers(rel, consumers):
    """Layers an outside consumer (a usdview suite, packaging) may import."""
    for pattern, allowed in consumers.items():
        if (pattern.endswith("/") and rel.startswith(pattern)) or fnmatch.fnmatch(rel, pattern):
            return allowed
    return None


def _reach_ins(layer, deeper, imported):
    """Names past a layer's package that an import reaches, as dotted keys.

    The package itself is the surface; native.core and native.render are
    native's, and host/<adapter> is the host's (host.usdview).
    """
    shown = ".".join([NOODLES_PACKAGE, layer, *deeper])
    keys = []
    surface = (not deeper
               or (layer == "native" and len(deeper) == 1 and deeper[0] in NATIVE_PARTS)
               or (layer == "host" and len(deeper) == 1
                   and deeper[0] not in ("internal", "api") and not deeper[0].startswith("_")))
    if not surface:
        keys.append(shown)
    keys.extend(f"{shown}.{name}" for name in imported
                if name.startswith("_") or name in ("internal", "api"))
    return keys


def _toolkits_named(dotted, names, toolkit_roots):
    """Toolkits (first matching root wins) an import names."""
    found = []
    for candidate in [dotted, *(f"{dotted}.{name}" for name in names)]:
        for toolkit, roots in toolkit_roots.items():
            if any(candidate == r or candidate.startswith(f"{r}.") for r in roots):
                if toolkit not in found:
                    found.append(toolkit)
                break
    return found


def _usdview_reach(dotted, names, roots, shims):
    """The first non-shim pxr.Usdviewq module or name an import loads, or None."""
    def under(candidate, prefixes):
        return any(candidate == p or candidate.startswith(f"{p}.") for p in prefixes)

    for candidate in [f"{dotted}.{name}" for name in names] or [dotted]:
        if under(candidate, roots) and not under(candidate, shims):
            return candidate
    return None


def _check_noodles(root, config, manifest):
    """Violations and the measured ratchet counts for the usdNoodles layers."""
    violations = []
    sources = _noodles_sources(root)
    layers = config.get("layers") or {}
    targets = config.get("targets") or {}
    sealed = [layer for layer in config.get("sealed_layers") or () if layer in LAYER_PACKAGES]
    toolkits = config.get("toolkits") or {}
    toolkit_roots = config.get("toolkit_roots") or {}
    allowlist = config.get("allowlist") or {}
    dynamic_ok = set(config.get("dynamic_imports") or ())

    # R5: every old file has a target layer; no stale or unknown entries.
    old = [rel for rel in sources if _layer_of(rel) is None]
    for rel in old:
        entry = targets.get(rel)
        if not entry:
            violations.append(
                f'{rel}:1: R5 no target layer in {NOODLES_LAYERS}; add "{rel}": '
                f'["<layer>", ...] to the targets map (one of {", ".join(TARGETS)})')
        elif not isinstance(entry, list) or any(t not in TARGETS for t in entry):
            violations.append(f"{rel}:1: R5 target {entry!r} is not a list drawn from "
                              f"{', '.join(TARGETS)}")
    for rel in sorted(set(targets) - set(old)):
        violations.append(f"{rel}:0: R5 {NOODLES_LAYERS} maps a file that is gone or "
                          "already lives in its layer package; remove the entry")

    trees = {}
    for rel in sources:
        tree = _parse(root, rel, violations, "R5")
        if tree is not None:
            trees[rel] = tree
    counts, detail = _measure(root, sources, targets, trees)

    # R12: below the host, a file not yet moved reaches usdview only through
    # its Qt shims; settings, plugin and app APIs go through the host's ports.
    usdview_roots = (config.get("toolkit_roots") or {}).get("pxr.Usdviewq") or []
    usdview_layers = (config.get("toolkits") or {}).get("pxr.Usdviewq") or []
    shims = config.get("qt_shims") or []
    for rel in old:
        primary = (targets.get(rel) or [None])[0]
        if rel not in trees or primary is None or _family(primary) in usdview_layers:
            continue
        for line, dotted_names, names, _, _ in _import_records(trees[rel], rel):
            for dotted in dotted_names:
                reach = _usdview_reach(dotted, names, usdview_roots, shims)
                if reach:
                    violations.append(
                        f"{rel}:{line}: R12 {reach} imported by a file whose target "
                        f"is {primary}; only {', '.join(usdview_layers) or 'no layer'} "
                        f"may import pxr.Usdviewq ({', '.join(shims) or 'no'} Qt "
                        "shims excepted); reach the host through a model port")

    # R7, R10, R11 for files in layer packages; R8 for every importer.
    index = {_noodles_module(rel): rel for rel in sources}
    consumers = config.get("outside_consumers") or {}
    used_allowlist = set()
    for rel in [*sources, *_noodles_tests(root)]:
        tree = trees.get(rel) or _parse(root, rel, violations, "R8")
        if tree is None:
            continue
        own = _layer_of(rel)
        parts = pathlib.PurePosixPath(rel).parts
        test_layer = parts[3] if (len(parts) > 4 and parts[2] == "testenv"
                                  and parts[3] in LAYER_PACKAGES) else None
        consumer = _consumer_layers(rel, consumers)
        may_import = (layers.get(_family(own)) or {}).get("may_import") or [] if own else []
        for line, dotted_names, names, _, dynamic in _import_records(tree, rel):
            if own is not None and dynamic and not dotted_names and rel not in dynamic_ok:
                violations.append(
                    f"{rel}:{line}: R7 dynamic import with a computed name in the "
                    f"{own} layer; only the catalog plugin loader may do that "
                    f"(dynamic_imports in {NOODLES_LAYERS})")
            for dotted in dotted_names:
                references = _layer_reference(dotted, names)
                for layer, deeper, imported in references:
                    if (own is not None and _family(own) == layer) or test_layer == layer:
                        continue
                    if consumer is not None and layer not in consumer:
                        violations.append(
                            f"{rel}:{line}: R8 {rel} may import only "
                            f"{', '.join(consumer)} of the layer packages, not {layer}")
                    for key in _reach_ins(layer, deeper, imported):
                        if key in (allowlist.get(rel) or ()):
                            used_allowlist.add((rel, key))
                        else:
                            violations.append(
                                f"{rel}:{line}: R8 {key} reaches past the {layer} "
                                f"package; import public names from "
                                f"{NOODLES_PACKAGE}.{layer}")
                if own is None:
                    continue
                hits = [hit for layer, deeper, imported in references
                        for hit in _reference_layer(layer, deeper, imported)]
                shown = dotted
                if not references:
                    resolved = _resolve(dotted, names, index, rel)
                    shown = ", ".join(_noodles_module(hit) for hit in resolved) or dotted
                    for hit in resolved:
                        hits.extend([_layer_of(hit)] if _layer_of(hit) else
                                    (targets.get(hit) or ["unmapped"]))
                if hits and not any(_allowed(own, hit, may_import) for hit in hits):
                    violations.append(
                        f"{rel}:{line}: R7 the {own} layer imports {shown} "
                        f"({'/'.join(hits)}); {_family(own)} may import "
                        f"{', '.join(may_import) or 'no other layer'}")
                for toolkit in _toolkits_named(dotted, names, toolkit_roots):
                    allowed_layers = toolkits.get(toolkit) or []
                    if _family(own) not in allowed_layers:
                        violations.append(
                            f"{rel}:{line}: R10 {dotted} ({toolkit}) imported by the "
                            f"{own} layer; {toolkit} belongs to "
                            f"{', '.join(allowed_layers) or 'no layer'}")
        if own is not None and _family(own) not in ("view", "host"):
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
                    args = node.args
                    every = [*args.posonlyargs, *args.args, *args.kwonlyargs,
                             *(a for a in (args.vararg, args.kwarg) if a)]
                    if any(arg.arg == "view" for arg in every):
                        name = getattr(node, "name", "lambda")
                        violations.append(
                            f"{rel}:{node.lineno}: R11 {name} takes a parameter named "
                            f"view in the {own} layer; only view/ and host/ may")
        if own is not None and rel in trees:
            for line, what in _usd_writes(trees[rel], rel):
                violations.append(
                    f"{rel}:{line}: R13 {what} writes USD in the {own} layer; "
                    f"Usd/Sdf writes belong in {EDIT_PACKAGE} (dispatch an intent "
                    "on the model's Editor)")

    for rel, keys in sorted(allowlist.items()):
        for key in keys:
            if (rel, key) not in used_allowlist:
                violations.append(
                    f"{rel}:0: R8 allowlist entry {key} is no longer needed; remove it "
                    f"from {NOODLES_LAYERS} (the allowlist only shrinks)")
    counts["surface_allowlist"] = sum(len(keys) for keys in allowlist.values())

    # R9 sealed packages and the API manifest.
    for layer in sealed:
        if (root / NOODLES_ROOT / layer).is_dir():
            _check_sealed(root, layer, sources, manifest, violations)
        else:
            violations.append(f"{NOODLES_ROOT}/{layer}:0: R9 sealed layer {layer} "
                              "has no package")
    for layer in sorted(set((manifest.get("layers") or {})) - set(sealed)):
        violations.append(f"{NOODLES_API}:0: R9 {NOODLES_API} lists {layer}, "
                          "which is not a sealed layer")

    # R6 ratchets: a count may fall, never rise.
    baseline = config.get("ratchet") or {}
    for name in RATCHETS:
        recorded = baseline.get(name)
        if type(recorded) is not int or recorded < 0:
            violations.append(f"{NOODLES_LAYERS}:0: R6 ratchet {name} has no recorded "
                              "baseline; run with --write-baseline")
        elif counts[name] > recorded:
            violations.append(
                f"{NOODLES_LAYERS}:0: R6 {_RATCHET_LABELS[name]} rose from "
                f"{recorded} to {counts[name]}; the count may only go down")
    return violations, counts, detail


def _write_baseline(root, config):
    """Record missing ratchet counts and lower recorded ones; never raise."""
    _, counts, _ = _check_noodles(root, config, {})
    ratchet = config.setdefault("ratchet", {})
    changed = []
    for name in RATCHETS:
        recorded = ratchet.get(name)
        if type(recorded) is not int or counts[name] < recorded:
            ratchet[name] = counts[name]
            changed.append(f"{name}={counts[name]}")
    if changed:
        (root / NOODLES_LAYERS).write_text(
            json.dumps(config, indent=2) + "\n", encoding="utf-8", newline="\n")
    return changed


_SELF_CASES = [
    (
        "unassigned new method",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n\n    def _planned_probe(self):\n"
            "        pass\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        ["R1 _planned_probe"],
    ),
    (
        "stale assignment",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {
                                "_model_read": "model",
                                "_gone_method": "render",
                            },
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        ["R1 _gone_method"],
    ),
    (
        "unassigned layer value",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "unassigned"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        ["R1 _model_read: layer is still unassigned"],
    ),
    (
        "unknown layer name",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "graphics"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        ["R1 _model_read: layer 'graphics'"],
    ),
    (
        "property pair shares one entry",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    @property\n    def nodeGraph"
            "(self):\n        return self._nodeGraph\n\n    @nodeGraph.setter\n"
            "    def nodeGraph(self, value):\n        self._nodeGraph = value\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"nodeGraph": "model"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        [],
    ),
    (
        "Qt import in a stage_sync module",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/stage_sync.py": {"layer": "stage_sync"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/stage_sync.py": "from pxr.Usdviewq.qt import "
            "QTimer\n",
        },
        ["R2 pxr.Usdviewq"],
    ),
    (
        "Qt import in an interaction module",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/interaction.py": {"layer": "interaction"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/interaction.py": "from PySide6 import QtCore\n",
        },
        [],
    ),
    (
        "GL import in a render module",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/render.py": {"layer": "render"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/render.py": "from OpenGL import GL\n",
        },
        [],
    ),
    (
        "GL import in a model module",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/model.py": {"layer": "model"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/model.py": "import OpenGL.GL as gl\n",
        },
        ["R2 OpenGL.GL"],
    ),
    (
        "Qt import hidden inside a function",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/selection.py": {"layer": "selection"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/selection.py": "def _show_menu():\n"
            "    from PySide2 import QtWidgets\n"
            "    return QtWidgets\n",
        },
        ["R2 PySide2"],
    ),
    (
        "from pxr import Usdviewq",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/coordinator.py": {"layer": "coordinator"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/coordinator.py": "from pxr import Usdviewq\n",
        },
        ["R2 Usdviewq"],
    ),
    (
        "native re-export in a non-UI module",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/stage_sync.py": {"layer": "stage_sync"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/stage_sync.py": "from UsdNoodles.core import "
            "LinkData\nfrom UsdNoodles.spatial import SpatialIndex\n",
        },
        [],
    ),
    (
        "module over the ceiling",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/model.py": {"layer": "model"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/model.py": "# pad\n" * (PLUGIN_CEILING + 1),
        },
        [f"R3 {PLUGIN_CEILING + 1} physical lines"],
    ),
    (
        "grown ceiling",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/model.py": {"layer": "model"},
                    },
                    "line_ceilings": {f"{PACKAGE_DIR}/model.py": 3},
                }
            ),
            f"{PACKAGE_DIR}/model.py": "a = 1\nb = 2\nc = 3\nd = 4\ne = 5\n",
        },
        ["R3 5 physical lines exceeds the ceiling 3"],
    ),
    (
        "ceiling for a removed file",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        }
                    },
                    "line_ceilings": {f"{PACKAGE_DIR}/gone.py": 800},
                }
            ),
        },
        ["records a ceiling for plugin/usdNoodles/graphview/gone.py"],
    ),
    (
        "module with no inventory entry",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/stage_sync.py": "from UsdNoodles.core import "
            "LinkData\n",
        },
        ["R2 module has no layer entry"],
    ),
    (
        "module layer still unassigned",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/model.py": {"layer": "unassigned"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/model.py": "def _nodes():\n    return []\n",
        },
        ["R2 plugin/usdNoodles/graphview/model.py: layer is still unassigned"],
    ),
    (
        "dotted pxr.Usdviewq import",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/model.py": {"layer": "model"},
                    },
                    "line_ceilings": {},
                }
            ),
            f"{PACKAGE_DIR}/model.py": "import pxr.Usdviewq\nfrom OpenGL.error "
            "import PyGLError\n",
        },
        ["R2 pxr.Usdviewq", "R2 OpenGL.error"],
    ),
    (
        "inventory names the wrong class",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": "GraphViewLegacy",
                            "symbols": {"_model_read": "model"},
                        }
                    },
                    "line_ceilings": {},
                }
            ),
        },
        ["R1 tools/graphViewLayers.json records class 'GraphViewLegacy'"],
    ),
    (
        "clean tree",
        {
            GRAPHVIEW_FILE: "class GraphView:\n    def _model_read(self):\n"
            "        return self.nodes\n",
            INVENTORY: json.dumps(
                {
                    "version": 1,
                    "files": {
                        GRAPHVIEW_FILE: {
                            "class": CLASS_NAME,
                            "symbols": {"_model_read": "model"},
                        },
                        f"{PACKAGE_DIR}/stage_sync.py": {"layer": "stage_sync"},
                    },
                    "line_ceilings": {GRAPHVIEW_FILE: 3},
                }
            ),
            f"{PACKAGE_DIR}/stage_sync.py": "from UsdNoodles.core import "
            "LinkData\n",
        },
        [],
    ),
]


_RENDER_PROBE = f"{PACKAGE_DIR}/render_nodes.py"
_PLUGIN_PROBE = "plugin/rigExecUsdview/testenv/testLineLimit.py"

# Start from the smallest composed view; the legacy cases above still exercise R1.
_COMPOSED_SOURCES = {
    GRAPHVIEW_FILE: "from .graphview.view import GraphView\n",
    VIEW_FILE: "class GraphView(GraphWidgetBase):\n    def refresh(self): pass\n",
    _RENDER_PROBE: "from .frame import Frame\nfrom OpenGL import GL\n",
}
_COMPOSED_INVENTORY = {
    "files": {
        GRAPHVIEW_FILE: {"layer": "compat"},
        VIEW_FILE: {"layer": "coordinator", "symbols": {"refresh": "coordinator"}},
        _RENDER_PROBE: {"layer": "render"},
    },
    "line_ceilings": {GRAPHVIEW_FILE: 800, VIEW_FILE: 800},
}


def _composed_case(label, overrides, expected):
    return (label, {**_COMPOSED_SOURCES, INVENTORY: json.dumps(_COMPOSED_INVENTORY),
                    **overrides}, expected)


_SELF_CASES += [
    _composed_case("clean composed tree at the limits", {
        VIEW_FILE: _COMPOSED_SOURCES[VIEW_FILE] + "# pad\n" * 798,
        _PLUGIN_PROBE: "# pad\n" * 3000,
    }, []),
    _composed_case("plugin test over the ceiling", {
        _PLUGIN_PROBE: "# pad\n" * 3001,
    }, [f"{_PLUGIN_PROBE}:3001: R3 3001 physical lines"]),
    _composed_case("coordinator over the ceiling", {
        VIEW_FILE: _COMPOSED_SOURCES[VIEW_FILE] + "# pad\n" * 799,
    }, [f"{VIEW_FILE}:801: R3 801 physical lines exceeds the ceiling 800"]),
    _composed_case("shim over the ceiling", {
        GRAPHVIEW_FILE: _COMPOSED_SOURCES[GRAPHVIEW_FILE] + "# pad\n" * 800,
    }, [f"{GRAPHVIEW_FILE}:801: R3 801 physical lines exceeds the ceiling 800"]),
    _composed_case("renderer imports model writers", {
        _RENDER_PROBE: "import graphview.model as m\n"
        "from UsdNoodles.graphview import selection as s\n"
        "from .editing import Editor as E\n"
        "def helper():\n    from . import view as v\n",
    }, [f"R4 {name} imported by a render-layer module" for name in
        ("model", "selection", "editing", "view")]),
    _composed_case("shim cannot hide an unassigned method", {
        VIEW_FILE: _COMPOSED_SOURCES[VIEW_FILE] + "    def new_method(self): pass\n",
    }, ["R1 new_method: no layer assigned"]),
    _composed_case("methods need an owning layer", {
        f"{PACKAGE_DIR}/compat.py": "def bind_compat(cls):\n    cls.draw = render.draw\n",
        INVENTORY: json.dumps({**_COMPOSED_INVENTORY, "files": {
            **_COMPOSED_INVENTORY["files"],
            f"{PACKAGE_DIR}/compat.py": {"layer": "compat", "symbols": {"draw": "compat"}},
        }}),
    }, ["R1 draw: record its owning layer"]),
    _composed_case("explicit ceilings cannot exceed 800 or be omitted", {
        INVENTORY: json.dumps({**_COMPOSED_INVENTORY, "line_ceilings": {VIEW_FILE: 801}}),
    }, [f"{rel}:0: R3 {INVENTORY} must record an explicit ceiling"
        for rel in (GRAPHVIEW_FILE, VIEW_FILE)]),
]


# Stage 7 retires graphView.py: the composed widget base is checked on its own.
_EVENTS_PROBE = f"{PACKAGE_DIR}/interaction_events.py"
_RETIRED_INVENTORY = {
    "files": {_EVENTS_PROBE: {"layer": "interaction",
                              "symbols": {"wheelEvent": "interaction"}}},
    "line_ceilings": {},
}
_SELF_CASES += [
    ("retired graphView.py with every composed symbol assigned", {
        _EVENTS_PROBE: "class GraphWidgetBase:\n    def wheelEvent(self, e): pass\n",
        INVENTORY: json.dumps(_RETIRED_INVENTORY),
    }, []),
    ("retired graphView.py still checks composed symbols", {
        _EVENTS_PROBE: "class GraphWidgetBase:\n    def wheelEvent(self, e): pass\n"
        "    def newGesture(self): pass\n",
        INVENTORY: json.dumps(_RETIRED_INVENTORY),
    }, ["R1 newGesture: no layer assigned"]),
]


# usdNoodles target-layer cases: a five-layer fixture with one old module.
_N = NOODLES_ROOT
_REEXPORT = "from .api import *\nfrom .api import __all__\n"


def _noodles_config(**overrides):
    config = {
        "sealed_layers": ["model", "viewmodel", "view", "api", "host"],
        "layers": {
            "native": {"may_import": []},
            "model": {"may_import": ["native.core"]},
            "viewmodel": {"may_import": ["model", "native.core"]},
            "view": {"may_import": ["viewmodel", "native.render"]},
            "api": {"may_import": ["model", "viewmodel", "view"]},
            "host": {"may_import": ["api", "model", "viewmodel", "view"]},
        },
        "toolkits": {"pxr.Usdviewq": ["host"], "PySide6": ["view", "host"],
                     "OpenGL": ["view"]},
        "toolkit_roots": {"pxr.Usdviewq": ["pxr.Usdviewq"],
                          "PySide6": ["PySide6", "PySide2", "QtCore"],
                          "OpenGL": ["OpenGL"]},
        "outside_consumers": {"tests/testUsdviewNoodles*.py": ["api"]},
        "allowlist": {},
        "dynamic_imports": [],
        "targets": {f"{_N}/old.py": ["model"], f"{_N}/oldView.py": ["view"]},
        "ratchet": {name: 0 for name in RATCHETS},
    }
    config.update(overrides)
    return config


def _noodles_fixture():
    files = {f"{_N}/old.py": "VALUE = 1\n", f"{_N}/oldView.py": "VALUE = 2\n"}
    for layer in ("model", "viewmodel", "view", "api", "host"):
        files[f"{_N}/{layer}/__init__.py"] = _REEXPORT
        files[f"{_N}/{layer}/api.py"] = "__all__ = []\n"
        files[f"{_N}/{layer}/internal/__init__.py"] = ""
    return files


def _noodles_case(label, overrides, expected, config=None, manifest=None):
    files = {**_noodles_fixture(), **overrides}
    files = {rel: text for rel, text in files.items() if text is not None}
    files[NOODLES_LAYERS] = json.dumps(config or _noodles_config())
    files[NOODLES_API] = json.dumps(manifest or {"layers": {
        layer: {"exports": {}} for layer in ("model", "viewmodel", "view", "api", "host")}})
    return label, files, expected


_EDITOR = "class Editor:\n    def __init__(self, stage, *, history=None):\n        pass\n\n" \
          "    def execute(self, intent):\n        pass\n"
_EDITOR_RECORD = {"kind": "class", "params": ["stage", "*", "history"],
                  "methods": {"execute": ["intent"]}}


def _manifest(**exports):
    layers = {layer: {"exports": {}} for layer in ("model", "viewmodel", "view", "api", "host")}
    for layer, names in exports.items():
        layers[layer]["exports"] = names
    return {"layers": layers}


_NOODLES_CASES = [
    _noodles_case("clean five-layer fixture", {}, []),
    _noodles_case("view model imports the view", {
        f"{_N}/viewmodel/internal/x.py": "from UsdNoodles.view import GraphCanvas\n",
    }, ["R7 the viewmodel layer imports UsdNoodles.view (view)"]),
    _noodles_case("function-scope upward import counts and ratchets", {
        f"{_N}/model/internal/x.py": "def f():\n    from UsdNoodles import viewmodel\n",
    }, ["R7 the model layer imports UsdNoodles", "R6 function-scope imports rose from 0 to 1"]),
    _noodles_case("importlib upward and computed imports", {
        f"{_N}/model/internal/x.py": "import importlib\nNAME = 'x'\n"
        "importlib.import_module('UsdNoodles.view')\nimportlib.import_module(NAME)\n",
    }, ["R7 the model layer imports UsdNoodles.view", "R7 dynamic import with a computed name"]),
    _noodles_case("reach into another layer's internal", {
        f"{_N}/view/internal/x.py": "from UsdNoodles.viewmodel.internal.frame import Frame\n",
    }, ["R8 UsdNoodles.viewmodel.internal.frame reaches past the viewmodel package"]),
    _noodles_case("relative reach and underscore names", {
        f"{_N}/api/internal/x.py": "from ...model import _secret\n"
        "from ...view.api import GraphCanvas\n",
    }, ["R8 UsdNoodles.model._secret reaches past", "R8 UsdNoodles.view.api reaches past"]),
    _noodles_case("old file reach-in fails", {
        f"{_N}/old.py": "from UsdNoodles.model.internal import state\n",
    }, ["R8 UsdNoodles.model.internal reaches past the model package"]),
    _noodles_case("allowlisted old reach-in passes", {
        f"{_N}/old.py": "from UsdNoodles.model.internal import state\n",
    }, [], config=_noodles_config(
        allowlist={f"{_N}/old.py": ["UsdNoodles.model.internal"]},
        ratchet={**{name: 0 for name in RATCHETS}, "surface_allowlist": 1})),
    _noodles_case("allowlist only shrinks", {}, [
        "R8 allowlist entry UsdNoodles.model.internal is no longer needed",
        "R6 surface-rule allowlist entries rose from 0 to 1"],
        config=_noodles_config(allowlist={f"{_N}/old.py": ["UsdNoodles.model.internal"]})),
    _noodles_case("tests reach only their own layer; usdview suites only api", {
        f"{_N}/testenv/model/testState.py": "from UsdNoodles.model.internal.state import S\n",
        f"{_N}/testenv/testOld.py": "from UsdNoodles.view.internal.canvas import C\n",
        "tests/testUsdviewNoodlesX.py": "from UsdNoodles.model import Editor\n"
        "from UsdNoodles.api import open_editor\n",
    }, ["R8 UsdNoodles.view.internal.canvas reaches past",
        "R8 tests/testUsdviewNoodlesX.py may import only api of the layer packages, not model"]),
    _noodles_case("export missing from the manifest", {
        f"{_N}/model/api.py": _EDITOR + "\n__all__ = ['Editor']\n",
    }, ["R9 model exports 'Editor', which tools/usdNoodlesApi.json does not list"]),
    _noodles_case("manifest export that is gone", {}, [
        "R9 tools/usdNoodlesApi.json lists 'Editor', which model.api.__all__ no longer exports"],
        manifest=_manifest(model={"Editor": _EDITOR_RECORD})),
    _noodles_case("signature drift", {
        f"{_N}/model/api.py": _EDITOR.replace("history=None", "journal=None")
        + "\n__all__ = ['Editor']\n",
    }, ["R9 model.Editor signature"], manifest=_manifest(model={"Editor": _EDITOR_RECORD})),
    _noodles_case("re-export through internal matches the manifest", {
        f"{_N}/model/internal/editor.py": _EDITOR,
        f"{_N}/model/api.py": "from .internal.editor import Editor\n\n__all__ = ['Editor']\n",
        f"{_N}/viewmodel/internal/x.py": "from UsdNoodles.model import Editor\n",
    }, [], manifest=_manifest(model={"Editor": _EDITOR_RECORD})),
    _noodles_case("__all__ must be a literal", {
        f"{_N}/view/api.py": "__all__ = list(globals())\n",
    }, ["R9 plugin/usdNoodles/view/api.py must assign __all__ once"]),
    _noodles_case("package __init__ only re-exports", {
        f"{_N}/model/__init__.py": _REEXPORT + "from .internal import state\n",
        f"{_N}/model/stray.py": "",
    }, ["R9 plugin/usdNoodles/model/__init__.py must only re-export",
        "R9 plugin/usdNoodles/model/stray.py sits outside"]),
    _noodles_case("host adapter package is sealed too", {
        f"{_N}/host/usdview/__init__.py": "from .internal.plugin import register\n",
        f"{_N}/host/usdview/internal/plugin.py": "from pxr import Usdviewq\n"
        "from UsdNoodles.api import open_editor\n",
        f"{_N}/host/usdview/stray.py": "",
        f"{_N}/old.py": "from UsdNoodles.host.usdview import register\n",
    }, ["R9 plugin/usdNoodles/host/usdview/stray.py sits outside"]),
    _noodles_case("toolkits by layer", {
        f"{_N}/model/internal/qt.py": "from PySide6 import QtCore\n",
        f"{_N}/viewmodel/internal/gl.py": "from OpenGL import GL\n",
        f"{_N}/view/internal/shim.py": "from pxr.Usdviewq.qt import QtCore\n",
        f"{_N}/view/internal/ok.py": "from PySide6 import QtWidgets\nfrom OpenGL import GL\n",
        f"{_N}/host/internal/ok.py": "from pxr import Usdviewq\nimport PySide6.QtCore\n",
    }, ["R10 PySide6 (PySide6) imported by the model layer",
        "R10 OpenGL (OpenGL) imported by the viewmodel layer",
        "R10 pxr.Usdviewq.qt (pxr.Usdviewq) imported by the view layer"]),
    _noodles_case("no view parameter below the view", {
        f"{_N}/model/internal/x.py": "def paint(view):\n    pass\n",
        f"{_N}/viewmodel/internal/x.py": "handler = lambda *, view: None\n",
        f"{_N}/view/internal/x.py": "def paint(view):\n    pass\n",
    }, ["R11 paint takes a parameter named view in the model layer",
        "R11 lambda takes a parameter named view in the viewmodel layer"]),
    _noodles_case("native facades and old targets", {
        f"{_N}/model/internal/a.py": "from UsdNoodles.native import core\n"
        "from UsdNoodles.native.render import Renderer\nfrom UsdNoodles import oldView\n"
        "from UsdNoodles.old import VALUE\n",
        f"{_N}/api/internal/b.py": "from UsdNoodles.host import usdview\n",
    }, ["R7 the model layer imports UsdNoodles.native.render (native.render)",
        "R7 the model layer imports UsdNoodles.oldView (view)",
        "R7 the api layer imports UsdNoodles.host (host)"]),
    _noodles_case("target map: missing, stale and unknown", {
        f"{_N}/newOld.py": "",
        f"{_N}/oldView.py": None,
    }, ["R5 no target layer", "R5 tools/usdNoodlesLayers.json maps a file that is gone",
        "R5 target ['graphics']"],
        config=_noodles_config(targets={f"{_N}/old.py": ["graphics"],
                                        f"{_N}/oldView.py": ["view"]})),
    _noodles_case("view attributes and cycles ratchet", {
        f"{_N}/old.py": "from . import oldView\n\ndef f(view):\n    return view.nodes\n",
        f"{_N}/oldView.py": "def g(view):\n    from . import old\n    return view.zoom\n",
    }, ["R6 distinct view.* attributes outside the view layer rose from 0 to 1",
        "R6 function-scope imports rose from 0 to 1",
        "R6 import cycles rose from 0 to 1"]),
    _noodles_case("old files reach usdview only through the Qt shims", {
        f"{_N}/old.py": "from pxr.Usdviewq.settings import StateSource\n"
        "from pxr.Usdviewq.qt import QtCore\nfrom pxr.Usdviewq import qt\n",
        f"{_N}/oldView.py": "from pxr import Usdviewq, Tf\nimport pxr.Usdviewq.qt\n",
        f"{_N}/oldHost.py": "from pxr.Usdviewq import plugin\n",
    }, ["R12 pxr.Usdviewq.settings.StateSource imported by a file whose target is model",
        "R12 pxr.Usdviewq imported by a file whose target is view"],
        config=_noodles_config(
            qt_shims=["pxr.Usdviewq.qt"],
            targets={f"{_N}/old.py": ["model"], f"{_N}/oldView.py": ["view"],
                     f"{_N}/oldHost.py": ["host", "viewmodel"]})),
    _noodles_case("USD writes only in the model's edit package", {
        f"{_N}/model/internal/edit/w.py": "def f(attr, spec):\n    attr.Set(1)\n"
        "    spec.default = 2\n",
        f"{_N}/model/internal/x.py": "def f(prim):\n    prim.SetActive(False)\n"
        "    prim.CreateAttribute('a', None)\n    layer = Sdf.Layer.CreateAnonymous()\n"
        "    prim.GetStage().SetEditTarget(layer)\n",
        f"{_N}/viewmodel/internal/y.py": "from UsdNoodles.model import authoring\n"
        "def f(prim, proxy):\n    authoring.write_node_position(prim, (0, 0))\n"
        "    proxy.explicitItems = []\n    self_check = prim.Settle()\n"
        "from UsdNoodles.model import intents as i\nPAYLOAD = i.SetValue('/a.b', (1,), 'auto')\n"
        "Tf.Type.Define(object)\n",
        f"{_N}/old.py": "from UsdNoodles.model import authoring as a\n"
        "def f(prim):\n    a.activation_step(prim, None)\n    prim.RemoveProperty('x')\n"
        "    self.default = 1\n",
    }, ["R13 SetActive() writes USD in the model layer",
        "R13 CreateAttribute() writes USD in the model layer",
        "R13 authoring.write_node_position writes USD in the viewmodel layer",
        "R13 .explicitItems = writes USD in the viewmodel layer",
        "R6 Usd/Sdf writes outside model/internal/edit rose from 0 to 2"]),
    _noodles_case("view model imports USD types and writes model nodes", {
        f"{_N}/viewmodel/internal/x.py": "from pxr import Usd, Gf, Tf\nimport pxr.Sdf\n"
        "def f(node, clickedNode, nodes):\n    from pxr.Usd import Stage\n"
        "    node.position = 1\n    clickedNode.zOrder, nodes.x = 2, 3\n"
        "    setattr(node, 'a', 1)\n    nodes.y = node.z\n",
        f"{_N}/model/internal/y.py": "from pxr import Usd\n\ndef f(node):\n    node.position = 1\n",
    }, ["R6 pxr.Usd/Sdf/Gf imports under viewmodel/ rose from 0 to 4",
        "R6 model-node attribute assignments under viewmodel/ rose from 0 to 3",
        "R6 function-scope imports rose from 0 to 1"]),
    _noodles_case("view reaches private session names; compat names count", {
        f"{_N}/view/internal/x.py": "def f(view, session):\n    view.session._x()\n"
        "    session._y = 1\n    getattr(view.session, '_z', None)\n"
        "    view.session.public()\n    view._own = session.__class__\n",
        f"{_N}/viewmodel/internal/y.py": "def f(session):\n    session._x()\n",
        f"{_N}/api/internal/session.py": "CANVAS_PORT = ('update', 'width')\n"
        "KEYS = ('a', 'b')\nVIEW_MODEL_FORWARDS = (('zoom', 'viewport', 'zoom'),) + "
        "tuple(('_c' + k, 'settings', k) for k in KEYS)\n",
    }, ["R6 session._* (private session name) uses under view/ rose from 0 to 3",
        "R6 CANVAS_PORT names in api/internal/session.py rose from 0 to 2",
        "R6 VIEW_MODEL_FORWARDS names in api/internal/session.py rose from 0 to 3"]),
    _noodles_case("handlers taking the whole session count", {
        f"{_N}/viewmodel/internal/handlers/x.py": "def f(session, a):\n"
        "    session._x()\n    session.public()\n    getattr(session, '_y', None)\n\n"
        "def g(port, a):\n    return port._z\n\n"
        "def h(*, session):\n    session._w = 1\n\n"
        "class C:\n    def m(session):\n        pass\n",
        f"{_N}/viewmodel/internal/y.py": "def f(session):\n    session._x()\n",
    }, ["R6 handler functions taking the whole session first rose from 0 to 1",
        "R6 session._* (private session name) uses under the handlers rose from 0 to 3"]),
    _noodles_case("compat names the checker cannot count fail", {
        f"{_N}/api/internal/session.py": "CANVAS_PORT = tuple(make())\n",
    }, ["R6 CANVAS_PORT names in api/internal/session.py rose from 0 to 10000"]),
    _noodles_case("sealed layer without a package", {
        f"{_N}/host/__init__.py": None, f"{_N}/host/api.py": None,
        f"{_N}/host/internal/__init__.py": None,
    }, ["R9 sealed layer host has no package"]),
]


def _self_test():
    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        for label, source_files, expected in [*_SELF_CASES, *_NOODLES_CASES]:
            # Labels carry ':' and ',' (rule names), which Windows
            # forbids in a directory name; keep only portable chars.
            safe = "".join(
                ch if ch.isalnum() or ch in "_.-" else "_" for ch in label)
            root = pathlib.Path(tmp) / f"case{safe}"
            for rel, text in source_files.items():
                path = root / rel
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8", newline="\n")
            if INVENTORY in source_files:
                hits = _check(root, _read_json(root / INVENTORY))
            else:
                hits = _check_noodles(root, _read_json(root / NOODLES_LAYERS),
                                      _read_json(root / NOODLES_API))[0]
            if len(hits) != len(expected):
                failures.append(
                    f"{label}: got {len(hits)} violation(s) {hits}, expected "
                    f"{len(expected)}"
                )
                continue
            for fragment in expected:
                if not any(fragment in line for line in hits):
                    failures.append(f"{label}: missing {fragment!r} in {hits}")
    if failures:
        for failure in failures:
            print(f"self-test FAIL {failure}")
        return 1
    print(
        f"ok: graphview layer checker self-test passed ({len(_SELF_CASES)} "
        f"inventory cases, {len(_NOODLES_CASES)} usdNoodles layer cases)"
    )
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Check the GraphView layer inventory against the checkout."
    )
    parser.add_argument(
        "--root",
        default=str(pathlib.Path(__file__).resolve().parent.parent),
        help="checkout root to inspect (default: the repository root)",
    )
    parser.add_argument(
        "--write-inventory",
        action="store_true",
        help='add newly appearing symbols as "unassigned" without touching '
        "existing assignments",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="run the rules over synthetic sources and print a verdict",
    )
    parser.add_argument(
        "--write-baseline",
        action="store_true",
        help=f"record missing usdNoodles ratchet counts in {NOODLES_LAYERS} and "
        "lower recorded ones that fell; never raises a count",
    )
    args = parser.parse_args(argv)

    if args.self_test:
        return _self_test()

    root = pathlib.Path(args.root).resolve()
    inventory_path = root / INVENTORY
    if not inventory_path.is_file():
        print(f"{INVENTORY}:0: the layer inventory is missing")
        return 1
    try:
        inventory = _read_json(inventory_path)
    except (json.JSONDecodeError, ValueError) as error:
        print(f"{INVENTORY}:0: {INVENTORY} is not readable JSON: {error}")
        return 1

    if args.write_inventory:
        added = _write_inventory(root, inventory)
        if added:
            print(
                f"{INVENTORY}: added {len(added)} entry(ies) as unassigned: "
                f"{', '.join(added)}"
            )

    violations = _check(root, inventory)

    loaded = {}
    for name in (NOODLES_LAYERS, NOODLES_API):
        try:
            loaded[name] = _read_json(root / name)
        except FileNotFoundError:
            violations.append(f"{name}:0: {name} is missing")
        except (json.JSONDecodeError, ValueError) as error:
            violations.append(f"{name}:0: {name} is not readable JSON: {error}")
    counts = None
    if len(loaded) == 2:
        config, manifest = loaded[NOODLES_LAYERS], loaded[NOODLES_API]
        if args.write_baseline:
            changed = _write_baseline(root, config)
            print(f"{NOODLES_LAYERS}: baseline "
                  f"{'recorded ' + ', '.join(changed) if changed else 'unchanged'}")
        noodles, counts, detail = _check_noodles(root, config, manifest)
        violations.extend(noodles)
        baseline = config.get("ratchet") or {}
        print("usdNoodles ratchets (measured / recorded baseline; a count may only fall):")
        for name in RATCHETS:
            print(f"  {_RATCHET_LABELS[name]}: {counts[name]} / {baseline.get(name, 'none')}")
        for cycle in detail["cycles"]:
            print("  cycle: " + " -> ".join(
                rel[len(NOODLES_ROOT) + 1:] for rel in cycle))
        lowered = [name for name in RATCHETS
                   if type(baseline.get(name)) is int and counts[name] < baseline[name]]
        if lowered:
            print(f"  note: {', '.join(lowered)} fell below the baseline; lock the gain "
                  "in with --write-baseline")

    if violations:
        for violation in violations:
            print(violation)
        print(f"GraphView layer check failed: {len(violations)} violation(s)")
        return 1
    definitions, total, _ = _graphview_definitions(root) or ([], 0, 0)
    symbols = (inventory.get("files", {}).get(GRAPHVIEW_FILE) or {}).get(
        "symbols"
    ) or {}
    if (inventory.get("files", {}).get(GRAPHVIEW_FILE) or {}).get("layer") == "compat":
        print(f"ok: {GRAPHVIEW_FILE} re-exports {VIEW_FILE}; "
              f"both have explicit ceilings at or below {VIEW_CEILING} lines")
    elif _retired(root, inventory.get("files") or {}):
        print(f"ok: {GRAPHVIEW_FILE} is retired; the composed classes carry "
              f"their own layer assignments")
    else:
        print(
            f"ok: {len(symbols)} layer assignments cover the {total} direct "
            f"definitions ({len(definitions)} unique names) of class "
            f"{CLASS_NAME} in {GRAPHVIEW_FILE}"
        )
    print(f"ok: {len(_plugin_files(root))} plugin Python files within the "
          f"{PLUGIN_CEILING}-line ceiling")
    for rel, ceiling in sorted(inventory.get("line_ceilings", {}).items()):
        print(f"ok: {rel}: {_physical_lines(root / rel)} physical lines "
              f"within the {ceiling}-line ceiling")
    print(f"ok: every usdNoodles file has a target layer; the sealed layers "
          f"match {NOODLES_API}; no ratchet rose")
    return 0


if __name__ == "__main__":
    sys.exit(main())
