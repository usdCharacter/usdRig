#!/usr/bin/env python3
"""Fail on breaks of the mechanical rules that AGENTS.md used to state as prose.

usage: tools/check_agent_rules.py [--root DIR] [--self-test]

Each check is textual and runs in well under a second, so an agent runs it
with the rest of bin/lint instead of rereading the rules before every commit.

  usd-free-include   a `pxr/` include in a library that links no OpenUSD
  kernel-include     a `rigExecGraph/` include in a rigExecMath `*Kernel.h`,
                     which the USD-free runtime also compiles
  evalcore-source    a new .cpp/.c under libs/rigExecEvalCore, which would
                     change the installed source manifests
  scope-name         a string literal naming an authoring scope (`"Movers"`,
                     `"Solvers"`, ...) in an engine library: discovery goes
                     through schemas and wiring, never a scope name
  tracked-artifact   a tracked build tree, generated site, assistant state or
                     docs/sizzle file
  local-path         a tracked text file that spells a home directory
  stage-write        a stage-authoring call (CreateAttribute, SetEditTarget,
                     a session layer, ...) in a compile, evaluation, imaging,
                     playback or sampling library: only the authoring APIs,
                     the usdview editors and tools on their own stages write
  schema-literal     a string literal spelling a RigExec schema name
                     (`"RigExecControl"`, `"rigExec:moves"`, ...) in an engine
                     library outside libs/rigExecSchema and
                     TF_DEFINE_PRIVATE_TOKENS: name it through schemaNames.h
                     or schemaTokens.h
  md-link            a relative Markdown link to a file that is not tracked
  skill-index        a skills/<name>/SKILL.md without `name: <name>` and
                     `description:` front matter, or one AGENTS.md does not
                     link (and an AGENTS.md skill link to a missing file)
  example-fixture    a stage directly under examples/, examples/biped/ or
                     examples/components/ with no row in
                     tests/exampleFixtures.cmake; deeper folders need none

Indirect includes are not followed: bin/check_runtime_usd_free.sh compiles the
runtime with no `pxr` include path for that. The scan is the rule; it carries
no allowlist file. A deliberate exception is a change to this file:
STAGE_WRITE_EXEMPT, SCHEMA_LITERAL_KNOWN and EXAMPLE_UNLISTED record today's
sites and may only shrink.
"""
import argparse
import pathlib
import posixpath
import re
import subprocess
import sys
import tempfile

# Libraries that link no OpenUSD library.
USD_FREE_DIRS = (
    "libs/rigExecBinary",
    "libs/rigExecBuiltins",
    "libs/rigExecEvalCore",
    "libs/rigExecGpuDevice",
    "libs/rigExecGraph",
    "libs/rigExecMath",
    "libs/rigExecOps",
    "libs/rigExecRigTypes",
    "libs/rigExecRuntime",
    "libs/rigExecStdTypes",
)
EVALCORE_DIR = "libs/rigExecEvalCore"
EVALCORE_SOURCES = {"kinds.cpp"}
# Authoring code may create the conventional layout; nothing else may key on it.
SCOPE_NAME_EXEMPT = ("libs/rigExecAuthoring/",)
SOURCE_SUFFIXES = {".h", ".hpp", ".cpp", ".cc", ".c", ".inl"}
TEXT_SUFFIXES = SOURCE_SUFFIXES | {
    ".py", ".md", ".txt", ".cmake", ".json", ".usda", ".sh", ".bat", ".yml",
    ".yaml", ".toml", ".in", ".glsl", ".comp"}

_PXR_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]pxr/')
_GRAPH_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]rigExecGraph/')
_SCOPE_LITERAL = re.compile(r'"(Movers|Solvers|Controls|Joints|Weights)"')
_LOCAL_PATH = re.compile(
    r"(?<![\w.])(?:/home/[a-z][\w-]*/|/Users/[A-Za-z][\w-]*/|"
    r"[A-Za-z]:[\\/]+Users[\\/]+[A-Za-z][\w-]*)")
_ARTIFACT = re.compile(
    r"^(?:build[^/]*/|site/|docs/site/|docs/sizzle/|\.cache/|\.ccache/)|"
    r"(?:^|/)(?:CLAUDE\.local\.md|settings\.local\.json|\.DS_Store)$|"
    r"(?:^|/)\.(?:aider[^/]*|cursor)(?:/|$)|"
    r"^docs/.*\.html$")
_PLACEHOLDER_USERS = {"user", "username", "runner", "me", "you", "name"}

# Libraries that compile, evaluate, cache, sample or display a rig. They read
# the stage and never author it.
STAGE_READ_ONLY_DIRS = (
    "libs/rigExec/",
    "libs/rigExecGpu/",
    "libs/rigExecImaging/",
    "libs/rigExecPlayback/",
    "libs/rigExecSampler/",
    "libs/rigExecScene/",
)
# Tools inside those libraries that author their own stages.
STAGE_WRITE_EXEMPT = {
    "libs/rigExec/internal/inputReplay.cpp",        # replays onto its own stage
    "libs/rigExec/internal/inputReplayValues.cpp",
    "libs/rigExecImaging/profilerApi.cpp",          # profiler's own session copy
}
_STAGE_WRITE = re.compile(
    r"\b(?:CreateAttribute|CreateRelationship|CreatePrimvar|DefinePrim|"
    r"OverridePrim|CreateClassPrim|RemovePrim|SetEditTarget|GetSessionLayer|"
    r"SetMetadata|SetCustomData|SetCustomLayerData|SetTargets|AddTarget|"
    r"SetConnections|AddConnection|ClearDefault|SetActive|SetTypeName|"
    r"SdfCreatePrimInLayer|SdfCopySpec)\s*\(")
# Engine libraries whose stage-side names go through the schema constants.
SCHEMA_LITERAL_DIRS = (
    "libs/rigExec/", "libs/rigExecBake/", "libs/rigExecBinary/",
    "libs/rigExecEvalCore/", "libs/rigExecGraph/", "libs/rigExecImaging/",
    "libs/rigExecOps/", "libs/rigExecPlayback/", "libs/rigExecRuntime/",
    "libs/rigExecSampler/", "libs/rigExecScene/",
)
SCHEMA_NAMES = "libs/rigExecSchema/schemaNames.h"
# Sites that predate the check: (file, literal). The set may only shrink.
SCHEMA_LITERAL_KNOWN = {
    ("libs/rigExec/internal/movers/blendShapeMover.cpp",
     "inputs:weight"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:stretchCompliance"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:bendCompliance"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:gravity"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:damping"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:attract"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:thickness"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:collisionDepth"),
    ("libs/rigExec/internal/movers/clothMover.cpp",
     "inputs:friction"),
    ("libs/rigExec/internal/movers/curveMover.cpp",
     "RigExecControl"),
    ("libs/rigExec/internal/movers/curveMover.cpp",
     "RigExecJoint"),
    ("libs/rigExec/internal/movers/curveMover.cpp",
     "inputs:dropoffDistance"),
    ("libs/rigExec/internal/movers/curveMover.cpp",
     "inputs:driverWeights"),
    ("libs/rigExec/internal/movers/curveMover.cpp",
     "inputs:driverBaseWeights"),
    ("libs/rigExec/internal/rigEvaluatorValidation.cpp",
     "RigExecControl"),
    ("libs/rigExecScene/externalOps.cpp",
     "inputs:useBaseInput"),
}
_TOKEN_DECL = re.compile(r"\(\(\s*\w+\s*,\s*\"")
_STRING = re.compile(r'"((?:[^"\\\n]|\\.)*)"')
_MD_LINK = re.compile(r'\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
_FENCE = re.compile(r"^(```|~~~).*?^\1", re.M | re.S)
_FRONT = re.compile(r"\A---\n(.*?)\n---\n", re.S)


def _tracked(root):
    try:
        out = subprocess.run(["git", "-C", str(root), "ls-files", "-z"],
                             check=True, capture_output=True).stdout
        return [p for p in out.decode("utf-8").split("\0") if p]
    except (OSError, subprocess.CalledProcessError):
        return sorted(p.relative_to(root).as_posix()
                      for p in root.rglob("*") if p.is_file()
                      and ".git" not in p.relative_to(root).parts)


def _code_lines(text):
    """Yield (number, code) with comments removed; string contents are kept."""
    in_block = False
    for number, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if in_block:
            if "*/" in stripped:
                in_block = False
            continue
        if stripped.startswith("/*") and "*/" not in stripped:
            in_block = True
            continue
        if stripped.startswith(("//", "*")):
            continue
        yield number, line.split("//", 1)[0] if '"' not in line else line


def _schema_names(root):
    """RigExec type and namespaced property names spelled in schemaNames.h."""
    path = root / SCHEMA_NAMES
    if not path.is_file():
        return set()
    names = set(re.findall(r'=\s*"([^"]+)"', path.read_text(encoding="utf-8")))
    return {n for n in names if ":" in n[1:-1] or n.startswith("RigExec")}


def _markdown_hits(root, rel, text, tracked, folders):
    body = _FENCE.sub(lambda m: "\n" * m.group(0).count("\n"), text)
    for number, line in enumerate(body.splitlines(), 1):
        for match in _MD_LINK.finditer(line):
            url = match.group(1)
            if re.match(r"^[A-Za-z][\w+.-]*:", url) or url.startswith(("#", "<")):
                continue
            target = url.split("#", 1)[0]
            if not target:
                continue
            resolved = posixpath.normpath(
                posixpath.join(posixpath.dirname(rel), target))
            if resolved not in tracked and resolved not in folders:
                yield rel, number, "md-link", url


def _skill_hits(root, tracked):
    agents = root / "AGENTS.md"
    listed = set()
    if agents.is_file():
        for match in _MD_LINK.finditer(agents.read_text(encoding="utf-8")):
            target = posixpath.normpath(match.group(1).split("#", 1)[0])
            if target.startswith("skills/") and target.endswith("/SKILL.md"):
                listed.add(target)
    for rel in sorted(listed - tracked):
        yield "AGENTS.md", 0, "skill-index", f"links missing skill {rel}"
    for rel in sorted(tracked):
        parts = rel.split("/")
        if len(parts) != 3 or parts[0] != "skills" or parts[2] != "SKILL.md":
            continue
        front = _FRONT.match((root / rel).read_text(encoding="utf-8"))
        fields = dict(re.findall(r"^(\w+):\s*(.+)$", front.group(1), re.M)) \
            if front else {}
        if fields.get("name", "").strip() != parts[1] or not fields.get(
                "description", "").strip():
            yield rel, 1, "skill-index", (
                f"front matter needs name: {parts[1]} and a description")
        if rel not in listed:
            yield rel, 0, "skill-index", "not linked from AGENTS.md"


EXAMPLE_FIXTURES = "tests/exampleFixtures.cmake"
EXAMPLE_DIRS = ("examples", "examples/biped", "examples/components")
# Stages with no fixture row today. The first nine cannot pass rigExecPose
# on their own (exampleFixtures.cmake says why); the biped part stages had
# no row when this check landed. Remove an entry when its row lands.
EXAMPLE_UNLISTED = frozenset({
    "aimtest_xform_flattened.usd", "arcTestAsset.usda",
    "simple_rig_flattened.usd", "spider_legs_assembly.usd",
    "biped/Biped_body_center.usda", "biped/Biped_body_left.usda",
    "biped/Biped_body_right.usda", "biped/Biped_limb_zero.usda",
    "biped/Biped_face_normalization.usda",
} | {f"biped/Biped_{name}.usda" for name in (
    "anim_ikfk", "autoclav", "body_bendy", "body_breathing", "body_model",
    "body_picker", "body_psd", "body_psd_fixes", "body_spaces",
    "body_touch_regions", "body_wires", "brows", "cheeks", "eyes", "face",
    "face_parts", "face_picker", "face_psd", "face_rig", "face_touch_regions",
    "ikfk_match", "jaw", "lashes", "model_parts", "mouth", "spaces",
    "squetch", "stack_anim")})


def _example_hits(root, tracked):
    table = root / EXAMPLE_FIXTURES
    if not table.is_file():
        return
    rows = set(re.findall(r'^\s*"([^"|]+)\|', table.read_text(encoding="utf-8"),
                          re.M))
    for rel in sorted(tracked):
        folder, name = posixpath.split(rel)
        if folder not in EXAMPLE_DIRS or not name.endswith((".usd", ".usda")):
            continue
        stage = posixpath.relpath(rel, "examples")
        if stage not in rows and stage not in EXAMPLE_UNLISTED:
            yield rel, 0, "example-fixture", f"no row for {stage}"


def scan(root):
    root = pathlib.Path(root)
    hits = []
    files = _tracked(root)
    tracked = set(files)
    folders = {posixpath.dirname(f) for f in files}
    for folder in list(folders):
        while "/" in folder:
            folder = folder.rsplit("/", 1)[0]
            folders.add(folder)
    schema_names = _schema_names(root)
    hits.extend(_skill_hits(root, tracked))
    hits.extend(_example_hits(root, tracked))
    for rel in files:
        path = root / rel
        suffix = path.suffix
        if _ARTIFACT.search(rel):
            hits.append((rel, 0, "tracked-artifact", "remove from the index"))
            continue
        if suffix not in TEXT_SUFFIXES or not path.is_file():
            continue
        if rel.startswith(("thirdparty/", "third_party/", "plugin/usdNoodles/")):
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        if suffix == ".md":
            hits.extend(_markdown_hits(root, rel, text, tracked, folders))
        local = ("/home/" in text or "/Users/" in text or "Users\\" in text)
        for number, line in enumerate(text.splitlines() if local else (), 1):
            match = _LOCAL_PATH.search(line)
            if match and not any(f"/{u}/" in match.group(0).lower()
                                 or match.group(0).lower().endswith(u)
                                 for u in _PLACEHOLDER_USERS):
                hits.append((rel, number, "local-path", match.group(0)))
        if suffix not in SOURCE_SUFFIXES:
            continue
        usd_free = rel.startswith(tuple(d + "/" for d in USD_FREE_DIRS))
        kernel = (rel.startswith("libs/rigExecMath/")
                  and rel.endswith("Kernel.h"))
        scope = rel.startswith("libs/") and not rel.startswith(SCOPE_NAME_EXEMPT)
        read_only = (rel.startswith(STAGE_READ_ONLY_DIRS)
                     and rel not in STAGE_WRITE_EXEMPT)
        literal = (rel.startswith(SCHEMA_LITERAL_DIRS)
                   and "/generated/" not in rel)
        if rel.startswith(EVALCORE_DIR + "/") and suffix in {".cpp", ".cc", ".c"} \
                and path.name not in EVALCORE_SOURCES:
            hits.append((rel, 0, "evalcore-source",
                         "rigExecEvalCore stays header-only apart from "
                         + ", ".join(sorted(EVALCORE_SOURCES))))
        for number, code in _code_lines(text):
            if usd_free and _PXR_INCLUDE.search(code):
                hits.append((rel, number, "usd-free-include", code.strip()))
            if kernel and _GRAPH_INCLUDE.search(code):
                hits.append((rel, number, "kernel-include", code.strip()))
            if scope:
                match = _SCOPE_LITERAL.search(code)
                if match:
                    hits.append((rel, number, "scope-name", match.group(0)))
            if read_only:
                match = _STAGE_WRITE.search(code)
                if match:
                    hits.append((rel, number, "stage-write", match.group(0)))
            if literal and schema_names and not _TOKEN_DECL.search(code):
                for match in _STRING.finditer(code):
                    name = match.group(1)
                    if name in schema_names and \
                            (rel, name) not in SCHEMA_LITERAL_KNOWN:
                        hits.append((rel, number, "schema-literal",
                                     f'"{name}"'))
    return hits


def _self_test():
    cases = {
        "libs/rigExecGraph/bad.h": ('#include "pxr/base/gf/vec3f.h"\n',
                                    "usd-free-include"),
        "libs/rigExecGraph/ok.h": ('// #include "pxr/base/gf/vec3f.h"\n', None),
        "libs/rigExecScene/ok.h": ('#include "pxr/usd/usd/stage.h"\n', None),
        "libs/rigExecMath/poseKernel.h": ('#include "rigExecGraph/opGraph.h"\n',
                                          "kernel-include"),
        "libs/rigExecEvalCore/kinds.cpp": ("int x;\n", None),
        "libs/rigExecEvalCore/extra.cpp": ("int y;\n", "evalcore-source"),
        "libs/rigExec/scan.cpp": ('auto s = Child("Solvers");\n', "scope-name"),
        "libs/rigExec/comment.cpp": ('// "Solvers" is a convention\n', None),
        "libs/rigExecAuthoring/make.cpp": ('Define("Movers");\n', None),
        # Spelled in pieces so this file does not trip its own scan.
        "tools/leak.py": ('ROOT = "/ho' 'me/alice/usd-install"\n', "local-path"),
        "bin/win.bat": ("set USD=C:\\" "Users\\alice\\usd\n", "local-path"),
        "README.md": ("See `/home/user/usdRig` for an example.\n", None),
        "build/CMakeCache.txt": ("x\n", "tracked-artifact"),
        "docs/site/index.html": ("x\n", "tracked-artifact"),
        "docs/images/site/hero.png": ("x\n", None),
        "libs/rigExecImaging/write.cpp": ("stage->SetEditTarget(layer);\n",
                                          "stage-write"),
        "libs/rigExecScene/session.cpp": ("auto l = s->GetSessionLayer();\n",
                                          "stage-write"),
        "libs/rigExecAuthoring/write.cpp": ("p.CreateAttribute(n, t);\n", None),
        "libs/rigExec/internal/inputReplay.cpp": ("s->SetEditTarget(l);\n",
                                                  None),
        SCHEMA_NAMES: ('inline constexpr const char *const control = '
                       '"RigExecControl";\n', None),
        "libs/rigExecScene/literal.cpp": ('const TfToken t("RigExecControl");\n',
                                          "schema-literal"),
        "libs/rigExecScene/tokens.cpp": (
            'TF_DEFINE_PRIVATE_TOKENS(_t, ((control, "RigExecControl")));\n',
            None),
        "tools/literal.py": ('KIND = "RigExecControl"\n', None),
        "docs/broken.md": ("See [the guide](missing.md).\n", "md-link"),
        "docs/fine.md": ("[a](broken.md#top) [w](https://example.com) "
                         "[d](images/site)\n```\n[f](nope.md)\n```\n", None),
        "AGENTS.md": ("[good](skills/good/SKILL.md) "
                      "[gone](skills/gone/SKILL.md)\n", "skill-index"),
        "skills/good/SKILL.md": ("---\nname: good\ndescription: Use when.\n"
                                 "---\n# Good\n", None),
        "skills/bad/SKILL.md": ("# No front matter\n", "skill-index"),
        EXAMPLE_FIXTURES: ('set(X\n    "components/a.usda|1|-|-|-|-|YES|-|inputs"\n)\n',
                           None),
        "examples/components/a.usda": ("#usda 1.0\n", None),
        "examples/components/b.usda": ("#usda 1.0\n", "example-fixture"),
        "examples/components/b/b.usda": ("#usda 1.0\n", None),
        "examples/arcTestAsset.usda": ("#usda 1.0\n", None),
    }
    with tempfile.TemporaryDirectory() as tmp:
        root = pathlib.Path(tmp)
        for rel, (body, _) in cases.items():
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            (root / rel).write_text(body, encoding="utf-8")
        found = {}
        for rel, _number, kind, _text in scan(root):
            found.setdefault(rel, set()).add(kind)
    failures = []
    for rel, (_, expected) in cases.items():
        got = found.get(rel, set())
        if expected is None and got:
            failures.append(f"{rel}: expected no hit, got {sorted(got)}")
        elif expected is not None and expected not in got:
            failures.append(f"{rel}: expected {expected}, got {sorted(got)}")
    for failure in failures:
        print(failure)
    print("self-test " + ("failed" if failures else f"ok: {len(cases)} cases"))
    return 1 if failures else 0


HINTS = {
    "usd-free-include": "this library links no OpenUSD library; convert at the "
                        "call through rigExec/api/gf*.h, or move the code to a "
                        "stage-side library",
    "kernel-include": "the USD-free runtime compiles rigExecMath *Kernel.h "
                      "files; keep them free of rigExecGraph headers",
    "evalcore-source": "keep rigExecEvalCore header-only so the installed "
                       "source manifests stay byte-stable",
    "scope-name": "discover prims through schemas and wiring, never through an "
                  "authoring scope's name",
    "tracked-artifact": "keep build trees, generated sites and assistant state "
                        "out of the index",
    "local-path": "spell paths relative to the checkout or through USD/PY",
    "stage-write": "compile, evaluation, caching, playback and imaging author "
                   "nothing; resolve a derived value at compile into a declared "
                   "input, and publish display-only results to Hydra",
    "schema-literal": "use the constant spelled in "
                      "libs/rigExecSchema/schemaNames.h (schemaTokens.h for a "
                      "TfToken), adding it there and in schema.usda if new",
    "md-link": "link a tracked file with a path relative to the Markdown file",
    "skill-index": "give skills/<name>/SKILL.md `name: <name>` and "
                   "`description:` front matter, and link it from AGENTS.md",
    "example-fixture": "add a row to tests/exampleFixtures.cmake; the suites "
                       "it feeds need an OpenUSD build to check it",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--root", type=pathlib.Path,
                        default=pathlib.Path(__file__).resolve().parents[1])
    parser.add_argument("--self-test", action="store_true",
                        help="check the rules against synthetic sources")
    args = parser.parse_args()
    if args.self_test:
        return _self_test()
    hits = scan(args.root.resolve())
    for rel, number, kind, text in hits:
        print(f"{rel}:{number}: {kind}: {text}")
    if hits:
        print(f"\n{len(hits)} rule break(s). How to fix:")
        for kind in sorted({kind for _, _, kind, _ in hits}):
            print(f"  {kind}: {HINTS[kind]}")
        return 1
    print("ok: agent rules hold")
    return 0


if __name__ == "__main__":
    sys.exit(main())
