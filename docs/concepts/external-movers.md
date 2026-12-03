---
title: External mover plugins
summary: Build and register point movers from a separate repository as op plugins for native, frozen and .rigexec evaluation.
order: 50
---

Movers can live in a separate repository. A plugin mover is an op library
that ships as an OpenUSD plugin: a USD adapter binds the mover and declares
its inputs, an op computes its points, and a binder turns the mover's declared
inputs into the op's inputs. The native evaluator, the frozen evaluator and
`.rigexec` playback all run the mover on its op as a member of its point
chain's op chain; no core code names the mover or the op, and no change to
RigExec's built-in mover list is required.

Use the same compiler, architecture, build configuration, OpenUSD
installation and RigExec SDK as the host. A mover whose type no op plugin
binds is refused at compile with "no op plugin binds this mover".

## Build a mover repository

Declare the plugin with `rigexec_add_op_plugin` from
[rigExecOpPlugin.cmake](../../cmake/rigExecOpPlugin.cmake), available inside
the usdRig build and from `find_package(rigExec)`. In the external
repository, create a `CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.26)
project(MyMovers LANGUAGES CXX)

if(NOT TARGET rigExec::rigExec)
    find_package(rigExec CONFIG REQUIRED)
endif()

rigexec_add_op_plugin(myMoverOps BINDERS
    SOURCES myOps.cpp kernel.cpp
    SCHEMA schema.usda
    SCHEMA_TYPE MyMover
    USD_ADAPTER mover.cpp
    FACTORY MakeMyMoverUsdAdapter)
```

`SOURCES` hold the op library and its binders, `USD_ADAPTER` the adapter
source, and `FACTORY` names the function that adapter defines in namespace
`rigExec`: `RigExecMoverHandler MakeMyMoverUsdAdapter(std::string_view
schemaType)`. `USD_ADAPTER` and `FACTORY` go together and need `SCHEMA` and
`BINDERS`. A generated source registers the mover when the plugin library
loads, calling `RigExecRegisterMoverHandler(MakeMyMoverUsdAdapter(
myMoverOpsSchema::Type))`; the adapter does not call
`RIGEXEC_REGISTER_MOVER` for that same type.

`SCHEMA` with `SCHEMA_TYPE` adds the codeless schema the mover is authored
with. The build runs `generateMoverSchema.py` with the Python interpreter
selected by `Python3_EXECUTABLE`. It reads `schema.usda` and generates
`myMoverOpsSchema.h`, named after the plugin target: the schema type,
attribute names/types/variability, and typed default constants. A property's
`:` becomes `_`, so `inputs:gain` becomes `myMoverOpsSchema::inputs_gain`.
Keep schema names, types and defaults authoritative in the schema and consume
these constants in the adapter. Scalars, tokens, numeric vectors, matrices,
and their supported arrays are emitted as USD-free constants; unsupported
defaults fail generation. Schema plugins must set `skipCodeGeneration =
true`; the generator runs `usdGenSchema` when the OpenUSD install has Python
bindings and packages the codeless resources beside the plugin. Against a
Python-less install it reads the schema text directly instead: one concrete
class inheriting `</Typed>`, emitting identical headers and
documentation-free resources. Anything outside that shape fails naming the
construct, so a richer schema still needs a Python-enabled OpenUSD.

`LIBRARIES` adds link dependencies, `TYPE_LIBRARIES` lists type library
entries the plugin also defines, `BINDS` lists further schema types its
binders bind, and `NO_INSTALL` makes a build-only plugin. `PLUGIN_ROOT path`
places build metadata under a separate discovery root, for example
`${CMAKE_BINARY_DIR}/test-op-plugins` for a test fixture; relative paths
resolve from the current binary directory. The default root is
`${CMAKE_BINARY_DIR}/usd/rigExecOpPlugins`. The target property
`RIGEXEC_PLUGIN_RESOURCE_DIR` contains its generated resources path,
including a CMake configuration generator expression.

To include that repository in the main usdRig build, set its location before
invoking the build helper. For example, in PowerShell:

```powershell
$env:RIGEXEC_MOVER_PLUGIN_DIRS = 'D:/src/mover-plugins'
bin/build_rigexec.bat
```

Or in a POSIX shell:

```sh
RIGEXEC_MOVER_PLUGIN_DIRS=/path/to/mover-plugins bin/build_rigexec.sh
```

For manual CMake configuration, pass
`-DRIGEXEC_MOVER_PLUGIN_DIRS=/path/to/mover-plugins` with the normal build
arguments. Multiple repositories use a quoted semicolon-separated list. Each
directory must contain a `CMakeLists.txt` that defines its plugin targets.
The build and launch helpers include `build/usd/rigExecOpPlugins` in
`PXR_PLUGINPATH_NAME`, so these plugins are discovered when launching usdview.

The same repository can build independently against an installed SDK:

```sh
cmake -S /path/to/mover-plugins -B mover-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_PREFIX_PATH=/path/to/rigexec-install;/path/to/usd-install"
cmake --build mover-build
cmake --install mover-build --prefix /path/to/mover-install
```

The [test module](../../tests/externalMovers/CMakeLists.txt) is the complete
example: `ExternalQuadraticMover`, its adapter
([mover.cpp](../../tests/externalMovers/mover.cpp)), its `Quadratic` op and
binder ([quadraticOps.cpp](../../tests/externalMovers/quadraticOps.cpp)) and
a USD-free kernel. [tests/opPlugins](../../tests/opPlugins/CMakeLists.txt) is
an op plugin whose mover handler is a built-in one.

## Implement the adapter

The adapter is a `RigExecMoverHandler` (`rigExec/api/moverRegistry.h`) of
the `External` revision op in the points domain. It binds the mover,
validates it and declares its inputs; it computes nothing. Condensed from the
test module:

```cpp
#include "rigExec/api/moverRegistry.h"
#include "rigExecScene/sceneDescriptors.h"
#include "testQuadraticOpsSchema.h"

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

namespace {

// Interned once: building a token from text locks the token registry.
const TfToken kGain("inputs:gain");

void
DeclareInputs(const RigExecMoverBindContext &ctx,
              std::vector<RigExecRevisionLeafKey> *inputs)
{
    inputs->push_back({ctx.moverPrim.GetPath().AppendProperty(kGain),
                       RigExecRevisionLeafType::Float,
                       RigExecRevisionLeafTime::AtTime,
                       RigExecRevisionLeafFlavour::Resolved,
                       VtValue(testQuadraticOpsSchema::inputs_gain)});
}

bool
CompileScene(const RigExecSceneDescriptors &, const SdfPath &mover,
             const SdfPath &, RigExecRevisionBinding *binding,
             std::string *)
{
    if (!binding)
        return false;
    binding->externalInputs = {
        {mover.AppendProperty(kGain), RigExecRevisionLeafType::Float,
         RigExecRevisionLeafTime::AtTime, RigExecRevisionLeafFlavour::Resolved,
         VtValue(testQuadraticOpsSchema::inputs_gain)}};
    return true;
}

} // namespace

namespace rigExec {
RigExecMoverHandler
RigExecQuadraticUsdAdapter(std::string_view schemaType)
{
    RigExecMoverHandler handler(
        schemaType, &RigExecFixedMoverOp<RigExecRevisionOp::External>,
        RigExecMoverDomain::Points);
    handler.singleTarget = true;
    handler.declareExternalInputs = &DeclareInputs;
    handler.compileScene = &CompileScene;
    return handler;
}
} // namespace rigExec
```

`declareExternalInputs` runs only at compilation and declares ordered typed
`RigExecRevisionLeafKey` records: canonical property path, type, time policy,
read flavour and missing-value fallback. Declaration order is the order the
binder's `Input` feeds index. Declared scalar inputs receive normal evaluator
overrides; array inputs follow the public and private array admission policy.
`compileScene` is required: it receives owned composed
`RigExecSceneDescriptors`, fills the same immutable binding facts and ordered
`externalInputs`, and retains no source access. Plugins declare auxiliary
source-only schema types in `sceneDataSchemas`; those records remain data
rather than extra operations.

The optional fields: `bind` adds binding facts such as a read phase on a
relationship target (the test module's `rigExec:reference`), `validate` adds
compile checks after the generic target rules, and `oracle` supplies the
independent scalar reference used by parity checks (set `hasScalarOracle =
false` when there is none). Oracle handlers receive `phasedPoints` and
`phasedMatrix` lookups with the exact provider path, authored phase and
reader identity; a `preceding` read of the oracle's own target uses
`entering`, and the first revision falls back to base. `windowFrames` and
`windowFramesScene` declare how many earlier frames a windowed mover reads;
the built-in cloth mover uses them (see
[secondary motion and cloth](secondary-motion.md)).

Every attribute a binding lists in `externalStructure` is watched: its type,
sample count and connections are digested. A uniform one recompiles when its
Default value changes. A varying one is a per-frame input (a weight array, a
UV primvar): a value edit stays neutral, and only a sample or spline change
recompiles. `externalCompileSources` lists the attributes whose Default value
is resolved into `externalCompileData` (a setup transform composed from xform
operations, say); editing one recompiles even when it is varying. Both
compilers must produce these facts identically. Build paths only for
attributes the compile actually read.

Registration keeps a copy of the handler and its type name and rejects
duplicate names. Keep every plugin library loaded for the lifetime of its
evaluators.

## Author a plugin mover

Use the schema type and apply `RigExecMoverAPI`:

```usda
#usda 1.0
def Xform "Asset"
{
    def RigExecRoot "Rig"
    {
        def ExternalQuadraticMover "Bend" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Asset/Geom.points>
            float inputs:defaultWeight = 1
            float inputs:gain = 0.5
        }
    }
    def Mesh "Geom"
    {
        point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
        int[] faceVertexCounts = [3]
        int[] faceVertexIndices = [0, 1, 2]
        uniform token subdivisionScheme = "none"
    }
}
```

The generic validator checks the native `UsdGeomPointBased` `point3f[]` target
and the handler's single-target rule before the custom validator runs. Mover
ordering and envelopes follow the same rules as built-in geometry movers.

A plugin schema can give its types a node-editor icon. Declare it on the class
and ship the image in the schema plugin's resources; the usdNoodles editor shows
it on every prim of that type, or of a type derived from it, that authors no
`ui:nodegraph:node:icon`. An authored icon still wins.

```usda
class MyMover "MyMover" (
    inherits = </Typed>
    customData = {
        dictionary extraPlugInfo = {
            string nodeGraphIcon = "icons/my_mover.png"
        }
    }
)
{
}
```

`usdGenSchema` copies `extraPlugInfo` into the type's `plugInfo.json` entry, and
`nodeGraphIcon` is a path relative to that plugin's resources directory. The
RigExec schema declares its own node types' icons the same way.

The node graph reads three more keys from the same entry, and none of them
names a particular schema. `bool nodeGraphNode = 1` makes the type's prims
graph nodes wherever they sit on the stage, not only as root children, and
brings the prims their relationships target into the graph with them.
`bool nodeGraphGroup = 1` makes selecting a prim of the type select its node
children and their targets. `bool nodeGraphCreatable = 0` keeps the type out
of the graph's create menu. A subtype inherits its base's keys. The RigExec
touch region types use all three.

## Build an op plugin

The sources define the op library's entry with
`RIGEXEC_OP_LIBRARY_ENTRY(myMoverOps)` (see `rigExec/api/registry.h`), and
with `BINDERS` a binder table with
`RIGEXEC_EXTERNAL_OP_BINDERS_ENTRY(myMoverOps)`
(`rigExecScene/externalOps.h`, binder ABI 2): one `RigExecExternalOpBinder`
per schema type, whose `build(context, builder, plan, error)` adds the op's
node at Build from compile facts (`RigExecExternalOpContext`: the revision
binding, its declared inputs' keys and, per declared input, its Build-time
value where nothing can move it) and lists, per op input, what feeds it
(`RigExecExternalOpFeed`): the points entering the revision, the target's
base points, declared input `k` (read each frame as the port's standard type
reads it; a type that does not match fails the compile; a points array the
mover reads through a phase is the phase's points), the transform provider,
or influence `k`. A feed with a `count` makes one array of several: scalars
listed, arrays joined end to end, or influences listed as matrices. A setting
that shapes the op's payload (a form, an order, a method token, an element
size) is pinned with `RigExecExternalOpPin`: an authored edit to it rebuilds,
and an animated, connected or overridden one fails the compile. The built-in
Patch, SurfaceBinding, LayeredSkin and Cloth movers bind the same way through
built-in binders. The test module's binder:

```cpp
bool
Build(const rigExec::RigExecExternalOpContext &context,
      rigExec::RigExecRigDescBuilder &builder,
      rigExec::RigExecExternalOpPlan &plan, std::string *)
{
    using Source = rigExec::RigExecExternalOpSource;
    plan.node = builder.AddOp(Quadratic());
    plan.out = &QuadraticOut();
    plan.feeds = {{&QuadraticPoints(), Source::Points, 0},
                  {&QuadraticGain(), Source::Input, 0},
                  {&QuadraticBase(), Source::BasePoints, 0}};
    if (context.binding.externalInputs.size() == 2)
        plan.feeds.push_back({&QuadraticReference(), Source::Input, 1});
    return true;
}

const rigExec::RigExecExternalOpBinder kBinders[] = {
    {sizeof(rigExec::RigExecExternalOpBinder), "ExternalQuadraticMover",
     &Quadratic, &Build},
};
```

The mapping is static graph data: the `.rigexec` holds it as lookups, and
the runtime resolves it with no plugin code, so a posed playback moves a
declared input through `SetInput`. The op computes the full-strength points
as one whole range member: declare it ranged (`kRigExecOpRanged`) with a
`range.plan` that answers `Whole` and the points input
`kRigExecPortNeighbourhood`. The engine keeps `inputs:enabled`,
`inputs:defaultWeight` and the weight object's envelope: a `MoverBlend`
member after the op blends its result in and fails the frame on a point that
is not finite. Keep the arithmetic in a kernel free of stage access;
`tests/testRigExecOpPluginScene.cpp` holds the test module's op to its
oracle.

An op checks a node before it runs, then runs it. `validate`
(`RigExecOpDesc::validate` in `rigExec/api/registry.h`) sees the node's
settings and, per port, what is known before a frame (`RigExecOpCheck`): at
compile, which optional inputs are fed; before the first evaluation, and
again whenever an input changes size or a `kRigExecPortChecked` input
changes value, the element counts and the values the host writes. Refuse
there everything that settings, feeds, counts and host values can show: it
fails the compile or that evaluation with the node, the op and the reason,
and the node never runs on inputs it refused. A ranged op's `range.plan`
picks ranges or one whole run from its settings alone, once at compile.
`run` (or `runBatch`, or a ranged op's `prepare` and `run`) has no
refusal of its own. What only the frame shows, such as a value that is not
finite or a solve that fails, makes it return false with the reason, and
that stops the whole evaluation: `Evaluate` returns the error, and every
output the frame wrote reports no valid value until an evaluation succeeds.
An op never passes its input through in place of a result it could not
compute, and never publishes a status or validity output in place of an
error. The fixture's `Quadratic` op validates the gain the host writes; its
`prepare` fails on missing base points or an empty reference, and its run on
a negative gain.

A standalone host opens such a `.rigexec` with the op libraries passed at
`Open`: `RigExecRuntimeReader::Open(bytes, size, opLibraries, error)`, where
`opLibraries` is a `RigExecRegistryInit`. The runtime runs the plugin's op
nodes through that registry; nothing else is installed for the mover.

The generated `plugInfo.json` marks the library with

```json
"Info": {"RigExecOpLibrary": {"abiVersion": <registry ABI>,
    "entry": "testQuadraticOps_RigExecOpLibrary",
    "binders": "testQuadraticOps_RigExecExternalOpBinders",
    "schemaTypes": ["ExternalQuadraticMover"]}}
```

where `abiVersion` is the `kRigExecRegistryAbiVersion` of the
`rigExec/api/registry.h` the plugin was compiled against. Add
`build/usd/rigExecOpPlugins` (or the installed `lib/usd/rigExecOpPlugins`)
to `PXR_PLUGINPATH_NAME`. `rigExecScene` discovers the plugins at the first
call that needs the op core, before the registry initializes, and
takes their libraries into that one initialization
(`RigExecEnsureSceneOpRegistry` in `rigExecScene/opPlugins.h`). A plugin
built for another registry or binder ABI, a library that does not load, a
missing entry symbol, a library the registry refuses, a schema type that
already has a binder, or a registry initialized before discovery is reported
by plugin name (`RigExecSceneOpPluginErrors`, with the plugins discovery
considered) and is never skipped silently. It fails only the movers of its
`schemaTypes` or binder table's types (`RigExecSceneOpSchemaJoined`); other
movers run on the registry without it.
A host without OpenUSD passes its op libraries to
`RigExecRegistry::Initialize` itself.


## Report the schema an op registration implies

An op may describe the schema class it is authored with:
`RigExecOpDesc::schema` (`RigExecSchemaInfo`: class name, documentation,
base class, mode, and the customData usdGenSchema reads: `customClassName`
and `extraPlugInfo` entries) and, per port and payload field, `authoring`
(`RigExecPropertyInfo`: the property name with its namespace, documentation,
fallback value, the tokens an integer is authored as, how it binds, its USD
role, `uniform`, and the USD type when it is not the registered type's).
Payload fields that name one property make up its value in field order, and
ports that name one property must describe it alike. A port or field may
instead list `components`: one property per column of its value, such as
`inputs:scaleX`, `inputs:scaleY` and `inputs:scaleZ` for a `Vec3f` port,
or one token per value of a `Fixed` field. A `Fixed` field with a
`tupleWidth` equal to its count is authored as one tuple property of
`authoredType` (`int3` for three `Int` values). A port or field
without `authoring` is fed by the compiler. The registry refuses `authoring`
on an op without schema info or on an `Internal` op, customData on an
`Internal` op, a `ConnectionList` binding on anything but a list input
port, components that are not as many as the scalars of the value, and a
tuple width on anything but a `Fixed` field of that count. A list payload
field is authored as an array, and its fallback is a value of the registered
array type of its element. The mode says where the class
comes from: `Generated` from this metadata, `HandAuthored` in
[schema.usda](../../libs/rigExecSchema/schema.usda), or `Internal` for an op
the compiler builds with no class of its own. The metadata never changes how a
program runs, and the registry fingerprint ignores it: a `.rigexec` baked with
libraries that differ only in it still opens.

`rigExecGenSchema` (`tools/rigExecGenSchema.cpp`) links the op core and the
built-in type and op libraries only, so it uses no OpenUSD library. It reads
the registry, takes an optional output path and writes one usda-like block per
op, sorted by namespace and name, named by the op's schema class when it
declares one: a line per authored property with its type, fallback and the
ports or fields it comes from, then an attribute line per other input and
output port with the USD type its value type maps to, flags (`optional`,
`list`, `pointwise`, `neighbourhood`, `checked`, output bounds) as a
trailing comment, and each other payload field as a `uniform` attribute.
`--json` writes the schema info and authored properties of every op instead.

`tools/schema_report.py` (standard library only) compares that text with
schema.usda and prints, per op, the class it declares or most plausibly
corresponds to, the properties each side lacks and the type disagreements, then
a summary table and the classes and ops without a counterpart:

```bash
python tools/schema_report.py --tool build/rigExecGenSchema \
    --schema libs/rigExecSchema/schema.usda [--out report.txt]
```

The report changes nothing that ships. `testRigExecSchemaReport` passes
whenever both programs run and a report is produced, whatever it shows.

With `--diff`, the script checks every `Generated` op against its class in
schema.usda, property by property: presence on either side, type, `uniform`,
fallback, allowed tokens and documentation, and the class's base,
documentation and customData. A `HandAuthored` op is checked only for the properties it
declares, and may leave their documentation to the schema; `Internal` ops
are skipped, and an op without schema info is itself a difference. Ops that
declare one class must describe it alike, since the class is written once:
the same mode, for `Generated` the same class documentation, base and
properties, and for every property two of them declare the same type,
binding, fallback, tokens and documentation. It prints each difference and
exits non-zero on any; `testRigExecSchemaDiff` runs it, and
`testRigExecSchemaDiffSelfTest` runs `--self-test`, the comparison over
synthetic ops.

`rigExecGenSchema --usda` writes the `Generated` classes, one per class
and sorted by name, to
[generatedOps.usda](../../libs/rigExecSchema/generatedOps.usda), which is
checked in and which schema.usda sublayers. Each generated class carries the
customData usdGenSchema needs (`className`, `extraPlugInfo`) from its schema
info. `tools/compose_schema.py` appends the generated classes to schema.usda's,
because usdGenSchema generates only the classes of the layer it reads, and
`bin/gen_schema.sh` / `bin\gen_schema.bat` run it before usdGenSchema. After an op's authoring metadata changes, build
`rigExecRegenerateOpsSchema`, run the schema generation and review both
diffs. `testRigExecSchemaDrift` (`schema_report.py --drift`) fails when
generatedOps.usda is not what the registry writes, or when schema.usda also
defines a generated class or keeps an `over` of one.

## Discovery and supported evaluation

For an independent build, add `mover-build/usd/rigExecOpPlugins` to
`PXR_PLUGINPATH_NAME`. For an installed plugin, add
`/path/to/mover-install/lib/usd/rigExecOpPlugins`. Include the plugin and
dependency library directories in the host's library search path, including
`/path/to/mover-install/lib` in Windows `PATH`. Path lists use semicolons on
Windows and colons on Linux/macOS. Keep the host's existing schema and imaging
plugin paths as well. A mover-handler lookup that misses
(`RigExecFindMoverHandler`) runs op plugin discovery once, which loads the
plugin libraries and so registers their adapters.

A plugin's tests can export and replay its rigs by linking
`rigExec::rigExecBake` and `rigExec::rigExecRuntime`, which are available
both inside the usdRig build and from an installed SDK.

When integrating a mover, check the independent reference and exact golden
results, animated and connected inputs, override updates, envelope weights,
disabled behavior, and failure. Check that playback matches the native
evaluator on every played frame and when posed through `SetInput`, and that
an unavailable library or incompatible plugin produces a diagnostic instead
of a successful deformation.
