// A vertex group forwards points its mover does not weight without
// recomputing the ones it does. A range chain's group is one content
// version, so a mover downstream of a moved group republishes it even when
// every moved point lies outside its support; a sparse Matrix group step
// then takes its supported points from the group's walk memo
// (pointBlocks.h), which records them once the mover's transform has held
// for a run. Checked on a small gated chain through the native
// program, a frame-cache worker and the binary runtime, and on the biped,
// where an arm edit moves shoulder-corrective points that share index
// ranges with the face clusters.
#include "rigExec/api/bakedProgram.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/valueAddress.h"
#include "rigExecMath/pointBlocks.h"
#include "rigExecEvalCore/gate.h"
#include "rigExec/api/runState.h"
#include "rigExecStdTypes/stdTypes.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/setenv.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"

#include "rigExecFrozenParity.h"
#include "rigExecRuntimeDrive.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

#include "rigExecFileEdit.h"

namespace {

using Program = RigExecBakedProgramImpl;
using Chain = Program::GeomChain;
using Revision = Program::GeomRevision;
using Memo = RigExecSparseWalkMemo<rigExecStd::Vec3f>;

void
CheckCompiledGroupProof()
{
    const int bounds[] = {0, 4, 8};
    const char written[] = {1, 0};
    const float values[] = {1.0f};
    int index = 1;
    eval::GroupGateFacts facts;
    facts.enabled = true;
    facts.op = int(fb::RevisionOp::Matrix);
    facts.envelope.valid = true;
    facts.envelope.representation = eval::kWeightSparse;
    facts.envelope.rangePolicyEmpty = true;
    facts.envelope.indices = &index;
    facts.envelope.indexCount = 1;
    facts.envelope.values = values;
    facts.envelope.valueCount = 1;
    facts.hasWrittenProof = true;
    facts.groupBounds = bounds;
    facts.groupBoundCount = 3;
    facts.groupWritten = written;
    facts.groupWrittenCount = 2;
    facts.pointCount = 8;
    CHECK(eval::GroupGateHolds(facts));
    index = 5;
    CHECK(!eval::GroupGateHolds(facts));
}

bool
SameBits(const GfVec3f &a, const GfVec3f &b)
{
    return std::memcmp(&a, &b, sizeof(GfVec3f)) == 0;
}

/// The chain moving \p target, or -1.
int
FindChain(const Program &B, const SdfPath &target)
{
    for (size_t c = 0; c < B.chains.size(); ++c) {
        if (B.chains[c].target == target) {
            return int(c);
        }
    }
    return -1;
}

/// The chain index of the revision of the mover named \p name, or -1.
int
FindRevision(const Chain &chain, const std::string &name)
{
    for (size_t r = 0; r < chain.revisions.size(); ++r) {
        if (chain.revisions[r].moverPath.GetName() == name) {
            return int(r);
        }
    }
    return -1;
}

/// Whether \p revision is a Range Matrix revision over a sparse weight: the
/// one whose group steps walk their support through a memo.
bool
WalksSparse(const Program &B, const Revision &revision)
{
    return revision.op == RigExecRevisionOp::Matrix &&
           revision.role == RigExecBakedRevisionRole::Range &&
           revision.weightObject >= 0 &&
           size_t(revision.weightObject) < B.weightObjects.size() &&
           !B.weightObjects[size_t(revision.weightObject)].indices.empty();
}

/// The walk memo the MatrixDeform node standing in for revision \p id keeps
/// for group \p g (its range scratch); null when there is none.
const Memo *
WalkOf(const Program &B, int id, size_t g)
{
    if (!B.opProgram || !B.opState || !B.opState->run)
        return nullptr;
    const std::vector<int> &chains = B.opProgram->chainRevision;
    for (size_t c = 0; c < chains.size(); ++c) {
        RigExecChainDesc desc;
        if (chains[c] != id ||
            !RigExecProgramChainAt(*B.opProgram->layout.program, c, &desc) ||
            desc.members.empty())
            continue;
        return static_cast<const Memo *>(
            B.opState->run->GetRangeScratch(desc.members[0], uint32_t(g)));
    }
    return nullptr;
}

/// The chain index of the last revision before \p r that writes group \p g,
/// or -1 when the group enters \p r from the chain base.
int
EnteringWriter(const Chain &chain, size_t r, size_t g)
{
    for (size_t q = r; q > 0; --q) {
        const Revision &before = chain.revisions[q - 1];
        if (g < before.groupWritten.size() && before.groupWritten[g]) {
            return int(q - 1);
        }
    }
    return -1;
}

/// What a chain published, copied: every group of every revision and of the
/// base, and each group's walk memo: the walk inputs it last saw and whether
/// it held recorded entries.
struct Snapshot {
    std::vector<std::vector<std::vector<GfVec3f>>> groups;
    std::vector<std::vector<char>> recorded;
    std::vector<std::vector<std::vector<unsigned char>>> params;
    std::vector<std::vector<GfVec3f>> base;

    static std::vector<GfVec3f> Copy(const RigExecPointsRef<GfVec3f> &ref)
    {
        return ref.data ? std::vector<GfVec3f>(ref.data, ref.data + ref.count)
                        : std::vector<GfVec3f>();
    }
    Snapshot(const Program &B, int c)
    {
        const Chain &chain = B.chains[size_t(c)];
        for (const auto &state : chain.baseGroups) {
            base.push_back(Copy(state.published));
        }
        for (size_t r = 0; r < chain.revisions.size(); ++r) {
            const Revision &revision = chain.revisions[r];
            groups.emplace_back();
            recorded.emplace_back();
            params.emplace_back();
            for (size_t g = 0; g < revision.groups.size(); ++g) {
                groups.back().push_back(Copy(revision.groups[g].published));
                const Memo *walk =
                    WalkOf(B, B.chainRevisionBegin[size_t(c)] + int(r), g);
                recorded.back().push_back(walk && !walk->indices.empty());
                params.back().push_back(walk ? walk->params
                                             : std::vector<unsigned char>());
            }
        }
    }
    const std::vector<GfVec3f> &Entering(const Chain &chain, size_t r,
                                         size_t g) const
    {
        const int writer = EnteringWriter(chain, r, g);
        return writer < 0 ? base[g] : groups[size_t(writer)][g];
    }
};

/// The steps of identity \p kind the last run executed, as (revision id,
/// part): an op range chain's group step is its revision's chunk step.
std::set<std::pair<int, int>>
RanSteps(const Program &B, RigExecBakedStepKind kind)
{
    std::set<std::pair<int, int>> ran;
    for (size_t c = 0; c < B.opGraph.ops.size() && c < B.opExecution.ran.size();
         ++c) {
        if (!B.opExecution.ran[c]) {
            continue;
        }
        const RigExecBakedStepIdentity identity =
            RigExecBakedIdentityOf(B, B.steps[B.opGraph.ops[c].originalIndex]);
        if (identity.kind == kind) {
            ran.emplace(identity.object, identity.part);
        }
    }
    return ran;
}

/// Whether a step of revision \p id is among \p ran.
bool
RanFor(const std::set<std::pair<int, int>> &ran, int id)
{
    const auto found = ran.lower_bound({id, INT32_MIN});
    return found != ran.end() && found->first == id;
}

struct WalkTotals {
    size_t steps = 0, forwards = 0, computed = 0, reused = 0;
};

/// Every sparse Matrix group step of chain \p c that the last run executed,
/// against \p before (the chain as the run found it):
///  - it computed exactly the supported entries whose entering point moved a
///    bit and reused the rest; or all of them when its transform or blend
///    arm moved, or held but nothing was recorded yet;
///  - a walk whose transform and arm held left its entries recorded, and
///    one whose transform or arm moved left none;
///  - it published the entering point at every point outside its support,
///    and its previous result at every supported entry it reused.
/// \p only, when not empty, restricts the check to that mover and returns
/// its totals; a `forward` is a step that computed nothing.
WalkTotals
CheckWalks(const Program &B, int c, const Snapshot &before,
           const std::string &only, const char *what)
{
    WalkTotals totals;
    const Chain &chain = B.chains[size_t(c)];
    const int first = B.chainRevisionBegin[size_t(c)];
    const std::set<std::pair<int, int>> ran =
        RanSteps(B, RigExecBakedStepKind::RevisionChunk);
    for (size_t r = 0; r < chain.revisions.size(); ++r) {
        const Revision &revision = chain.revisions[r];
        if (!WalksSparse(B, revision) ||
            (!only.empty() && revision.moverPath.GetName() != only)) {
            continue;
        }
        const std::vector<int> &indices =
            B.weightObjects[size_t(revision.weightObject)].indices;
        for (size_t g = 0; g < revision.groups.size(); ++g) {
            if (!ran.count({first + int(r), int(g)})) {
                continue;
            }
            const auto &state = revision.groups[g];
            const Memo *walk = WalkOf(B, first + int(r), g);
            CHECK(walk);
            if (!walk) {
                continue;
            }
            const bool paramsMoved = before.params[r][g] != walk->params;
            const int begin = chain.groupBounds[g];
            const int end = chain.groupBounds[g + 1];
            const int writer = EnteringWriter(chain, r, g);
            const RigExecPointsRef<GfVec3f> &entering =
                writer < 0
                    ? chain.baseGroups[g].published
                    : chain.revisions[size_t(writer)].groups[g].published;
            const std::vector<GfVec3f> &enteringBefore =
                before.Entering(chain, r, g);
            const std::vector<GfVec3f> &ownBefore = before.groups[r][g];
            // An op chain member before the chain's last keeps its groups
            // inside the chain and publishes none.
            if (state.published.count == 0 && ownBefore.empty())
                continue;
            bool sized = entering.count == size_t(end - begin) &&
                         state.published.count == entering.count &&
                         enteringBefore.size() == entering.count;
            CHECK(sized);
            if (!sized) {
                continue;
            }
            if (walk->computed == 0 && walk->reused == 0) {
                // An identity transform: passed through whole, no walk.
                CHECK(state.ownPublished < 0);
                continue;
            }
            size_t entries = 0, moved = 0, wrongForward = 0, wrongReuse = 0;
            std::vector<char> supported(size_t(end - begin), 0);
            for (const int index : indices) {
                if (index < begin || index >= end) {
                    continue;
                }
                const size_t k = size_t(index - begin);
                supported[k] = 1;
                ++entries;
                const bool same = SameBits(enteringBefore[k], entering.data[k]);
                moved += same ? 0 : 1;
                if (same && !paramsMoved &&
                    ownBefore.size() == entering.count &&
                    !SameBits(ownBefore[k], state.published.data[k])) {
                    ++wrongReuse;
                }
            }
            for (size_t k = 0; k < supported.size(); ++k) {
                if (!supported[k] &&
                    !SameBits(entering.data[k], state.published.data[k])) {
                    ++wrongForward;
                }
            }
            const bool reusing = !paramsMoved && before.recorded[r][g];
            const size_t expected = reusing ? moved : entries;
            const bool ok = walk->computed == expected &&
                            walk->computed + walk->reused == entries &&
                            walk->indices.empty() == paramsMoved &&
                            wrongForward == 0 && wrongReuse == 0;
            if (!ok) {
                std::printf("  %s: %s group %zu computed %u and reused %u of "
                            "%zu entries, expected %zu computed; %zu point(s) "
                            "not forwarded, %zu reused result(s) moved\n",
                            what, revision.moverPath.GetText(), g,
                            walk->computed, walk->reused, entries, expected,
                            wrongForward, wrongReuse);
            }
            CHECK(ok);
            ++totals.steps;
            totals.forwards += walk->computed == 0 ? 1 : 0;
            totals.computed += walk->computed;
            totals.reused += walk->reused;
        }
    }
    return totals;
}

/// Every group of the final version of chain \p c in \p a and \p b holds the
/// same bits.
bool
SameResult(const Program &a, const Program &b, int c)
{
    const Chain &left = a.chains[size_t(c)];
    const Chain &right = b.chains[size_t(c)];
    if (left.revisions.size() != right.revisions.size() ||
        left.groupBounds != right.groupBounds) {
        return false;
    }
    const size_t groups =
        left.groupBounds.empty() ? 0 : left.groupBounds.size() - 1;
    const size_t last = left.revisions.size();
    for (size_t g = 0; g < groups; ++g) {
        const int lw = EnteringWriter(left, last, g);
        const int rw = EnteringWriter(right, last, g);
        const auto &l = lw < 0 ? left.baseGroups[g].published
                               : left.revisions[size_t(lw)].groups[g].published;
        const auto &r = rw < 0
                            ? right.baseGroups[g].published
                            : right.revisions[size_t(rw)].groups[g].published;
        if (!RigExecPointsBitsEqual(l.data, l.count, r.data, r.count)) {
            return false;
        }
    }
    return true;
}

RigExecValueOverride
Override(const char *prim, const char *attribute, const VtValue &value)
{
    return RigExecValueOverride{SdfPath(prim), TfToken(), TfToken(attribute),
                                value};
}

// --- A gated chain ---------------------------------------------------------

constexpr size_t kPoints = 10000;
const char *const kRig = "/Asset/Rig";
const char *const kRaise = "/Asset/Rig/BlendInputs/Raise";
const char *const kLift = "/Asset/Rig/BlendInputs/Lift";
const char *const kMoving = "/Asset/Rig/Moving";

/// The gated mover's support: every tenth point of [500, 2500), so three of
/// the chain's ten groups hold supported points beside unsupported ones.
bool
Supported(size_t i)
{
    return i >= 500 && i < 2500 && i % 10 == 3;
}

/// One 10000-point target under a blend shape and then a gated radial
/// Matrix mover. `Raise` moves points outside the mover's support in the
/// groups it writes; `Lift` moves ten supported points of one group;
/// `Moving` is the mover's transform. \p raise, \p lift and \p moving are
/// the authored values.
UsdStageRefPtr
MakeGatedStage(float raise, float lift, double moving, size_t count = kPoints)
{
    const UsdStageRefPtr stage = UsdStage::CreateInMemory();
    stage->DefinePrim(SdfPath("/Asset"), TfToken("Scope"));
    stage->DefinePrim(SdfPath(kRig), TfToken("RigExecRoot"));
    const UsdPrim control =
        stage->DefinePrim(SdfPath(kMoving), TfToken("RigExecControl"));
    control.CreateAttribute(TfToken("avars:tx"), SdfValueTypeNames->Double)
        .Set(moving);
    const SdfPath target("/Asset/Shape.points");
    VtVec3fArray base(count), raised(count), lifted(count);
    VtIntArray support;
    VtFloatArray weights;
    for (size_t i = 0; i < count; ++i) {
        base[i] = GfVec3f(float(i % 100), float(i / 100), 0.0f);
        raised[i] = base[i];
        lifted[i] = base[i];
        if (i < 4000 && i % 10 == 7) {
            raised[i][2] += 1.0f;
        }
        if (i >= 1000 && i < 1100 && Supported(i)) {
            lifted[i][1] += 2.0f;
        }
        if (count == 8 ? i == 1 : Supported(i)) {
            support.push_back(int(i));
            // A falloff of a few distinct values, some at the ends.
            weights.push_back(count == 8 ? 1.0f : float((i / 10) % 5) / 4.0f);
        }
    }
    const auto points = [&](const char *path, const VtVec3fArray &values) {
        stage->DefinePrim(SdfPath(path), TfToken("Points"))
            .CreateAttribute(TfToken("points"), SdfValueTypeNames->Point3fArray)
            .Set(values);
    };
    points("/Asset/Shape", base);
    points("/Asset/Raised", raised);
    points("/Asset/Lifted", lifted);
    const auto input = [&](const char *path, const char *shape, float value) {
        const UsdPrim prim =
            stage->DefinePrim(SdfPath(path), TfToken("RigExecBlendInput"));
        prim.CreateAttribute(TfToken("inputs:weight"), SdfValueTypeNames->Float)
            .Set(value);
        const UsdPrim sample =
            stage->DefinePrim(SdfPath(path).AppendChild(TfToken("Full")),
                              TfToken("RigExecBlendSample"));
        sample
            .CreateAttribute(TfToken("rigExec:activation"),
                             SdfValueTypeNames->Float)
            .Set(1.0f);
        sample.CreateRelationship(TfToken("rigExec:targetPoints"))
            .SetTargets({SdfPath(shape).AppendProperty(TfToken("points"))});
        prim.CreateRelationship(TfToken("rigExec:samples"))
            .SetTargets({sample.GetPath()});
    };
    input(kRaise, "/Asset/Raised", raise);
    input(kLift, "/Asset/Lifted", lift);
    const UsdPrim weight = stage->DefinePrim(
        SdfPath("/Asset/Rig/Weights/Sparse"), TfToken("RigExecStaticWeight"));
    weight.CreateRelationship(TfToken("rigExec:weightTarget"), false)
        .SetTargets({target});
    weight
        .CreateAttribute(TfToken("rigExec:representation"),
                         SdfValueTypeNames->Token, false)
        .Set(TfToken("sparse"));
    weight
        .CreateAttribute(TfToken("rigExec:indices"),
                         SdfValueTypeNames->IntArray, false)
        .Set(support);
    weight
        .CreateAttribute(TfToken("rigExec:values"),
                         SdfValueTypeNames->FloatArray, false)
        .Set(weights);
    weight
        .CreateAttribute(TfToken("rigExec:defaultWeight"),
                         SdfValueTypeNames->Float, false)
        .Set(0.0f);
    stage->DefinePrim(SdfPath("/Asset/Rig/Movers"), TfToken("Scope"));
    const auto mover = [&](const char *name, const char *type) {
        const UsdPrim prim = stage->DefinePrim(
            SdfPath(std::string("/Asset/Rig/Movers/") + name), TfToken(type));
        CHECK(prim.ApplyAPI(TfToken("RigExecMoverAPI")));
        prim.CreateRelationship(TfToken("rigExec:moves")).SetTargets({target});
        return prim;
    };
    // Movers run last sibling first: the blend, then the gated mover.
    const UsdPrim gated = mover("Gated", "RigExecMatrixMover");
    gated.CreateRelationship(TfToken("rigExec:transform"))
        .SetTargets({control.GetPath()});
    gated.CreateRelationship(TfToken("rigExec:weightObject"), false)
        .SetTargets({weight.GetPath()});
    gated
        .CreateAttribute(TfToken("rigExec:weightBlend"),
                         SdfValueTypeNames->Token)
        .Set(TfToken("radial"));
    const UsdPrim blend = mover("Blend", "RigExecBlendShapeMover");
    blend.CreateRelationship(TfToken("rigExec:blendInputs"))
        .SetTargets({SdfPath(kRaise), SdfPath(kLift)});
    blend
        .CreateAttribute(TfToken("inputs:defaultWeight"),
                         SdfValueTypeNames->Float)
        .Set(1.0f);
    return stage;
}

struct GatedValues {
    float raise = 0.5f, lift = 0.0f;
    double moving = 1.0;
    const char *what = "";
};

void
TestTwoGroupGate()
{
    TfSetenv("RIGEXEC_BAKED_GROUP_VERTS", "4");
    TfSetenv("RIGEXEC_BAKED_CHUNK_VERTS", "4");
    const UsdStageRefPtr stage = MakeGatedStage(0.5f, 0.0f, 1.0, 8);
    RigExecRigEvaluator evaluator(stage, SdfPath(kRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    TfUnsetenv("RIGEXEC_BAKED_GROUP_VERTS");
    TfUnsetenv("RIGEXEC_BAKED_CHUNK_VERTS");
    CHECK(compiled);
    if (!compiled) {
        return;
    }
    const RigExecRigPose native = evaluator.Evaluate(UsdTimeCode(1));
    CHECK(native.valid);
    const Program &program = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    const int chainId = FindChain(program, SdfPath("/Asset/Shape.points"));
    CHECK(chainId >= 0);
    if (chainId < 0) {
        return;
    }
    const Chain &chain = program.chains[size_t(chainId)];
    const int revisionId = FindRevision(chain, "Gated");
    CHECK(revisionId >= 0);
    if (revisionId < 0) {
        return;
    }
    const Revision &revision = chain.revisions[size_t(revisionId)];
    CHECK(chain.groupBounds.size() == 3);
    CHECK(revision.groupWritten == std::vector<char>({1, 0}));
    if (chain.groupBounds.size() != 3 ||
        revision.groupWritten != std::vector<char>({1, 0})) {
        return;
    }
    std::string error;
    CHECK(RigExecFrozenMatchesLive(&evaluator, SdfPath(kRig), UsdTimeCode(1),
                                   &error));
    std::vector<uint8_t> bytes;
    RigExecTestPlayer player;
    TfSetenv("RIGEXEC_BAKED_GROUP_VERTS", "4");
    TfSetenv("RIGEXEC_BAKED_CHUNK_VERTS", "4");
    RigExecRigEvaluator bakeEvaluator(stage, SdfPath(kRig));
    const bool exported = RigExecTestBakeAt(bakeEvaluator, 1, &bytes, &error);
    TfUnsetenv("RIGEXEC_BAKED_GROUP_VERTS");
    TfUnsetenv("RIGEXEC_BAKED_CHUNK_VERTS");
    const bool opened = exported && player.Open(bytes, stage, &error);
    CHECK(opened);
    if (!opened) {
        return;
    }
    CHECK(player.Play(1, &error));
    std::vector<std::string> diffs;
    CHECK(RigExecCompareRuntimeOutputs(native, player.Reader(), &diffs));
    CHECK(revision.groupWritten == std::vector<char>({1, 0}));

    const auto invalid =
        RigExecTestEdited(bytes, [&](fb::RigExecWireFile *file) {
            const auto &wire = file->geometry->chains[size_t(chainId)]
                                   .revisions[size_t(revisionId)];
            const int slot =
                file->geometry->weightObjects[size_t(wire.weightObject)]
                    .indicesSlot;
            CHECK(slot >= 0);
            if (slot >= 0) {
                const uint32_t value = file->inputs[size_t(slot)].value();
                auto &indices = file->intArrays[file->values[value].array].v;
                CHECK(!indices.empty());
                if (!indices.empty()) {
                    indices[0] = int32_t(chain.groupBounds[1]);
                }
            }
        });
    std::string refusal;
    CHECK(
        !RigExecRuntimeReader::Open(invalid.data(), invalid.size(), &refusal));
    CHECK(refusal.find("which no step writes") != std::string::npos);
    CHECK(revision.groupWritten == std::vector<char>({1, 0}));
    // Replace only the folded packet source on the idle owner, never the
    // partition or the published groups. Freeze copies that same binding.
    auto &weight =
        const_cast<Program &>(program).weightObjects.at(revision.weightObject);
    for (int index : {1, 5}) {
        weight.indices = {index};
        evaluator.GetBakedProgram()->RequestFullRun();
        const UsdTimeCode time(index + 1);
        const auto pose = evaluator.Evaluate(time);
        CHECK(&rigExec::RigExecBakedProgramAccess::StepGraph(
                  *evaluator.GetBakedProgram()) == &program);
        CHECK(revision.groupWritten == std::vector<char>({1, 0}));
        // Weights reaching a group the revision does not write stop the
        // frame with an error, live and frozen alike.
        if (index == 5) {
            CHECK(!pose.valid && pose.movedProperties.empty());
            const std::string &first =
                pose.diagnostics.empty() ? std::string() : pose.diagnostics[0];
            CHECK(first.rfind("/Asset/Rig/Movers/Gated: node ", 0) == 0 &&
                  first.find("(rig:MatrixDeform) failed: MatrixDeform: the "
                             "weights reach a vertex group the revision does "
                             "not write") != std::string::npos);
            CHECK(RigExecFrozenFailsAsLive(&evaluator, time, &error));
            continue;
        }
        CHECK(pose.valid);
        const auto found = pose.movedProperties.find(chain.target);
        CHECK(found != pose.movedProperties.end());
        if (found == pose.movedProperties.end())
            continue;
        const auto &points = found->second.Get<VtVec3fArray>();
        CHECK(points[1] == GfVec3f(2, 0, 0));
        CHECK(points[5] == GfVec3f(5, 0, 0));
        CHECK(
            RigExecFrozenMatchesLive(&evaluator, SdfPath(kRig), time, &error));
    }
}

void
TestAGatedChainForwards()
{
    const UsdTimeCode time(1.0);
    const SdfPath target("/Asset/Shape.points");
    const GatedValues start;
    const UsdStageRefPtr stage =
        MakeGatedStage(start.raise, start.lift, start.moving);
    // The judge reruns every range revision whole after each run.
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "1");
    RigExecRigEvaluator evaluator(stage, SdfPath(kRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "0");
    CHECK(compiled);
    if (!compiled) {
        for (const std::string &line : errors) {
            std::printf("  %s\n", line.c_str());
        }
        return;
    }
    CHECK(evaluator.Evaluate(time).valid);
    CHECK(evaluator.Evaluate(time).valid);
    const Program &B = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    CHECK(B.verifyRangeChains);
    const int c = FindChain(B, target);
    CHECK(c >= 0);
    if (c < 0) {
        return;
    }
    const Chain &chain = B.chains[size_t(c)];
    const int blend = FindRevision(chain, "Blend");
    const int gated = FindRevision(chain, "Gated");
    CHECK(blend >= 0 && gated > blend);
    CHECK(chain.groupBounds.size() == 11);
    if (blend < 0 || gated <= blend || chain.groupBounds.size() != 11) {
        return;
    }
    const Revision &mover = chain.revisions[size_t(gated)];
    // Its walks run the radial arm at a moved transform.
    const Memo *walk = WalkOf(B, B.chainRevisionBegin[size_t(c)] + gated, 0);
    const GfMatrix4d identity(1.0);
    CHECK(WalksSparse(B, mover) && walk &&
          walk->params.size() == 1 + sizeof(GfMatrix4d) &&
          walk->params[0] == 1 &&
          std::memcmp(walk->params.data() + 1, identity.data(),
                      sizeof(GfMatrix4d)) != 0);
    // Gated to the three groups holding its support: 50, 100 and 50 entries.
    for (size_t g = 0; g < mover.groupWritten.size(); ++g) {
        CHECK(bool(mover.groupWritten[g]) == (g < 3));
    }

    // The binary runtime over the same rig, and a reference stage whose
    // authored values are each step's.
    const UsdStageRefPtr bakedStage =
        MakeGatedStage(start.raise, start.lift, start.moving);
    RigExecRigEvaluator bakeEvaluator(bakedStage, SdfPath(kRig));
    std::vector<uint8_t> bytes;
    std::string error;
    RigExecTestPlayer player;
    const bool baked = RigExecTestBakeAt(bakeEvaluator, 1.0, &bytes, &error) &&
                       player.Open(bytes, bakedStage, &error);
    if (!baked) {
        std::printf("  the gated chain did not bake or open: %s\n",
                    error.c_str());
    }
    CHECK(baked);
    const int first = B.chainRevisionBegin[size_t(c)];
    // Each step: the values, the mover's group steps that run, and the
    // entries they compute.
    struct Step {
        GatedValues values;
        std::vector<int> groups;
        size_t computed;
    };
    const std::vector<Step> steps = {
        // Points outside the support move in every written group. The
        // transform held, so this walk records its 200 entries.
        {{0.6f, 0.0f, 1.0, "raise, recording"}, {0, 1, 2}, 200},
        // The same again: forwarded, nothing computed.
        {{0.75f, 0.0f, 1.0, "raise"}, {0, 1, 2}, 0},
        // Ten supported points of group 1 move.
        {{0.75f, 0.5f, 1.0, "lift"}, {1}, 10},
        // The mover's own transform moves: every entry, none recorded.
        {{0.75f, 0.5f, 2.0, "moving"}, {0, 1, 2}, 200},
        // The first forward at the posed transform records again.
        {{0.25f, 0.5f, 2.0, "raise back, recording"}, {0, 1, 2}, 200},
        {{0.3f, 0.5f, 2.0, "raise at the posed transform"}, {0, 1, 2}, 0},
        // Supported and unsupported points together.
        {{0.5f, 0.25f, 2.0, "raise and lift"}, {0, 1, 2}, 10},
    };
    for (const Step &step : steps) {
        const GatedValues &v = step.values;
        const Snapshot before(B, c);
        evaluator.SetInteractiveOverrides(
            {Override(kRaise, "inputs:weight", VtValue(v.raise)),
             Override(kLift, "inputs:weight", VtValue(v.lift)),
             Override(kMoving, "avars:tx", VtValue(v.moving))});
        const RigExecRigPose pose = evaluator.Evaluate(time);
        CHECK(pose.valid);
        const std::set<std::pair<int, int>> ran =
            RanSteps(B, RigExecBakedStepKind::RevisionChunk);
        for (size_t g = 0; g < 10; ++g) {
            const bool expected =
                std::find(step.groups.begin(), step.groups.end(), int(g)) !=
                step.groups.end();
            CHECK(bool(ran.count({first + gated, int(g)})) == expected);
        }
        const WalkTotals totals = CheckWalks(B, c, before, "Gated", v.what);
        CHECK(totals.steps == step.groups.size());
        if (totals.computed != step.computed) {
            std::printf("  %s: computed %zu entries, expected %zu\n", v.what,
                        totals.computed, step.computed);
        }
        CHECK(totals.computed == step.computed);
        CHECK(B.rangeVerifyMismatches == 0);

        // A cold evaluator over the same values authored.
        const UsdStageRefPtr authored =
            MakeGatedStage(v.raise, v.lift, v.moving);
        RigExecRigEvaluator reference(authored, SdfPath(kRig));
        const bool referenceCompiled = reference.Compile(&errors);
        CHECK(referenceCompiled);
        if (!referenceCompiled) {
            continue;
        }
        const RigExecRigPose expectedPose = reference.Evaluate(time);
        CHECK(expectedPose.valid);
        const bool sameAsCold =
            SameResult(rigExec::RigExecBakedProgramAccess::StepGraph(
                           *reference.GetBakedProgram()),
                       B, c);
        if (!sameAsCold) {
            std::printf(
                "  %s: the warm chain differs from a cold evaluator's\n",
                v.what);
        }
        CHECK(sameAsCold);

        // The runtime, driven warm through the same inputs.
        if (baked) {
            std::vector<std::string> diffs;
            const bool played =
                player.Hold(std::string(kRaise) + ".inputs:weight", v.raise,
                            &error) &&
                player.Hold(std::string(kLift) + ".inputs:weight", v.lift,
                            &error) &&
                player.Hold(std::string(kMoving) + ".avars:tx", v.moving,
                            &error) &&
                player.Play(1.0, &error);
            if (!played) {
                std::printf("  %s: the runtime refused: %s\n", v.what,
                            error.c_str());
            }
            CHECK(played);
            const bool same =
                played && RigExecCompareRuntimeOutputs(expectedPose,
                                                       player.Reader(), &diffs);
            for (const std::string &line : diffs) {
                std::printf("  %s runtime: %s\n", v.what, line.c_str());
            }
            CHECK(same);
        }
    }

    // A frame-cache worker over a copy of the program, memos included,
    // at the authored values again.
    evaluator.ClearInteractiveOverrides();
    std::string why;
    const bool frozen =
        RigExecFrozenMatchesLive(&evaluator, SdfPath(kRig), time, &why);
    if (!frozen) {
        std::printf("  frozen: %s\n", why.c_str());
    }
    CHECK(frozen);
    std::printf("  a gated chain forwards without recomputing its support\n");
}

void
TestSparseBlendChunks()
{
    const auto stage = MakeGatedStage(0.5f, 0.25f, 1.0);
    VtVec3fArray base;
    stage->GetAttributeAtPath(SdfPath("/Asset/Shape.points")).Get(&base);
    for (const auto &source : {std::make_pair(kRaise, "/Asset/Raised"),
                               std::make_pair(kLift, "/Asset/Lifted")}) {
        VtVec3fArray points, offsets;
        VtIntArray indices;
        stage
            ->GetAttributeAtPath(
                SdfPath(source.second).AppendProperty(TfToken("points")))
            .Get(&points);
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i] != base[i]) {
                indices.push_back(int(i));
                offsets.push_back(points[i] - base[i]);
            }
        }
        const auto shape = stage->DefinePrim(
            SdfPath(source.second).AppendChild(TfToken("Delta")),
            TfToken("BlendShape"));
        shape
            .CreateAttribute(TfToken("offsets"),
                             SdfValueTypeNames->Vector3fArray)
            .Set(offsets);
        shape
            .CreateAttribute(TfToken("pointIndices"),
                             SdfValueTypeNames->IntArray)
            .Set(indices);
        auto sample = stage->GetPrimAtPath(
            SdfPath(source.first).AppendChild(TfToken("Full")));
        sample.RemoveProperty(TfToken("rigExec:targetPoints"));
        sample.CreateRelationship(TfToken("rigExec:blendShape"))
            .SetTargets({shape.GetPath()});
        const auto half = stage->DefinePrim(
            SdfPath(source.first).AppendChild(TfToken("Half")),
            TfToken("RigExecBlendSample"));
        const auto halfShape = stage->DefinePrim(
            SdfPath(source.second).AppendChild(TfToken("HalfDelta")),
            TfToken("BlendShape"));
        for (auto &offset : offsets)
            offset *= 0.3f;
        indices.push_back(indices.front());
        offsets.push_back(GfVec3f(0.013f, 0.027f, -0.019f));
        halfShape
            .CreateAttribute(TfToken("offsets"),
                             SdfValueTypeNames->Vector3fArray)
            .Set(offsets);
        halfShape
            .CreateAttribute(TfToken("pointIndices"),
                             SdfValueTypeNames->IntArray)
            .Set(indices);
        half.CreateAttribute(TfToken("rigExec:activation"),
                             SdfValueTypeNames->Float)
            .Set(0.4f);
        half.CreateRelationship(TfToken("rigExec:blendShape"))
            .SetTargets({halfShape.GetPath()});
        stage->GetPrimAtPath(SdfPath(source.first))
            .GetRelationship(TfToken("rigExec:samples"))
            .SetTargets({sample.GetPath(), half.GetPath()});
    }
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "1");
    RigExecRigEvaluator evaluator(stage, SdfPath(kRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "0");
    for (const auto &error : errors)
        std::printf("  sparse compile: %s\n", error.c_str());
    CHECK(compiled);
    if (!compiled)
        return;
    CHECK(evaluator.Evaluate(UsdTimeCode(1)).valid);
    CHECK(evaluator.Evaluate(UsdTimeCode(1)).valid);
    const auto &B = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    const int c = FindChain(B, SdfPath("/Asset/Shape.points"));
    CHECK(c >= 0);
    if (c < 0)
        return;
    const auto &chain = B.chains[size_t(c)];
    const int r = FindRevision(chain, "Blend");
    CHECK(r >= 0);
    if (r < 0)
        return;
    const auto &revision = chain.revisions[size_t(r)];
    CHECK(revision.blendChunked);
    CHECK(revision.chunks.size() == 10);
    if (!revision.blendChunked || revision.chunks.size() != 10)
        return;
    for (size_t g = 0; g < 10; ++g) {
        std::vector<int> expected;
        for (size_t ch = 0; ch < revision.blendChannels.size(); ++ch) {
            const bool lift =
                revision.blendChannels[ch].weightPath.GetPrimPath() ==
                SdfPath(kLift);
            if (lift ? g == 1 : g < 4)
                expected.push_back(int(ch));
        }
        CHECK(revision.chunks[g].key == expected);
    }
    RigExecRigEvaluator bakeEvaluator(stage, SdfPath(kRig));
    std::vector<uint8_t> bytes;
    std::string error;
    RigExecTestPlayer player;
    const bool baked = RigExecTestBakeAt(bakeEvaluator, 1, &bytes, &error) &&
                       player.Open(bytes, stage, &error);
    if (!baked)
        std::printf("  sparse bake: %s\n", error.c_str());
    CHECK(baked);
    const int id = B.chainRevisionBegin[size_t(c)] + r;
    if (baked) {
        const auto bad = RigExecTestEdited(bytes, [](auto *file) {
            file->geometry->chains[0].revisions[0].chunks[1].key.clear();
        });
        CHECK(!RigExecRuntimeReader::Open(bad.data(), bad.size(), &error));
        CHECK(error.find("blend key") != std::string::npos);
        const auto exposed = RigExecTestEdited(bytes, [](auto *file) {
            const auto &revision = file->geometry->chains[0].revisions[0];
            for (const auto &site : revision.leafSites) {
                if (site.read->tag != RigExecWireInputTag::IntArray ||
                    site.read->walk.empty())
                    continue;
                const auto slot = site.read->walk.front();
                const auto before = file->inputs[slot];
                file->inputs[slot] = fb::InputSlot(
                    before.name(), before.value(), before.chain(),
                    before.phased(), before.type(),
                    before.flags() | uint8_t(fb::InputSlotFlags::Listed));
                break;
            }
        });
        CHECK(!RigExecRuntimeReader::Open(exposed.data(), exposed.size(),
                                          &error));
    }
    for (float weight : {0.7f, 0.15f, std::numeric_limits<float>::quiet_NaN(),
                         std::numeric_limits<float>::infinity(),
                         -std::numeric_limits<float>::infinity(), 0.3f}) {
        evaluator.SetInteractiveOverrides(
            {Override(kLift, "inputs:weight", VtValue(weight))});
        const auto pose = evaluator.Evaluate(UsdTimeCode(1));
        CHECK(pose.valid);
        const auto ran = RanSteps(B, RigExecBakedStepKind::RevisionChunk);
        CHECK(ran.count({id, 1}));
        for (size_t g = 0; g < 10; ++g)
            if (g != 1)
                CHECK(!ran.count({id, int(g)}));
        // The head looks the weights up; only the reached group reruns.
        CHECK(RanFor(RanSteps(B, RigExecBakedStepKind::RevisionStatic), id));
        CHECK(B.rangeVerifyMismatches == 0);
        if (baked) {
            if (!std::isfinite(weight)) {
                CHECK(!player.Hold(std::string(kLift) + ".inputs:weight",
                                   weight, &error));
                CHECK(player.Hold(std::string(kLift) + ".inputs:weight", 0,
                                  &error));
            }
            const bool played =
                (!std::isfinite(weight) ||
                 player.Hold(std::string(kLift) + ".inputs:weight", weight,
                             &error)) &&
                player.Play(1, &error);
            if (!played)
                std::printf("  sparse runtime: %s\n", error.c_str());
            CHECK(played);
            std::vector<std::string> diffs;
            CHECK(played &&
                  RigExecCompareRuntimeOutputs(pose, player.Reader(), &diffs));
            for (const auto &diff : diffs)
                std::printf("  sparse runtime: %s\n", diff.c_str());
        }
    }
    evaluator.ClearInteractiveOverrides();
    CHECK(RigExecFrozenMatchesLive(&evaluator, SdfPath(kRig), UsdTimeCode(1),
                                   &error));
    std::printf("  sparse blend weights wake only their vertex groups\n");
}

void
TestDualQuatChunks()
{
    const auto stage = MakeGatedStage(0.5f, 0.25f, 1.0);
    const auto skin = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Dual"),
                                        TfToken("RigExecSkinMover"));
    CHECK(skin.ApplyAPI(TfToken("RigExecMoverAPI")));
    skin.CreateRelationship(TfToken("rigExec:moves"))
        .SetTargets({SdfPath("/Asset/Shape.points")});
    skin.CreateAttribute(TfToken("inputs:defaultWeight"),
                         SdfValueTypeNames->Float)
        .Set(1.0f);
    skin.CreateAttribute(TfToken("rigExec:skinningMethod"),
                         SdfValueTypeNames->Token)
        .Set(TfToken("dualQuaternion"));
    skin.CreateAttribute(TfToken("rigExec:elementSize"), SdfValueTypeNames->Int)
        .Set(2);
    VtIntArray indices(kPoints * 2);
    for (size_t i = 0; i < kPoints; ++i) {
        indices[2 * i] = 0;
        indices[2 * i + 1] = 1;
    }
    skin.CreateAttribute(TfToken("rigExec:jointIndices"),
                         SdfValueTypeNames->IntArray)
        .Set(indices);
    const auto weights = skin.CreateAttribute(TfToken("rigExec:jointWeights"),
                                              SdfValueTypeNames->FloatArray);
    VtFloatArray overdriven(kPoints * 2, 0.5f);
    overdriven[2 * (kPoints - 1)] = overdriven[2 * (kPoints - 1) + 1] = 2.0f;
    weights.Set(overdriven);
    const auto a =
        stage->DefinePrim(SdfPath("/Asset/Rig/J0"), TfToken("RigExecControl"));
    const auto b =
        stage->DefinePrim(SdfPath("/Asset/Rig/J1"), TfToken("RigExecControl"));
    const auto ar =
        a.CreateAttribute(TfToken("avars:rx"), SdfValueTypeNames->Double);
    const auto br =
        b.CreateAttribute(TfToken("avars:rx"), SdfValueTypeNames->Double);
    skin.CreateRelationship(TfToken("rigExec:influences"))
        .SetTargets({a.GetPath(), b.GetPath()});
    stage->GetPrimAtPath(SdfPath("/Asset/Rig/Movers"))
        .SetChildrenReorder(
            {TfToken("Gated"), TfToken("Dual"), TfToken("Blend")});
    const double theta = 2.0 * std::acos(0.75) * 180.0 / std::acos(-1.0);
    for (int t = 1; t <= 5; ++t) {
        const double angle = t == 1 ? 0.0 : t == 5 ? 40.0 : theta;
        ar.Set(angle, UsdTimeCode(t));
        br.Set(-angle, UsdTimeCode(t));
        stage
            ->GetAttributeAtPath(
                SdfPath(std::string(kRaise) + ".inputs:weight"))
            .Set(0.1f * t, UsdTimeCode(t));
    }
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "1");
    RigExecRigEvaluator evaluator(stage, SdfPath(kRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "0");
    CHECK(compiled);
    if (!compiled)
        return;
    CHECK(evaluator.Evaluate(UsdTimeCode(1)).valid);
    const auto &B = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    const int c = FindChain(B, SdfPath("/Asset/Shape.points"));
    CHECK(c >= 0);
    if (c < 0)
        return;
    const auto &chain = B.chains[size_t(c)];
    const int r = FindRevision(chain, "Dual");
    CHECK(r == 1);
    if (r < 0)
        return;
    const auto &revision = chain.revisions[size_t(r)];
    CHECK(revision.role == RigExecBakedRevisionRole::Range && revision.opSkin);
    const int id = B.chainRevisionBegin[size_t(c)] + r;
    for (const auto &step : B.steps) {
        if (step.object < id || step.object > id + 1 ||
            (step.kind != RigExecBakedStepKind::RevisionChunk &&
             step.kind != RigExecBakedStepKind::RevisionFuse))
            continue;
        for (const auto &read : step.reads) {
            CHECK(read.domain != RigExecBakedSlotDomain::RevisionDone);
            CHECK(read.domain != RigExecBakedSlotDomain::ChainDirty);
        }
    }
    RigExecRigEvaluator bakeEvaluator(stage, SdfPath(kRig));
    RigExecTestPlayer player;
    std::vector<uint8_t> bytes;
    std::string error;
    const bool baked = RigExecTestBakeAt(bakeEvaluator, 1, &bytes, &error) &&
                       player.Open(bytes, stage, &error);
    if (!baked)
        std::printf("  DQ bake: %s\n", error.c_str());
    CHECK(baked);
    // The overdriven weights blend a degenerate dual quaternion at the
    // opposed angles of frames 2 and 4: the skin passes its points through.
    for (int t : {1, 2, 3, 4, 5, 2, 1}) {
        const auto pose = evaluator.Evaluate(UsdTimeCode(t));
        CHECK(pose.valid);
        CHECK(revision.opSkin);
        CHECK(B.rangeVerifyMismatches == 0);
        std::vector<GfVec3f> enteringScratch, leftScratch;
        const GfVec3f *entering = nullptr, *left = nullptr;
        size_t enteringCount = 0, leftCount = 0;
        rigExec::RigExecBakedVersionPoints(chain, size_t(r), &enteringScratch,
                                           &entering, &enteringCount);
        rigExec::RigExecBakedVersionPoints(chain, size_t(r) + 1, &leftScratch,
                                           &left, &leftCount);
        const bool passed =
            enteringCount == leftCount &&
            std::memcmp(entering, left, leftCount * sizeof(GfVec3f)) == 0;
        if (t == 2 || t == 4)
            CHECK(passed);
        if (baked) {
            CHECK(player.Play(t, &error));
            std::vector<std::string> diffs;
            CHECK(RigExecCompareRuntimeOutputs(pose, player.Reader(), &diffs));
            for (const auto &diff : diffs)
                std::printf("  DQ runtime: %s\n", diff.c_str());
        }
    }
    for (int t : {1, 2, 3}) {
        const bool matches = RigExecFrozenMatchesLive(&evaluator, SdfPath(kRig),
                                                      UsdTimeCode(t), &error);
        CHECK(matches);
        if (!matches)
            std::printf("  DQ frozen at %d: %s\n", t, error.c_str());
    }
    std::printf("  DQ Range skin passes a degenerate blend through and "
                "recovers\n");
}

// --- The biped ---------------------------------------------------------------

const char *const kBipedRig = "/Biped/Rig";
const char *const kBody = "/Biped/Geom/body_geo.points";
const char *const kUpArm =
    "/Biped/Rig/Main/Shot/Aux/Controls/M_Body/M_Torso/M_Chest/M_ChestTop/"
    "L_Shldr/L_UpArmSwing/L_UpArm";
const char *const kSkull =
    "/Biped/Rig/Main/Shot/Aux/Controls/M_Body/M_Torso/M_Chest/M_ChestTop/"
    "M_Neck/M_Head/M_HeadGimbal/skull_follow/M_Skull";

/// A cold evaluator of \p stagePath under \p overrides publishes chain
/// \p c's result with the bits \p B holds.
bool
MatchesColdEvaluator(const std::string &stagePath,
                     const std::vector<RigExecValueOverride> &overrides,
                     const Program &B, int c)
{
    const UsdStageRefPtr stage = UsdStage::Open(stagePath);
    if (!stage) {
        return false;
    }
    RigExecRigEvaluator reference(stage, SdfPath(kBipedRig));
    std::vector<std::string> errors;
    if (!reference.Compile(&errors)) {
        return false;
    }
    reference.SetInteractiveOverrides(overrides);
    if (!reference.Evaluate(UsdTimeCode::Default()).valid) {
        return false;
    }
    return SameResult(rigExec::RigExecBakedProgramAccess::StepGraph(
                          *reference.GetBakedProgram()),
                      B, c);
}

void
TestTheBipedArmEditForwards(const std::string &examplesDir)
{
    const std::string stagePath = examplesDir + "/biped/Biped_stack.usda";
    const UsdStageRefPtr stage = UsdStage::Open(stagePath);
    CHECK(stage);
    if (!stage) {
        return;
    }
    const std::string cheekPuff =
        std::string(kSkull) +
        "/M_LoFace/face_mid_compress/cheekPuff_l_auto/L_CheekPuff";
    const std::string cheek =
        std::string(kSkull) + "/M_UpFace/cheek_l_auto/L_Cheek";
    for (const std::string &path : {std::string(kUpArm), cheekPuff, cheek}) {
        CHECK(stage->GetPrimAtPath(SdfPath(path)));
    }
    const UsdTimeCode time = UsdTimeCode::Default();
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "1");
    RigExecRigEvaluator evaluator(stage, SdfPath(kBipedRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    TfSetenv("RIGEXEC_VERIFY_RANGE_CHAINS", "0");
    CHECK(compiled);
    if (!compiled) {
        return;
    }
    CHECK(evaluator.Evaluate(time).valid);
    CHECK(evaluator.Evaluate(time).valid);
    const Program &B = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    const int c = FindChain(B, SdfPath(kBody));
    CHECK(c >= 0);
    if (c < 0) {
        return;
    }
    const Chain &chain = B.chains[size_t(c)];
    const std::string focus = "cheekPuff_l_cluster";
    const int bodySkin = FindRevision(chain, "body_geo_skin");
    CHECK(bodySkin >= 0);
    if (bodySkin >= 0) {
        const auto &skin = chain.revisions[size_t(bodySkin)];
        CHECK(skin.role == RigExecBakedRevisionRole::Range && skin.opSkin);
        CHECK(skin.chunks.size() + 1 == chain.groupBounds.size());
    }
    for (const auto &step : B.steps) {
        if (step.kind != RigExecBakedStepKind::RevisionFuse || step.object < 0)
            continue;
        const auto [ci, ri] = B.revisionIndex[size_t(step.object)];
        if (ci != c ||
            chain.revisions[size_t(ri)].role != RigExecBakedRevisionRole::Range)
            continue;
        for (const auto &read : step.reads) {
            CHECK(read.domain != RigExecBakedSlotDomain::RevisionDone);
            CHECK(read.domain != RigExecBakedSlotDomain::ChainDirty);
        }
    }
    const int bodyBlend = FindRevision(chain, "body_geo_shapes");
    CHECK(bodyBlend >= 0);
    if (bodyBlend >= 0) {
        const auto &blend = chain.revisions[size_t(bodyBlend)];
        CHECK(blend.blendChunked);
        size_t smallest = blend.blendChannels.size(), largest = 0;
        for (const auto &chunk : blend.chunks) {
            smallest = std::min(smallest, chunk.key.size());
            largest = std::max(largest, chunk.key.size());
        }
        const int id = B.chainRevisionBegin[size_t(c)] + bodyBlend;
        for (const auto &step : B.steps) {
            if (step.kind != RigExecBakedStepKind::RevisionStatic ||
                step.object != id)
                continue;
            for (const auto &read : step.reads)
                CHECK(read.domain != RigExecBakedSlotDomain::PoseWeight);
        }
        std::printf("  biped body blend: %zu channels, %zu groups, %zu..%zu "
                    "channels per group; no static pose-weight reads\n",
                    blend.blendChannels.size(), blend.chunks.size(), smallest,
                    largest);
    }
    const int r = FindRevision(chain, focus);
    CHECK(r >= 0 && chain.groupBounds.size() >= 3);
    if (r < 0 || chain.groupBounds.size() < 3) {
        return;
    }
    CHECK(WalksSparse(B, chain.revisions[size_t(r)]));
    const int first = B.chainRevisionBegin[size_t(c)];
    // Whether the focus mover's own packet was reassembled by the last run.
    const auto reassembled = [&] {
        return RanFor(RanSteps(B, RigExecBakedStepKind::RevisionStatic),
                      first + r);
    };
    const auto edit = [&](const std::vector<RigExecValueOverride> &overrides,
                          Snapshot *before) {
        *before = Snapshot(B, c);
        evaluator.SetInteractiveOverrides(overrides);
        CHECK(evaluator.Evaluate(time).valid);
        CHECK(B.rangeVerifyMismatches == 0);
    };
    Snapshot before(B, c);

    // An arm-only edit, warmed: the first step records the walks it reruns.
    // The cheek cluster's own inputs stand; the groups it reruns enter with
    // moved points, none in its support; so it forwards them and computes
    // no entry.
    std::vector<RigExecValueOverride> overrides = {
        Override(kUpArm, "avars:rz", VtValue(5.0))};
    edit(overrides, &before);
    CheckWalks(B, c, before, std::string(), "arm, recording");
    overrides = {Override(kUpArm, "avars:rz", VtValue(12.0))};
    edit(overrides, &before);
    CHECK(!reassembled());
    const WalkTotals armFocus = CheckWalks(B, c, before, focus, "arm");
    CHECK(armFocus.steps > 0);
    CHECK(armFocus.computed == 0 && armFocus.reused > 0);
    const WalkTotals arm = CheckWalks(B, c, before, std::string(), "arm");
    CHECK(arm.forwards > 0 && arm.reused > arm.computed);
    CHECK(MatchesColdEvaluator(stagePath, overrides, B, c));
    std::printf("  arm edit: %zu sparse group step(s) ran, %zu computed "
                "nothing; %zu entries computed, %zu reused\n",
                arm.steps, arm.forwards, arm.computed, arm.reused);

    // The cheek cluster's own control: every entry of every group it writes.
    overrides.push_back(Override(cheekPuff.c_str(), "avars:tx", VtValue(0.4)));
    edit(overrides, &before);
    const WalkTotals own = CheckWalks(B, c, before, focus, "cheek puff");
    size_t written = 0;
    for (const char flag : chain.revisions[size_t(r)].groupWritten) {
        written += flag ? 1 : 0;
    }
    CHECK(own.steps == written && own.reused == 0 && own.computed > 0);
    CHECK(MatchesColdEvaluator(stagePath, overrides, B, c));

    // The next arm step records the cheek cluster's walks at its new
    // transform.
    overrides[0] = Override(kUpArm, "avars:rz", VtValue(14.0));
    edit(overrides, &before);
    const WalkTotals again = CheckWalks(B, c, before, focus, "arm, recording");
    CHECK(again.steps > 0 && again.reused == 0);

    // A cluster upstream of it in the chain moves points it weights: those
    // entries and no others.
    overrides.push_back(Override(cheek.c_str(), "avars:tx", VtValue(0.3)));
    edit(overrides, &before);
    const WalkTotals shared = CheckWalks(B, c, before, focus, "cheek");
    CHECK(shared.steps > 0 && shared.computed > 0);
    CHECK(reassembled() || shared.reused > 0);
    CHECK(MatchesColdEvaluator(stagePath, overrides, B, c));

    // The arm again, with the face posed: forwarded as before, once a step
    // has recorded whatever the cheek edit left unrecorded.
    overrides[0] = Override(kUpArm, "avars:rz", VtValue(17.0));
    edit(overrides, &before);
    CheckWalks(B, c, before, std::string(), "arm, face posed, recording");
    overrides[0] = Override(kUpArm, "avars:rz", VtValue(20.0));
    edit(overrides, &before);
    CHECK(!reassembled());
    const WalkTotals posed = CheckWalks(B, c, before, focus, "arm, face posed");
    CHECK(posed.steps > 0 && posed.computed == 0 && posed.reused > 0);
    CheckWalks(B, c, before, std::string(), "arm, face posed");
    CHECK(MatchesColdEvaluator(stagePath, overrides, B, c));
    std::printf("  the biped's cheek cluster forwards an arm edit and follows "
                "its own\n");
}

// --- Per-joint skin matrices ---------------------------------------------------

const char *const kIndexMid =
    "/Biped/Rig/Main/Shot/Aux/Controls/index_001_l_bind_fk_follow/L_IndexMeta/"
    "L_IndexBase/L_IndexMid";

/// The SkinJoint node steps and the skins' range steps (step indices) the
/// predicate says ran; the groups those joints reach by the compiled reach;
/// and how many SkinJoint nodes the program holds.
struct SkinRun {
    std::set<size_t> joints, groups, reached;
    size_t jointNodes = 0;
};

SkinRun
SkinRunOf(const Program &B, const std::function<bool(size_t)> &ran)
{
    SkinRun run;
    if (!B.opProgram)
        return run;
    const RigExecBakedOpProgram &op = *B.opProgram;
    const eval::OpStepLayout &layout = op.layout;
    const auto named = [&](uint32_t n, const char *name) {
        return n < layout.nodes.size() &&
               std::strcmp(layout.nodes[n].op->name, name) == 0;
    };
    std::set<uint32_t> ranJoints;
    for (size_t s = 0; s < B.steps.size(); ++s) {
        const RigExecBakedStep &step = B.steps[s];
        if (step.kind == RigExecBakedStepKind::OpNode &&
            named(uint32_t(step.object), "SkinJoint")) {
            ++run.jointNodes;
            if (ran(s)) {
                run.joints.insert(s);
                ranJoints.insert(uint32_t(step.object));
            }
        }
    }
    for (size_t s = 0; s < B.steps.size(); ++s) {
        const RigExecBakedStep &step = B.steps[s];
        if (step.kind != RigExecBakedStepKind::OpChainRange)
            continue;
        const size_t c = size_t(step.object);
        const uint32_t groups = layout.chains[c].Groups();
        const uint32_t g = uint32_t(step.part) % groups;
        bool skin = false, reached = false;
        for (const uint32_t n : layout.chainDescs[c].members) {
            if (!named(n, "Skin"))
                continue;
            skin = true;
            const uint32_t at = op.listReachOf[n];
            const RigExecNodeDesc &d = layout.nodes[n];
            size_t port = 0;
            while (port + 1 < d.lists.size() &&
                   std::strcmp(d.op->ports[port].name, "joints") != 0)
                ++port;
            const auto &list = d.lists[port];
            const auto &reach = op.listReach[at];
            const auto reaches = [&](uint32_t e) {
                return e < list.size() &&
                       ranJoints.count(layout.producerOf[list[e]]) != 0;
            };
            if (reach.empty())
                for (uint32_t e = 0; e < list.size(); ++e)
                    reached = reached || reaches(e);
            else if (g < reach.size())
                for (const uint32_t e : reach[g])
                    reached = reached || reaches(e);
        }
        if (!skin)
            continue;
        if (ran(s))
            run.groups.insert(s);
        if (reached)
            run.reached.insert(s);
    }
    return run;
}

/// A finger drag reruns that finger's SkinJoint nodes and exactly the
/// vertex groups their compiled edges reach, in native, frozen and runtime
/// evaluation; the frame after it, with nothing moved, runs none.
void
TestAFingerDragRunsItsJoints(const std::string &examplesDir)
{
    const std::string stagePath = examplesDir + "/biped/Biped.usda";
    const UsdStageRefPtr stage = UsdStage::Open(stagePath);
    CHECK(stage && stage->GetPrimAtPath(SdfPath(kIndexMid)));
    if (!stage)
        return;
    const UsdTimeCode time(1);
    RigExecRigEvaluator evaluator(stage, SdfPath(kBipedRig));
    std::vector<std::string> errors;
    const bool compiled = evaluator.Compile(&errors);
    CHECK(compiled);
    if (!compiled)
        return;
    CHECK(evaluator.Evaluate(time).valid);
    CHECK(evaluator.Evaluate(time).valid);
    const Program &B = rigExec::RigExecBakedProgramAccess::StepGraph(
        *evaluator.GetBakedProgram());
    std::vector<size_t> canonicalOf(B.steps.size(), SIZE_MAX);
    for (size_t c = 0; c < B.opGraph.ops.size(); ++c)
        if (B.opGraph.ops[c].originalIndex < B.steps.size())
            canonicalOf[B.opGraph.ops[c].originalIndex] = c;
    const auto native = [&](size_t s) {
        const size_t c = canonicalOf[s];
        return c < B.opExecution.ran.size() && B.opExecution.ran[c] != 0;
    };
    const SkinRun idle = SkinRunOf(B, native);
    CHECK(idle.jointNodes > 0 && idle.joints.empty() && idle.groups.empty());

    std::shared_ptr<const RigExecFrozenProgram> frozen;
    std::string error;
    CHECK(RigExecFreezeProgram(evaluator, &frozen, &error));

    const std::vector<RigExecValueOverride> overrides = {
        Override(kIndexMid, "avars:rz", VtValue(20.0))};
    evaluator.SetInteractiveOverrides(overrides);
    CHECK(evaluator.Evaluate(time).valid);
    const SkinRun drag = SkinRunOf(B, native);
    CHECK(!drag.joints.empty() && drag.joints.size() <= 8);
    CHECK(drag.joints.size() * 8 < drag.jointNodes);
    CHECK(!drag.groups.empty() && drag.groups == drag.reached);
    std::printf("  finger drag: %zu of %zu skin joint nodes, %zu skin group "
                "step(s) ran, each one a moved joint reaches\n",
                drag.joints.size(), drag.jointNodes, drag.groups.size());
    CHECK(evaluator.Evaluate(time).valid);
    const SkinRun still = SkinRunOf(B, native);
    CHECK(still.joints.empty() && still.groups.empty());

    // Frozen: a job from the frozen state with the finger dragged runs the
    // same joints and groups; the next job, with nothing moved, none.
    if (frozen) {
        RigExecFrameInputs inputs;
        CHECK(RigExecSampleFrameInputs(evaluator, time, overrides, &inputs,
                                       &error));
        auto workspace = RigExecCreateFrozenWorkspace(frozen);
        RigExecFrozenEvalContext context;
        context.frozen = frozen.get();
        context.workspace = workspace.get();
        context.compiledRigSignature = evaluator.GetCompiledRigSignature();
        context.slotCount = evaluator.GetBakedProgram()->GetProviderCount();
        context.varyingInputCount = inputs.values.size();
        for (const bool moved : {true, false}) {
            RigExecFrozenRunReport report;
            const RigExecRigPose pose = RigExecEvaluateFrozen(
                context, inputs, RigExecMakeProductionStepRunner(),
                RigExecCancellationToken(), &report);
            CHECK(report.ran && pose.valid);
            std::set<size_t> ran;
            for (const RigExecOpTraceEntry &entry : report.region)
                if (entry.step < B.opGraph.ops.size())
                    ran.insert(B.opGraph.ops[entry.step].originalIndex);
            const SkinRun job =
                SkinRunOf(B, [&](size_t s) { return ran.count(s) != 0; });
            if (moved) {
                CHECK(job.joints == drag.joints && job.groups == drag.groups);
            } else {
                CHECK(job.joints.empty() && job.groups.empty());
            }
        }
    }

    // Runtime: the same steps of the baked file.
    RigExecRigEvaluator bakeEvaluator(stage, SdfPath(kBipedRig));
    RigExecTestPlayer player;
    std::vector<uint8_t> bytes;
    const bool baked = RigExecTestBakeAt(bakeEvaluator, 1, &bytes, &error) &&
                       player.Open(bytes, stage, &error);
    if (!baked)
        std::printf("  finger bake: %s\n", error.c_str());
    CHECK(baked);
    if (!baked)
        return;
    CHECK(player.Play(1, &error) && player.Play(1, &error));
    const auto runtime = [&](size_t s) {
        return player->GetStepRanForTesting(s);
    };
    CHECK(player.Hold(std::string(kIndexMid) + ".avars:rz", 20.0, &error));
    CHECK(player.Play(1, &error));
    const SkinRun played = SkinRunOf(B, runtime);
    CHECK(played.joints == drag.joints && played.groups == drag.groups);
    CHECK(player.Play(2, &error));
    CHECK(player.Play(2, &error));
    const SkinRun held = SkinRunOf(B, runtime);
    CHECK(held.joints.empty() && held.groups.empty());
    std::printf("  frozen and runtime run the same joints and groups\n");
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: testRigExecGroupForwarding <examplesDir>\n");
        return 2;
    }
    if (PlugRegistry::GetInstance()
            .RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR)
            .empty()) {
        std::printf("FATAL: no schema plugin found at %s\n",
                    RIGEXEC_SCHEMA_RESOURCE_DIR);
        return 2;
    }
    CheckCompiledGroupProof();
    TestTwoGroupGate();
    TestAGatedChainForwards();
    TestSparseBlendChunks();
    TestDualQuatChunks();
    TestTheBipedArmEditForwards(argv[1]);
    TestAFingerDragRunsItsJoints(argv[1]);
    if (failures) {
        std::printf("testRigExecGroupForwarding: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("testRigExecGroupForwarding: OK\n");
    return 0;
}
