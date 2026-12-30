#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/bakedGraphEdits.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExecBuiltins/builtins.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecEvalCore/weights.h"
#include "rigExecOps/deform/skinOp.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecSchema/schemaTokens.h"
#include "rigExecStdTypes/array.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Revision = Baked::GeomRevision;
using Pinned = RigExecBakedPinnedValue;
using Role = RigExecRevisionLeafRole;

const TfToken _values(SchemaAttrText::rigExecValues);
const TfToken _indices(SchemaAttrText::rigExecIndices);

const Revision &
RevisionOf(const Baked &B, const Pinned &owner)
{
    return B.chains[size_t(owner.chain)].revisions[size_t(owner.revision)];
}

SdfPath
LeafPath(const Revision &revision, int k)
{
    const auto &keys = revision.leaves.decl.keys;
    return k >= 0 && size_t(k) < keys.size() ? keys[size_t(k)].path : SdfPath();
}

/// Whether nothing but \p owned leaves of the program read \p path, and
/// they read the attribute itself.
bool
OnlyRead(const Baked &B, const SdfPath &path,
         const std::set<std::pair<int, int>> &owned, int k)
{
    if (!path.IsPropertyPath() || B.overridableInputs.count(path) ||
        B.liveInputPaths.count(path) || B.pinnedQueryPaths.count(path) ||
        B.sourceBackedPaths.count(path))
        return false;
    const auto found = B.leafByPath.find(path);
    if (found == B.leafByPath.end())
        return k < 0;
    for (const uint32_t id : found->second) {
        if (id < B.leafRefs.size() ||
            id - B.leafRefs.size() >= B.pathLeafRefs.size())
            return false;
        const auto &ref = B.pathLeafRefs[id - B.leafRefs.size()];
        if (ref.owner != RigExecBakedPathLeafOwner::Revision ||
            !owned.count({int(ref.a), int(ref.b)}) ||
            B.chains[ref.a].revisions[ref.b].leaves.decl.keys[ref.key].path !=
                path)
            return false;
    }
    return true;
}

/// Whether \p fields of a notice on a pinned property say nothing but a new
/// default value, \p resynced with the spec that holds it.
bool
OnlyValue(const std::vector<TfToken> &fields, bool resynced)
{
    for (const TfToken &field : fields)
        if (field != SdfFieldKeys->Default &&
            !(resynced && (field == SdfFieldKeys->TypeName ||
                           field == SdfFieldKeys->Custom ||
                           field == SdfFieldKeys->Variability)))
            return false;
    return true;
}

template <class T>
bool
ReadFixed(const Baked &B, const SdfPath &path, T *value)
{
    const UsdAttribute attribute = B.stage->GetAttributeAtPath(path);
    return attribute && !attribute.HasAuthoredConnections() &&
           attribute.GetNumTimeSamples() == 0 && !attribute.HasSpline() &&
           attribute.Get(value, UsdTimeCode::Default());
}

bool
WeightsUsable(const float *weights, size_t count)
{
    return std::all_of(weights, weights + count,
                       [](float w) { return std::isfinite(w) && w >= 0.0f; });
}

/// The influences \p indices bring to vertex groups whose keys lack them,
/// as (group, influence). False when one names no influence.
bool
NewInfluences(const Revision &revision, const VtIntArray &indices, size_t slots,
              std::vector<std::pair<int, int>> *added)
{
    std::vector<char> held(revision.influenceSlots.size(), 0);
    for (size_t g = 0; g < revision.chunks.size(); ++g) {
        const auto &chunk = revision.chunks[g];
        std::fill(held.begin(), held.end(), 0);
        for (const int joint : chunk.key)
            held[size_t(joint)] = 1;
        const size_t end = std::min(size_t(chunk.end) * slots, indices.size());
        for (size_t i = size_t(chunk.begin) * slots; i < end; ++i) {
            const int joint = indices.cdata()[i];
            if (joint < 0 || size_t(joint) >= held.size())
                return false;
            if (!held[size_t(joint)]) {
                held[size_t(joint)] = 1;
                added->push_back({int(g), joint});
            }
        }
    }
    return true;
}

using NewRead = RigExecBakedStepRead;

/// The reads the ranges of Skin node \p node gain with \p added, as
/// NewInfluences lists them. False when one would close a cycle.
bool
PlanReads(const Baked &B, RigExecNodeId node,
          const std::vector<std::pair<int, int>> &added,
          std::vector<NewRead> *reads)
{
    const eval::OpStepLayout &layout = B.opProgram->layout;
    const uint32_t chain = layout.chainOf[node];
    const RigExecChainDesc &desc = layout.chainDescs[chain];
    const size_t groups = layout.chains[chain].Groups();
    const size_t member =
        size_t(std::find(desc.members.begin(), desc.members.end(), node) -
               desc.members.begin());
    if (member == desc.members.size())
        return false;
    const size_t segment = desc.segments[member];
    // One op over every group reads every influence already.
    if (desc.whole[segment])
        return true;
    std::vector<uint32_t> readers(groups, kRigExecInvalidIndex);
    std::vector<uint32_t> writers(layout.nodes.size(), kRigExecInvalidIndex);
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const RigExecBakedStep &step = B.steps[i];
        if (step.kind == RigExecBakedStepKind::OpNode && step.object >= 0 &&
            size_t(step.object) < writers.size())
            writers[size_t(step.object)] = uint32_t(i);
        else if (step.kind == RigExecBakedStepKind::OpChainRange &&
                 step.object == int(chain) &&
                 size_t(step.part) / groups == segment)
            readers[size_t(step.part) % groups] = uint32_t(i);
    }
    const auto &lists = layout.nodes[node].lists;
    for (const auto &[group, joint] : added) {
        const uint32_t reader = readers[size_t(group)];
        // A group the segment never writes has no range.
        if (reader == kRigExecInvalidIndex)
            continue;
        for (const RigExecPortHandle *port :
             {&rigExecOps::SkinJoints(), &rigExecOps::SkinJointsReal(),
              &rigExecOps::SkinJointsDual(), &rigExecOps::SkinJointsStretch(),
              &rigExecOps::SkinJointsRigid()}) {
            const std::vector<uint32_t> &list = lists[port->Index()];
            if (size_t(joint) >= list.size())
                continue;
            const uint32_t producer = layout.producerOf[list[size_t(joint)]];
            const uint32_t writer = producer < writers.size()
                                        ? writers[producer]
                                        : kRigExecInvalidIndex;
            if (writer == kRigExecInvalidIndex)
                return false;
            reads->push_back({writer, reader, RigExecBakedSlotDomain::OpValue,
                              list[size_t(joint)]});
        }
    }
    return RigExecBakedReadsFit(B, *reads);
}

template <class T, class V>
void
InsertSorted(std::vector<T> *list, V value)
{
    const auto at = std::lower_bound(list->begin(), list->end(), T(value));
    if (at == list->end() || *at != T(value))
        list->insert(at, T(value));
}

/// The op node of revision \p id running \p op, or kRigExecInvalidIndex.
RigExecNodeId
NodeOf(const Baked &B, int id, const RigExecOpHandle &op)
{
    const auto &nodes = B.opProgram->nodeRevision;
    for (size_t n = 0; n < nodes.size(); ++n)
        if (nodes[n] == id && RigExecBakedOpNodeRuns(B, uint32_t(n), op))
            return RigExecNodeId(n);
    return kRigExecInvalidIndex;
}

bool
DecideSkin(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const Revision &revision = RevisionOf(B, owner);
    const auto &decl = revision.leaves.decl;
    if (!ReadFixed(B, LeafPath(revision, decl.Role(Role::JointWeights)),
                   &repin->weights) ||
        !ReadFixed(B, LeafPath(revision, decl.Role(Role::JointIndices)),
                   &repin->indices))
        return false;
    repin->rounded = RigExecRoundSkinWeights(&repin->weights);
    ReadFixed(B, LeafPath(revision, decl.Role(Role::ElementSize)),
              &repin->elementSize);
    return RigExecBakedJudgeSkin(B, repin);
}

bool
DecideBlend(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const Revision &revision = RevisionOf(B, owner);
    const auto &sample = revision.blendChannels[size_t(owner.channel)]
                             .samples[size_t(owner.sample)];
    const size_t points = B.chains[size_t(owner.chain)].groupPointCount;
    if (sample.blendShape.IsEmpty())
        return ReadFixed(B, LeafPath(revision, sample.pointsLeaf),
                         &repin->points) &&
               repin->points.size() == points;
    VtVec3fArray offsets;
    VtIntArray indices;
    if (!ReadFixed(B, LeafPath(revision, sample.offsetsLeaf), &offsets))
        return false;
    // Unauthored point indices name every point.
    const SdfPath path = LeafPath(revision, sample.indicesLeaf);
    const UsdAttribute named = B.stage->GetAttributeAtPath(path);
    if (named && named.HasAuthoredValue() && !ReadFixed(B, path, &indices))
        return false;
    auto layout = std::make_shared<RigExecBlendSampleLayout>();
    if (!RigExecBuildGeometryBlendLayout(offsets, indices, points,
                                         layout.get()) ||
        !layout->valid || layout->pointCount != points)
        return false;
    repin->layout = std::move(layout);
    return true;
}

/// Whether static weight object \p object can list \p indices from now on:
/// nothing but wires weighs by it, and the coordinates each has on the stage
/// are of these points or of every point.
bool
ListFits(const Baked &B, int object, const VtIntArray &indices)
{
    for (const auto &weight : B.weightObjects)
        if (weight.base == object ||
            std::count(weight.inputs.begin(), weight.inputs.end(), object))
            return false;
    for (const auto &field : B.weightFields)
        if (field.object == object ||
            std::count(field.nodeObjects.begin(), field.nodeObjects.end(),
                       object))
            return false;
    size_t points = 0;
    for (const auto &chain : B.chains) {
        for (const auto &derived : chain.derived)
            if (derived.revision.weightObject == object)
                return false;
        for (const Revision &revision : chain.revisions) {
            if (revision.weightObject != object)
                continue;
            VtVec2fArray binds;
            if (revision.op != RigExecRevisionOp::Wire ||
                (points && points != chain.groupPointCount) ||
                !ReadFixed(B,
                           LeafPath(revision, revision.leaves.decl.Role(
                                                  Role::BindCoords)),
                           &binds) ||
                (binds.size() != chain.groupPointCount &&
                 binds.size() != indices.size()))
                return false;
            points = chain.groupPointCount;
        }
    }
    std::vector<char> listed(points, 0);
    for (const int index : indices.AsConst()) {
        if (index < 0 || size_t(index) >= points || listed[size_t(index)])
            return false;
        listed[size_t(index)] = 1;
    }
    return points > 0;
}

bool
DecideWeight(const Baked &B, const Pinned &owner, RigExecBakedRepin *repin)
{
    const auto &weight = B.weightObjects[size_t(owner.revision)];
    if (!ReadFixed(B, weight.path.AppendProperty(_values), &repin->weights) ||
        !std::all_of(repin->weights.cbegin(), repin->weights.cend(),
                     [](float w) { return std::isfinite(w); }))
        return false;
    if (weight.fieldRepresentation != eval::kWeightSparse)
        return repin->weights.size() == weight.values.size();
    if (!ReadFixed(B, weight.path.AppendProperty(_indices), &repin->indices) ||
        repin->indices.size() != repin->weights.size())
        return false;
    const bool listed =
        repin->indices.size() == weight.indices.size() &&
        std::equal(repin->indices.cbegin(), repin->indices.cend(),
                   weight.indices.begin());
    return (listed || ListFits(B, owner.revision, repin->indices)) &&
           RigExecBakedWeightsReach(B, owner.revision, repin->weights.cdata(),
                                    repin->weights.size(),
                                    repin->indices.cdata());
}

/// The place among the layout's constants of the one \p node reads at
/// \p port, or kRigExecInvalidIndex.
uint32_t
ConstantOf(const eval::OpStepLayout &layout, RigExecNodeId node,
           const RigExecPortHandle &port)
{
    for (size_t i = 0; i < layout.constants.size(); ++i)
        if (layout.constants[i].node == node &&
            layout.constants[i].port == port.Index())
            return uint32_t(i);
    return kRigExecInvalidIndex;
}

/// Has \p node read \p values at \p port, where they stand.
template <class T>
bool
ReplaceConstant(const eval::OpStepLayout &layout, RigExecNodeId node,
                const RigExecPortHandle &port, const VtArray<T> &values,
                RigExecBakedReplacedValues *replaced)
{
    const uint32_t at = ConstantOf(layout, node, port);
    if (at == kRigExecInvalidIndex)
        return false;
    auto value = std::make_shared<const eval::OpConstantValue>(
        *RigExecRegistry::Get()
             .TypeAt(layout.nodes[node].op->ports[port.Index()].type->Index())
             .desc,
        values.cdata(), values.size(),
        std::make_shared<const VtArray<T>>(values));
    if (!value->Valid())
        return false;
    replaced->constants[at] = std::move(value);
    return true;
}

/// The elements of an array hashed as one.
constexpr size_t kHashedBlock = 16;

/// Files that \p after stands where \p before did, as part \p part of
/// \p owner: 0 its weights or offsets, 1 its indices, whose size of the row or
/// shape counts too. Every block of an array has a hash, of its place and its
/// bytes, and all combine by exclusive or: an edit costs the blocks it changed,
/// whatever led to an array it leaves the same digest, and one that puts
/// Build's array back leaves no trace. With \p rows, only the rows of
/// \p rowSize elements they name can differ.
template <class Before, class After>
void
FilePart(const Pinned &owner, int part, const Before &before,
         uint64_t beforeSize, const After &after, uint64_t afterSize,
         RigExecBakedReplacedValues *replaced,
         const std::vector<int> *rows = nullptr, size_t rowSize = 1)
{
    const std::array<int, 6> key = {int(owner.kind), owner.chain,
                                    owner.revision,  owner.channel,
                                    owner.sample,    part};
    const uint64_t seed = frozenDetail::_HashBytes(1469598103934665603ULL,
                                                   key.data(), sizeof(key));
    // Mixed to the last bit: equal changes of two blocks must not cancel out.
    const auto hash = [seed](uint64_t place, const void *bytes, size_t size) {
        uint64_t h = frozenDetail::_HashBytes(
            frozenDetail::_MixWord(seed, place), bytes, size);
        h = (h ^ (h >> 33)) * 0xff51afd7ed558ccdULL;
        h = (h ^ (h >> 33)) * 0xc4ceb9fe1a85ec53ULL;
        return h ^ (h >> 33);
    };
    const uint64_t shapes[2][2] = {{uint64_t(before.size()), beforeSize},
                                   {uint64_t(after.size()), afterSize}};
    replaced->digest ^= hash(~uint64_t(0), shapes[0], sizeof(shapes[0])) ^
                        hash(~uint64_t(0), shapes[1], sizeof(shapes[1]));
    const auto file = [&](size_t block) {
        const size_t begin = block * kHashedBlock;
        const auto bytes = [&](const auto &array) {
            using T = std::decay_t<decltype(*array.begin())>;
            const size_t end = std::min(begin + kHashedBlock, array.size());
            return begin < end
                       ? std::pair<const void *, size_t>(
                             &*array.begin() + begin, (end - begin) * sizeof(T))
                       : std::pair<const void *, size_t>(nullptr, 0);
        };
        const auto [was, wasSize] = bytes(before);
        const auto [is, isSize] = bytes(after);
        if (wasSize == isSize && (!isSize || !std::memcmp(was, is, isSize)))
            return;
        replaced->digest ^= (wasSize ? hash(block, was, wasSize) : 0) ^
                            (isSize ? hash(block, is, isSize) : 0);
    };
    if (!rows) {
        const size_t size = std::max(before.size(), after.size());
        for (size_t block = 0; block * kHashedBlock < size; ++block)
            file(block);
        return;
    }
    size_t next = 0;
    for (const int row : *rows) {
        const size_t begin = size_t(row) * rowSize;
        for (next = std::max(next, begin / kHashedBlock);
             next * kHashedBlock < begin + rowSize; ++next)
            file(next);
    }
}

/// Has the next run run op step \p op whatever its keys say.
void
SeedOp(Baked *B, uint32_t op)
{
    const auto at =
        std::lower_bound(B->repinSeeds.begin(), B->repinSeeds.end(), op);
    if (at == B->repinSeeds.end() || *at != op)
        B->repinSeeds.insert(at, op);
}

/// The vertex group of \p revision that point \p point is of.
size_t
GroupOf(const Revision &revision, int point)
{
    const auto &chunks = revision.chunks;
    const auto after = std::upper_bound(
        chunks.begin(), chunks.end(), point,
        [](int p, const auto &chunk) { return p < chunk.begin; });
    return size_t(after - chunks.begin()) - 1;
}

/// The points whose rows \p repin changes, of the size they have.
std::vector<int>
DifferingRows(const Revision &revision, const RigExecBakedRepin &repin)
{
    const size_t size = size_t(repin.elementSize);
    const auto differs = [size](const auto &a, const auto &b, size_t at) {
        return a.cdata() != b.cdata() &&
               std::memcmp(a.cdata() + at, b.cdata() + at,
                           size * sizeof(*a.cdata())) != 0;
    };
    std::vector<int> rows;
    for (size_t at = 0; at < repin.weights.size(); at += size)
        if (differs(repin.weights, revision.opSkinWeights, at) ||
            differs(repin.indices, revision.partitionIndices, at))
            rows.push_back(int(at / size));
    return rows;
}

/// Has \p node read \p revision's indices, each into its vertex group's key,
/// where the points \p rows and the groups \p grown flags changed, or \p all
/// of them.
bool
ReplaceLocalIndices(Baked *B, const Revision &revision, RigExecNodeId node,
                    const std::vector<int> &rows,
                    const std::vector<char> &grown, bool all,
                    RigExecBakedReplacedValues *replaced)
{
    const eval::OpStepLayout &layout = B->opProgram->layout;
    if (!B->patchedSkins)
        B->patchedSkins = std::make_shared<RigExecBakedPatchedSkins>();
    RigExecPatchedArray<int> &local = B->patchedSkins->local[node];
    // The buffer stands for what the op reads, or it is of no use.
    const uint32_t at = ConstantOf(layout, node, rigExecOps::SkinIndices());
    const auto standing = replaced->constants.find(at);
    const bool ours = standing != replaced->constants.end() &&
                      !local.Get().empty() &&
                      static_cast<const rigExecStd::RigExecArray<int32_t> *>(
                          standing->second->Value())
                              ->Data() == local.Get().cdata();
    if (all || !ours) {
        const std::vector<int32_t> made =
            RigExecBakedSkinGroupIndices(revision);
        local.Reset(VtIntArray(made.begin(), made.end()));
        return ReplaceConstant(layout, node, rigExecOps::SkinIndices(),
                               local.Get(), replaced);
    }
    std::vector<int> points;
    for (size_t g = 0; g < grown.size(); ++g)
        for (int p = revision.chunks[g].begin;
             grown[g] && p < revision.chunks[g].end; ++p)
            points.push_back(p);
    for (const int row : rows)
        if (!grown[GroupOf(revision, row)])
            points.push_back(row);
    const size_t size = size_t(revision.partitionElementSize);
    std::vector<int> values;
    values.reserve(points.size() * size);
    for (const int point : points) {
        const std::vector<int> &key =
            revision.chunks[GroupOf(revision, point)].key;
        for (size_t k = 0; k < size; ++k) {
            const int joint =
                revision.partitionIndices.cdata()[size_t(point) * size + k];
            const auto found = std::lower_bound(key.begin(), key.end(), joint);
            values.push_back(found != key.end() && *found == joint
                                 ? int(found - key.begin())
                                 : -1);
        }
    }
    return ReplaceConstant(layout, node, rigExecOps::SkinIndices(),
                           local.Patch(points, size, values.data()), replaced);
}

/// Checks, for the cone verifier, that what an edit wrote row by row is what
/// the whole arrays make: the verifier reruns the ops over it.
void
VerifySkin(const Baked &B, const Revision &revision, RigExecNodeId node,
           const RigExecBakedReplacedValues &replaced)
{
    const auto reads = [&](const RigExecPortHandle &port, const auto &array) {
        using T = std::decay_t<decltype(*array.begin())>;
        const auto found = replaced.constants.find(
            ConstantOf(B.opProgram->layout, node, port));
        if (found == replaced.constants.end())
            return true;
        const auto &held = *static_cast<const rigExecStd::RigExecArray<T> *>(
            found->second->Value());
        return held.Size() == array.size() &&
               (array.empty() || std::memcmp(held.Data(), &*array.begin(),
                                             array.size() * sizeof(T)) == 0);
    };
    TF_VERIFY(reads(rigExecOps::SkinWeights(), revision.opSkinWeights),
              "%s reads other weights than it holds",
              revision.moverPath.GetText());
    TF_VERIFY(reads(rigExecOps::SkinIndices(),
                    RigExecBakedSkinGroupIndices(revision)),
              "%s reads other indices than it holds",
              revision.moverPath.GetText());
}

bool
ApplySkin(Baked *B, const RigExecBakedRepin &repin,
          RigExecBakedReplacedValues *replaced)
{
    Revision &revision = B->chains[size_t(repin.owner.chain)]
                             .revisions[size_t(repin.owner.revision)];
    const int id =
        B->chainRevisionBegin[size_t(repin.owner.chain)] + repin.owner.revision;
    const eval::OpStepLayout &layout = B->opProgram->layout;
    const RigExecNodeId node = NodeOf(*B, id, rigExecOps::Skin());
    if (node == kRigExecInvalidIndex ||
        layout.chainOf[node] == kRigExecInvalidIndex ||
        !ReplaceConstant(layout, node, rigExecOps::SkinWeights(), repin.weights,
                         replaced))
        return false;
    const size_t size = size_t(repin.elementSize);
    const bool resized = repin.elementSize != revision.partitionElementSize;
    std::vector<int> differing;
    if (!repin.byRows && !resized)
        differing = DifferingRows(revision, repin);
    const std::vector<int> &rows = repin.byRows ? repin.rows : differing;
    const std::vector<int> *named = resized ? nullptr : &rows;
    FilePart(repin.owner, 0, revision.opSkinWeights, 0, repin.weights, 0,
             replaced, named, size);
    FilePart(repin.owner, 1, revision.partitionIndices,
             uint64_t(revision.partitionElementSize), repin.indices,
             uint64_t(repin.elementSize), replaced, named, size);
    const bool moved =
        resized || std::any_of(rows.begin(), rows.end(), [&](int row) {
            const size_t at = size_t(row) * size;
            return std::memcmp(repin.indices.cdata() + at,
                               revision.partitionIndices.cdata() + at,
                               size * sizeof(int)) != 0;
        });
    if (resized) {
        revision.partitionElementSize = repin.elementSize;
        replaced->elementSizes[node] = repin.elementSize;
    }
    revision.partitionIndices = repin.indices;
    revision.opSkinWeights = repin.weights;
    if (repin.rounded)
        B->roundedSkins.emplace(revision.moverPath, revision.binding.target);
    std::vector<char> grown(revision.chunks.size(), resized ? 1 : 0);
    if (!repin.influences.empty()) {
        std::vector<NewRead> reads;
        if (!PlanReads(*B, node, repin.influences, &reads) ||
            (!reads.empty() && !RigExecBakedAddReads(B, reads)))
            return false;
        for (const auto &[group, joint] : repin.influences) {
            InsertSorted(&revision.chunks[size_t(group)].key, joint);
            grown[size_t(group)] = 1;
        }
        const std::vector<int32_t> table = RigExecBakedSkinGroupTable(revision);
        if (!ReplaceConstant(layout, node, rigExecOps::SkinGroups(),
                             VtIntArray(table.begin(), table.end()), replaced))
            return false;
    }
    if (moved &&
        !ReplaceLocalIndices(B, revision, node, rows, grown, resized, replaced))
        return false;
    // Build's record of the layout, which nothing but the shadow check
    // compares; it describes the replaced arrays no more.
    revision.partitionTopology.reset();
    const auto &decl = revision.leaves.decl;
    RigExecBakedMarkPath(B, LeafPath(revision, decl.Role(Role::JointWeights)));
    RigExecBakedMarkPath(B, LeafPath(revision, decl.Role(Role::JointIndices)));
    RigExecBakedMarkPath(B, LeafPath(revision, decl.Role(Role::ElementSize)));
    replaced->nodes.insert(node);
    // A vertex group that no row moved in stands as it is.
    for (const int row : rows)
        grown[GroupOf(revision, row)] = 1;
    RigExecBakedSeedGroups(B, node, grown);
    if (RigExecBakedVerifyConesRequested())
        VerifySkin(*B, revision, node, *replaced);
    return true;
}

bool
ApplyBlend(Baked *B, const RigExecBakedRepin &repin,
           RigExecBakedReplacedValues *replaced)
{
    Baked::GeomChain &chain = B->chains[size_t(repin.owner.chain)];
    Revision &revision = chain.revisions[size_t(repin.owner.revision)];
    const size_t c = size_t(repin.owner.channel);
    const int s = RigExecBakedOpSampleOf(revision, int(c), repin.owner.sample);
    const int id =
        B->chainRevisionBegin[size_t(repin.owner.chain)] + repin.owner.revision;
    const RigExecNodeId node = NodeOf(*B, id, rigExecOps::BlendShape());
    if (s < 0 || node == kRigExecInvalidIndex ||
        B->opProgram->layout.chainOf[node] == kRigExecInvalidIndex)
        return false;
    // The other samples keep the layouts the last payload held.
    const auto held = replaced->blends.find(node);
    auto payload = std::make_shared<rigExecOps::BlendShapePayload>(
        held != replaced->blends.end() ? *held->second
                                       : RigExecBakedBlendPayload(revision));
    auto &sample =
        revision.blendChannels[c].samples[size_t(repin.owner.sample)];
    if (!repin.layout) {
        // A dense sample moves every point, before and after.
        VtVec3fArray &standing = revision.opBlendSamples[c][size_t(s)].points;
        FilePart(repin.owner, 0, standing, 0, repin.points, 0, replaced);
        std::memcpy(payload->channels[c].samples[size_t(s)].points.data(),
                    repin.points.cdata(),
                    repin.points.size() * sizeof(GfVec3f));
        replaced->blends[node] = std::move(payload);
        replaced->nodes.insert(node);
        standing = repin.points;
        RigExecBakedMarkPath(B, LeafPath(revision, sample.pointsLeaf));
        RigExecBakedSeedChain(B, B->opProgram->layout.chainOf[node]);
        return true;
    }
    payload->channels[c].samples[size_t(s)].layout =
        RigExecBakedOpBlendLayout(*repin.layout);
    replaced->blends[node] = std::move(payload);
    replaced->nodes.insert(node);
    const RigExecBlendSampleLayout &standing =
        *revision.opBlendSamples[c][size_t(s)].layout;
    FilePart(repin.owner, 0, standing.offsets, 0, repin.layout->offsets, 0,
             replaced);
    FilePart(repin.owner, 1, standing.indices, 0, repin.layout->indices, 0,
             replaced);
    // The vertex groups the sample moved a point of, or does now.
    const std::vector<int> &bounds = chain.groupBounds;
    std::vector<char> moved(bounds.size() - 1, 0);
    const auto touch = [&bounds](const RigExecBlendSampleLayout &layout,
                                 std::vector<char> *groups) {
        if (layout.indices.empty() && !layout.offsets.empty())
            std::fill(groups->begin(), groups->end(), 1);
        for (const int i : layout.indices)
            (*groups)[size_t(std::upper_bound(bounds.begin(), bounds.end(), i) -
                             bounds.begin() - 1)] = 1;
    };
    touch(standing, &moved);
    touch(*repin.layout, &moved);
    revision.opBlendSamples[c][size_t(s)].layout = repin.layout;
    sample.layout = repin.layout;
    RigExecBakedMarkPath(B, LeafPath(revision, sample.offsetsLeaf));
    RigExecBakedMarkPath(B, LeafPath(revision, sample.indicesLeaf));
    // The vertex groups the channel's weight reruns, and each group's key.
    if (!revision.opWhole) {
        std::vector<char> touches(bounds.size() - 1, 0);
        for (const auto &other : revision.opBlendSamples[c]) {
            if (!other.layout || other.layout->indices.empty()) {
                std::fill(touches.begin(), touches.end(), 1);
                break;
            }
            for (const int i : other.layout->indices)
                touches[size_t(
                    std::upper_bound(bounds.begin(), bounds.end(), i) -
                    bounds.begin() - 1)] = 1;
        }
        std::vector<uint32_t> &reached = revision.blendChannelGroups[c];
        reached.clear();
        for (size_t g = 0; g < touches.size(); ++g) {
            std::vector<int> &key = revision.chunks[g].key;
            const auto at = std::lower_bound(key.begin(), key.end(), int(c));
            const bool keyed = at != key.end() && *at == int(c);
            if (touches[g])
                reached.push_back(uint32_t(g));
            if (touches[g] && !keyed)
                key.insert(at, int(c));
            else if (!touches[g] && keyed)
                key.erase(at);
        }
    }
    RigExecBakedSeedGroups(B, node, moved);
    return true;
}

bool
ApplyWeight(Baked *B, const RigExecBakedRepin &repin,
            RigExecBakedReplacedValues *replaced)
{
    const int object = repin.owner.revision;
    FilePart(repin.owner, 0, B->weightObjects[size_t(object)].values, 0,
             repin.weights, 0, replaced);
    const auto put = [&repin](auto *holder, bool list) {
        holder->values.assign(repin.weights.cbegin(), repin.weights.cend());
        if (list)
            holder->indices.assign(repin.indices.cbegin(),
                                   repin.indices.cend());
    };
    // Held edits place values alone.
    const bool list = !repin.indices.empty();
    if (list)
        FilePart(repin.owner, 1, B->weightObjects[size_t(object)].indices, 0,
                 repin.indices, 0, replaced);
    put(&B->weightObjects[size_t(object)], list);
    if (size_t(object) < B->weightProgram.size())
        put(&B->weightProgram[size_t(object)], list);
    // Every op weighing the object: its packet, and its node in each field.
    for (size_t i = 0; i < B->steps.size(); ++i) {
        const RigExecBakedStep &step = B->steps[i];
        if (step.kind != RigExecBakedStepKind::OpNode || step.object < 0 ||
            size_t(step.object) >= B->opNodeOrigins.size())
            continue;
        const RigExecBakedOpOrigin &origin =
            B->opNodeOrigins[size_t(step.object)];
        const bool packet = origin.family == RigExecBakedOpFamily::WeightPacket;
        const bool field = origin.family == RigExecBakedOpFamily::WeightField;
        if ((packet && origin.object == object) ||
            (field && B->weightFields[size_t(origin.object)]
                              .nodeObjects[size_t(origin.part)] == object))
            SeedOp(B, uint32_t(i));
    }
    return true;
}

} // namespace

bool
RigExecBakedWeightsReach(const Baked &B, int object, const float *values,
                         size_t count, const int *indices)
{
    for (const auto &chain : B.chains)
        for (const Revision &revision : chain.revisions) {
            const std::vector<char> &written = revision.groupWritten;
            if (revision.weightObject != object ||
                std::find(written.begin(), written.end(), 0) == written.end())
                continue;
            for (size_t k = 0; k < count; ++k) {
                if (values[k] == 0.0f)
                    continue;
                const int point = indices ? indices[k] : int(k);
                const auto &bounds = chain.groupBounds;
                const size_t after = size_t(
                    std::upper_bound(bounds.begin(), bounds.end(), point) -
                    bounds.begin());
                if (!after || after > written.size() || !written[after - 1])
                    return false;
            }
        }
    return true;
}

bool
RigExecBakedJudgeSkinRows(const Baked &B, const std::vector<int> &points,
                          const std::vector<int> &indices,
                          RigExecBakedRepin *repin)
{
    const Pinned &owner = repin->owner;
    const Revision &revision = RevisionOf(B, owner);
    const size_t size = size_t(repin->elementSize);
    std::set<std::pair<int, int>> added;
    for (size_t k = 0; k < points.size(); ++k) {
        const size_t group = GroupOf(revision, points[k]);
        const std::vector<int> &key = revision.chunks[group].key;
        for (size_t i = k * size; i < (k + 1) * size; ++i) {
            if (indices[i] < 0 ||
                size_t(indices[i]) >= revision.influenceSlots.size())
                return false;
            if (!std::binary_search(key.begin(), key.end(), indices[i]))
                added.insert({int(group), indices[i]});
        }
    }
    repin->influences.assign(added.begin(), added.end());
    std::vector<NewRead> reads;
    return added.empty() ||
           PlanReads(B,
                     NodeOf(B,
                            B.chainRevisionBegin[size_t(owner.chain)] +
                                owner.revision,
                            rigExecOps::Skin()),
                     repin->influences, &reads);
}

bool
RigExecBakedJudgeSkin(const Baked &B, RigExecBakedRepin *repin)
{
    const Pinned &owner = repin->owner;
    const Revision &revision = RevisionOf(B, owner);
    const int size = repin->elementSize;
    const VtIntArray &held = revision.partitionIndices;
    // One notice is classified more than once before it is applied: the
    // arrays judged last are not scanned again.
    RigExecBakedJudgedSkin &judged = B.judgedSkin;
    if (judged.owner == owner && judged.size == size &&
        judged.held.IsIdentical(held) &&
        judged.weights.IsIdentical(repin->weights) &&
        judged.indices.IsIdentical(repin->indices)) {
        if (judged.sameIndices)
            repin->indices = held;
        repin->influences = judged.influences;
        return judged.ok;
    }
    judged = {owner,          size, held,  repin->weights,
              repin->indices, {},   false, false};
    const size_t points =
        held.size() /
        std::max(size_t(revision.partitionElementSize), size_t(1));
    if (size < 1 || repin->indices.size() != points * size_t(size) ||
        repin->weights.size() != repin->indices.size() ||
        !WeightsUsable(repin->weights.cdata(), repin->weights.size()))
        return false;
    judged.sameIndices = size == revision.partitionElementSize &&
                         (repin->indices.IsIdentical(held) ||
                          std::memcmp(held.cdata(), repin->indices.cdata(),
                                      held.size() * sizeof(int)) == 0);
    if (judged.sameIndices)
        repin->indices = held;
    std::vector<NewRead> reads;
    judged.ok = judged.sameIndices ||
                (NewInfluences(revision, repin->indices, size_t(size),
                               &judged.influences) &&
                 (judged.influences.empty() ||
                  PlanReads(B,
                            NodeOf(B,
                                   B.chainRevisionBegin[size_t(owner.chain)] +
                                       owner.revision,
                                   rigExecOps::Skin()),
                            judged.influences, &reads)));
    repin->influences = judged.influences;
    return judged.ok;
}

int
RigExecBakedOpSampleOf(const Revision &revision, int channel, int sample)
{
    int flat = sample;
    for (int c = 0; c < channel; ++c)
        flat += int(revision.blendChannels[size_t(c)].samples.size());
    const auto &samples = revision.opBlendSamples[size_t(channel)];
    for (size_t s = 0; s < samples.size(); ++s)
        if (samples[s].flat == flat)
            return int(s);
    return -1;
}

void
RigExecBakedMarkPath(Baked *B, const SdfPath &path)
{
    const auto found = B->leafByPath.find(path);
    if (found != B->leafByPath.end())
        for (const uint32_t id : found->second)
            RigExecBakedMarkLeaf(B, id);
}

std::vector<int32_t>
RigExecBakedSkinGroupTable(const Revision &revision)
{
    const auto &chunks = revision.chunks;
    std::vector<int32_t> table = {int32_t(chunks.size())};
    for (const auto &chunk : chunks)
        table.push_back(chunk.begin);
    table.push_back(chunks.empty() ? 0 : chunks.back().end);
    int32_t offset = 0;
    for (const auto &chunk : chunks) {
        table.push_back(offset);
        offset += int32_t(chunk.key.size());
    }
    table.push_back(offset);
    for (const auto &chunk : chunks)
        table.insert(table.end(), chunk.key.begin(), chunk.key.end());
    return table;
}

std::vector<int32_t>
RigExecBakedSkinGroupIndices(const Revision &revision)
{
    std::vector<int32_t> local(revision.partitionIndices.cbegin(),
                               revision.partitionIndices.cend());
    const size_t e = size_t(revision.partitionElementSize);
    std::vector<int32_t> at(revision.influenceSlots.size(), -1);
    for (const auto &chunk : revision.chunks) {
        for (size_t k = 0; k < chunk.key.size(); ++k)
            at[size_t(chunk.key[k])] = int32_t(k);
        const size_t end = std::min(size_t(chunk.end) * e, local.size());
        for (size_t i = size_t(chunk.begin) * e; i < end; ++i)
            local[i] = local[i] >= 0 && size_t(local[i]) < at.size()
                           ? at[size_t(local[i])]
                           : -1;
        for (const int joint : chunk.key)
            at[size_t(joint)] = -1;
    }
    return local;
}

std::shared_ptr<const rigExecOps::BlendShapeLayout>
RigExecBakedOpBlendLayout(const RigExecBlendSampleLayout &layout)
{
    static_assert(sizeof(rigExecStd::Vec3f) == sizeof(GfVec3f),
                  "blend offsets copy as bytes");
    auto shape = std::make_shared<rigExecOps::BlendShapeLayout>();
    shape->offsets.resize(layout.offsets.size());
    if (!layout.offsets.empty())
        std::memcpy(shape->offsets.data(), layout.offsets.data(),
                    layout.offsets.size() * sizeof(GfVec3f));
    shape->indices = layout.indices;
    shape->pointCount = layout.pointCount;
    shape->valid = layout.valid;
    return shape;
}

rigExecOps::BlendShapePayload
RigExecBakedBlendPayload(const Revision &revision)
{
    rigExecOps::BlendShapePayload payload;
    payload.channels.resize(revision.opBlendSamples.size());
    for (size_t ch = 0; ch < revision.opBlendSamples.size(); ++ch)
        for (const auto &held : revision.opBlendSamples[ch]) {
            rigExecOps::BlendShapeSample sample;
            sample.activation = held.activation;
            sample.target = held.target;
            sample.sparse = held.sparse;
            if (held.layout) {
                sample.layout = RigExecBakedOpBlendLayout(*held.layout);
            } else if (held.sparse < 0) {
                sample.points.resize(held.points.size());
                if (!held.points.empty())
                    std::memcpy(sample.points.data(), held.points.cdata(),
                                held.points.size() * sizeof(GfVec3f));
            }
            payload.channels[ch].samples.push_back(std::move(sample));
        }
    payload.surfaceFrame = revision.opBlendSurfaceFrame;
    return payload;
}

void
RigExecBakedIndexPinnedValues(Baked *program)
{
    Baked &B = *program;
    B.pinnedValues.clear();
    if (!B.stage || !B.opProgram || !B.opState)
        return;
    struct Candidate {
        SdfPath path;
        Pinned owner;
        int leaf = -1;
    };
    std::vector<Candidate> candidates;
    std::map<SdfPath, std::set<std::pair<int, int>>> owned;
    const auto add = [&](const Pinned &owner, const Revision &revision, int k) {
        const SdfPath path = LeafPath(revision, k);
        candidates.push_back({path, owner, k});
        owned[path].insert({owner.chain, owner.revision});
    };
    // Gathered once: a rig has many revisions, and far more nodes.
    std::vector<std::vector<RigExecNodeId>> nodesOf;
    const std::vector<int> &nodes = B.opProgram->nodeRevision;
    for (size_t n = 0; n < nodes.size(); ++n)
        if (nodes[n] >= 0) {
            if (size_t(nodes[n]) >= nodesOf.size())
                nodesOf.resize(size_t(nodes[n]) + 1);
            nodesOf[size_t(nodes[n])].push_back(RigExecNodeId(n));
        }
    for (size_t c = 0; c < B.chains.size(); ++c)
        for (size_t r = 0; r < B.chains[c].revisions.size(); ++r) {
            const Revision &revision = B.chains[c].revisions[r];
            Pinned owner;
            owner.chain = int(c);
            owner.revision = int(r);
            const int id = B.chainRevisionBegin[c] + int(r);
            const auto placed = [&](const RigExecOpHandle &op) {
                if (size_t(id) >= nodesOf.size())
                    return false;
                for (const RigExecNodeId node : nodesOf[size_t(id)])
                    if (RigExecBakedOpNodeRuns(B, uint32_t(node), op))
                        return B.opProgram->layout.chainOf[node] !=
                               kRigExecInvalidIndex;
                return false;
            };
            if (revision.opSkin && !revision.opWhole &&
                placed(rigExecOps::Skin())) {
                owner.kind = Pinned::Kind::Skin;
                for (const Role role : {Role::JointWeights, Role::JointIndices,
                                        Role::ElementSize})
                    add(owner, revision, revision.leaves.decl.Role(role));
            }
            if (!revision.blendChunked || !placed(rigExecOps::BlendShape()))
                continue;
            owner.kind = Pinned::Kind::BlendSample;
            for (size_t h = 0; h < revision.blendChannels.size(); ++h)
                for (size_t s = 0; s < revision.blendChannels[h].samples.size();
                     ++s) {
                    const int at =
                        RigExecBakedOpSampleOf(revision, int(h), int(s));
                    if (at < 0)
                        continue;
                    const auto &op = revision.opBlendSamples[h][size_t(at)];
                    owner.channel = int(h);
                    owner.sample = int(s);
                    const auto &sample = revision.blendChannels[h].samples[s];
                    if (op.sparse < 0 && op.target < 0 && !op.layout)
                        add(owner, revision, sample.pointsLeaf);
                    if (!op.layout)
                        continue;
                    add(owner, revision, sample.offsetsLeaf);
                    add(owner, revision, sample.indicesLeaf);
                }
        }
    for (size_t i = 0; i < B.weightObjects.size(); ++i) {
        if (B.weightObjects[i].fieldKind != eval::kWeightKindStatic ||
            B.weightObjects[i].values.empty())
            continue;
        Pinned owner;
        owner.kind = Pinned::Kind::StaticWeight;
        owner.revision = int(i);
        for (const TfToken *name : {&_values, &_indices})
            candidates.push_back(
                {B.weightObjects[i].path.AppendProperty(*name), owner, -1});
    }
    // A property some reader folds another way is no candidate for any.
    std::set<SdfPath> refused;
    for (const Candidate &candidate : candidates)
        if (!OnlyRead(B, candidate.path, owned[candidate.path], candidate.leaf))
            refused.insert(candidate.path);
    for (const Candidate &candidate : candidates)
        if (!refused.count(candidate.path))
            B.pinnedValues[candidate.path].push_back(candidate.owner);
}

bool
RigExecBakedDecideRepins(const Baked &B,
                         const UsdNotice::ObjectsChanged &notice,
                         std::set<SdfPath> *taken,
                         std::vector<RigExecBakedRepin> *repins)
{
    taken->clear();
    if (B.pinnedValues.empty() || !B.stage)
        return false;
    std::vector<Pinned> owners;
    const auto take = [&](const SdfPath &path, bool resynced) {
        const auto found = B.pinnedValues.find(path);
        if (found == B.pinnedValues.end())
            return true;
        if (!OnlyValue(notice.GetChangedFields(path), resynced))
            return false;
        taken->insert(path);
        for (const Pinned &owner : found->second)
            if (std::find(owners.begin(), owners.end(), owner) == owners.end())
                owners.push_back(owner);
        return true;
    };
    bool ok = true;
    for (const SdfPath &path : notice.GetResyncedPaths())
        ok = ok && take(path, true);
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths())
        ok = ok && take(path, false);
    std::vector<RigExecBakedRepin> decided;
    for (const Pinned &owner : owners) {
        if (!ok)
            break;
        decided.emplace_back();
        decided.back().owner = owner;
        ok = owner.kind == Pinned::Kind::Skin
                 ? DecideSkin(B, owner, &decided.back())
             : owner.kind == Pinned::Kind::BlendSample
                 ? DecideBlend(B, owner, &decided.back())
                 : DecideWeight(B, owner, &decided.back());
    }
    if (!ok)
        taken->clear();
    if (taken->empty())
        return false;
    if (repins)
        *repins = std::move(decided);
    return true;
}

bool
RigExecBakedApplyRepins(Baked *program,
                        const std::vector<RigExecBakedRepin> &repins)
{
    Baked &B = *program;
    // Clones share what is replaced already, so an edit makes a new table.
    auto replaced =
        B.replacedValues
            ? std::make_shared<RigExecBakedReplacedValues>(*B.replacedValues)
            : std::make_shared<RigExecBakedReplacedValues>();
    bool ok = true;
    for (const RigExecBakedRepin &repin : repins)
        ok = ok && (repin.owner.kind == Pinned::Kind::Skin
                        ? ApplySkin(&B, repin, replaced.get())
                    : repin.owner.kind == Pinned::Kind::BlendSample
                        ? ApplyBlend(&B, repin, replaced.get())
                        : ApplyWeight(&B, repin, replaced.get()));
    B.heldOwed = B.held != nullptr;
    const auto before = B.replacedValues;
    B.replacedValues = replaced;
    // A frozen snapshot taken before now owes the edit.
    ++B.valueEditSerial;
    B.anyEdited = true;
    ok = ok && RigExecBakedBindRepins(B, B.opState->run.get(), before.get());
    if (!ok)
        replaced->before = before;
    return ok;
}

void
RigExecBakedSeedChain(Baked *B, uint32_t chain)
{
    ++B->opState->versions[B->opProgram->layout.PlanSlot(chain)];
    for (size_t i = 0; i < B->steps.size(); ++i)
        if (B->steps[i].kind == RigExecBakedStepKind::OpChainHead &&
            B->steps[i].object == int(chain))
            SeedOp(B, uint32_t(i));
}

void
RigExecBakedSeedGroups(Baked *B, RigExecNodeId node,
                       const std::vector<char> &groups)
{
    const eval::OpStepLayout &layout = B->opProgram->layout;
    const uint32_t chain = layout.chainOf[node];
    const RigExecChainDesc &desc = layout.chainDescs[chain];
    const size_t count = layout.chains[chain].Groups();
    const size_t member =
        size_t(std::find(desc.members.begin(), desc.members.end(), node) -
               desc.members.begin());
    const size_t segment = desc.segments[member];
    for (size_t i = 0; i < B->steps.size(); ++i) {
        const RigExecBakedStep &step = B->steps[i];
        if (step.object != int(chain))
            continue;
        if (step.kind == RigExecBakedStepKind::OpChainHead ||
            (step.kind == RigExecBakedStepKind::OpChainRange &&
             size_t(step.part) / count == segment &&
             (desc.whole[segment] ||
              size_t(step.part) % count >= groups.size() ||
              groups[size_t(step.part) % count])))
            SeedOp(B, uint32_t(i));
    }
}

void
RigExecBakedSeedStep(Baked *B, uint32_t step)
{
    if (step < B->sourceWatch.exact.size())
        B->sourceWatch.exact[step] = 0;
    B->sourceWatch.standingStale = true;
    SeedOp(B, step);
}

bool
RigExecBakedBindRepins(const Baked &B, RigExecRunState *run,
                       const RigExecBakedReplacedValues *bound)
{
    if (!B.replacedValues || !B.opProgram)
        return true;
    const eval::OpStepLayout &layout = B.opProgram->layout;
    static const RigExecBakedReplacedValues none;
    const RigExecBakedReplacedValues &old = bound ? *bound : none;
    const auto stands = [](const auto &held, const auto &key,
                           const auto &value) {
        const auto found = held.find(key);
        return found != held.end() && found->second == value;
    };
    bool ok = true;
    // The nodes that owe a check: all of them on a run bound anew.
    std::set<RigExecNodeId> nodes;
    if (!bound)
        nodes = B.replacedValues->nodes;
    for (const auto &[at, value] : B.replacedValues->constants) {
        if (stands(old.constants, at, value))
            continue;
        ok = run->PointInput(RigExecInputId{layout.constantIds[at]},
                             value->Value()) &&
             ok;
        nodes.insert(layout.constants[at].node);
    }
    // These check their node themselves.
    for (const auto &[node, payload] : B.replacedValues->blends)
        ok = (stands(old.blends, node, payload) ||
              run->SetPayload(node, payload.get())) &&
             ok;
    for (const auto &[node, size] : B.replacedValues->elementSizes)
        ok = (stands(old.elementSizes, node, size) ||
              run->SetPayloadField(node, "elementSize", &size)) &&
             ok;
    for (const auto &[node, op] : B.replacedValues->mathOps)
        ok = (stands(old.mathOps, node, op) ||
              run->SetPayloadField(node, "op", &op)) &&
             ok;
    for (const RigExecNodeId node : nodes)
        ok = run->RevalidateNode(node) && ok;
    return ok;
}

} // namespace rigExec
