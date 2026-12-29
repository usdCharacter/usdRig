#include "rigExec/internal/bakedSplice.h"

#include "rigExec/internal/bakedSpliceDrives.h"

#include "rigExec/internal/bakedGeometryShared.h"
#include "rigExec/internal/bakedGraphEdits.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/bakedSpliceChains.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExecBuiltins/builtins.h"
#include "rigExecEvalCore/opSteps.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <atomic>
#include <map>
#include <memory>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Revision = Baked::GeomRevision;
using Channel = RigExecBakedGeomBlendChannel;
using Domain = RigExecBakedSlotDomain;

const TfToken kReadPhase(RigExecReadPhaseMetadataName);
const TfToken kInputElement(RigExecInputElementMetadataName);

/// One splice judged against the program: what it keeps and what it bakes.
struct Plan {
    const RigExecBakedBlendSplice *splice = nullptr;
    int id = -1;
    RigExecNodeId node = kRigExecInvalidIndex;
    /// The host input listing the channel weights.
    uint32_t weights = 0;
    /// The step that looks the revision's inputs up.
    uint32_t head = 0;
    /// Per shape to have: the channel it has now, or -1 for one in `made`.
    std::vector<int> from;
    std::vector<Channel> made;
};

std::vector<int>
LeavesOf(const Channel &channel)
{
    std::vector<int> leaves = {channel.weightHeldLeaf, channel.weightLeaf};
    for (const auto &sample : channel.samples)
        leaves.insert(leaves.end(), {sample.activationLeaf, sample.pointsLeaf,
                                     sample.offsetsLeaf, sample.indicesLeaf});
    leaves.erase(std::remove(leaves.begin(), leaves.end(), -1), leaves.end());
    return leaves;
}

bool
Dense(const std::vector<Channel> &channels)
{
    for (const Channel &channel : channels)
        for (const auto &sample : channel.samples)
            if (sample.blendShape.IsEmpty())
                return true;
    return false;
}

bool
SameSamples(const RigExecRevisionBinding &a, const RigExecRevisionBinding &b,
            const SdfPath &input)
{
    const auto of = [&input](const RigExecRevisionBinding &binding) {
        const auto found = binding.blendSamples.find(input);
        return found == binding.blendSamples.end()
                   ? std::vector<RigExecBlendSampleBinding>()
                   : found->second;
    };
    return of(a) == of(b);
}

/// Whether a property chain writes \p path or a phased record hands it on. A
/// read meeting such is a walk Build binds with the chains.
bool
Produced(const Baked &B, const SdfPath &path)
{
    // A few are asked about: walking them all costs less than filing them.
    return std::any_of(B.propertyChains.begin(), B.propertyChains.end(),
                       [&path](const RigExecBakedPropertyChain &chain) {
                           return chain.target == path;
                       }) ||
           std::any_of(B.propertyRecords.begin(), B.propertyRecords.end(),
                       [&path](const RigExecBakedPropertyRecord &record) {
                           return record.consumer == path;
                       }) ||
           std::any_of(
               B.chains.begin(), B.chains.end(),
               [&path](const Baked::GeomChain &c) { return c.target == path; });
}

/// Whether a read from \p attribute is a plain one, whatever it is
/// connected to.
bool
PlainRead(const Baked &B, UsdAttribute attribute)
{
    std::set<SdfPath> visiting;
    while (attribute && visiting.insert(attribute.GetPath()).second) {
        if (Produced(B, attribute.GetPath()) ||
            attribute.HasAuthoredMetadata(kReadPhase) ||
            attribute.HasAuthoredMetadata(kInputElement))
            return false;
        SdfPathVector connections;
        if (attribute.HasAuthoredConnections())
            attribute.GetConnections(&connections);
        if (connections.size() != 1)
            break;
        attribute = attribute.GetStage()->GetAttributeAtPath(connections[0]);
        if (!attribute && Produced(B, connections[0]))
            return false;
    }
    return true;
}

/// Whether a chain of plain float math writes \p weight, which reads
/// nothing else: a combination's shape (bakedSpliceChains.h).
bool
ChainWritten(const Baked &B, const UsdAttribute &weight)
{
    if (!weight || weight.HasAuthoredConnections() ||
        weight.HasAuthoredMetadata(kReadPhase) ||
        weight.HasAuthoredMetadata(kInputElement))
        return false;
    for (const RigExecBakedPropertyChain &chain : B.propertyChains)
        if (!chain.spare && chain.target == weight.GetPath())
            return chain.arm == RigExecBakedPropertyChain::Arm::Float &&
                   chain.records.empty();
    return false;
}

/// Why channel \p channel cannot join a program in place, or null.
const char *
RefuseChannel(const Baked &B, const Channel &channel)
{
    if (!channel.weight)
        return "a shape has no weight";
    if (channel.samples.empty())
        return "a shape has no samples";
    if (ChainWritten(B, channel.weight)) {
        if (channel.poseWeight >= 0)
            return "a pose and a property chain drive a shape's weight";
    } else if (!PlainRead(B, channel.weight))
        return "a property chain drives a shape's weight";
    for (const auto &sample : channel.samples) {
        if (!sample.phase.IsBase())
            return "a sample reads its points at a phase";
        if (!PlainRead(B, sample.activation))
            return "a property chain drives a sample's activation";
        if (sample.blendShape.IsEmpty()) {
            if (!sample.points || sample.points.HasAuthoredConnections() ||
                Produced(B, sample.pointsPath))
                return "a sample's points are made elsewhere";
        } else if (!sample.shapeValid || sample.layoutRefused) {
            return "a sample names no plain BlendShape";
        } else {
            for (const SdfPath &path : channel.paths.rebuild)
                if (Produced(B, path))
                    return "a property chain writes a sample's offsets";
        }
    }
    return nullptr;
}

/// Judges \p splice, writing nothing.
const char *
Judge(const Baked &B, const RigExecBakedBlendSplice &splice, Plan *plan)
{
    if (!B.opProgram || !B.opState || !B.stage ||
        B.roleMode != RigExecBakedRoleMode::Live)
        return "the program holds no steps to edit";
    if (splice.chain < 0 || size_t(splice.chain) >= B.chains.size() ||
        size_t(splice.revision) >=
            B.chains[size_t(splice.chain)].revisions.size())
        return "the mover is no revision of the program";
    const Baked::GeomChain &chain = B.chains[size_t(splice.chain)];
    const Revision &revision = chain.revisions[size_t(splice.revision)];
    plan->splice = &splice;
    plan->id = B.chainRevisionBegin[size_t(splice.chain)] + splice.revision;
    if (chain.gpu)
        return "the device runs the chain";
    if (revision.op != RigExecRevisionOp::BlendShape ||
        !revision.blendChunked || revision.opBlendLiveActivations ||
        !revision.opBlendError.empty() || !revision.binding.phases.empty())
        return "the mover's shapes are not fixed";
    for (const auto &samples : revision.opBlendSamples)
        for (const auto &sample : samples)
            if (sample.target >= 0 || sample.sparse >= 0)
                return "a sample is looked up each frame";
    const auto &nodes = B.opProgram->nodeRevision;
    for (size_t n = 0; n < nodes.size(); ++n)
        if (nodes[n] == plan->id &&
            RigExecBakedOpNodeRuns(B, uint32_t(n), rigExecOps::BlendShape()))
            plan->node = RigExecNodeId(n);
    const eval::OpStepLayout &layout = B.opProgram->layout;
    if (plan->node == kRigExecInvalidIndex ||
        layout.chainOf[plan->node] == kRigExecInvalidIndex)
        return "the mover runs in no op chain";
    bool listed = false;
    for (const uint32_t i : layout.lookupsOf[plan->node])
        if (layout.hostInputs[i].port ==
            rigExecOps::BlendShapeWeights().Index()) {
            plan->weights = i;
            listed = eval::OpLookupKeyed(
                layout, layout.lookups[layout.hostInputs[i].object]);
        }
    bool headed = false;
    for (size_t i = 0; i < B.steps.size(); ++i)
        if (B.steps[i].kind == RigExecBakedStepKind::OpChainHead &&
            B.steps[i].object == int(layout.chainOf[plan->node])) {
            plan->head = uint32_t(i);
            headed = true;
        }
    if (!listed || !headed)
        return "the mover's weights are not listed";
    if (splice.binding.blendInputs.empty())
        return "the mover has no shapes left";
    std::vector<char> kept(revision.blendChannels.size(), 0);
    for (const SdfPath &input : splice.binding.blendInputs) {
        int from = -1;
        for (size_t c = 0; c < kept.size() && !splice.renewed.count(input); ++c)
            if (revision.binding.blendInputs[c] == input && !kept[c] &&
                SameSamples(revision.binding, splice.binding, input))
                from = int(c);
        if (from >= 0) {
            kept[size_t(from)] = 1;
        } else {
            plan->made.push_back(
                RigExecBakedBakeBlendChannel(B, splice.binding, input));
            if (const char *why = RefuseChannel(B, plan->made.back()))
                return why;
        }
        plan->from.push_back(from);
    }
    // Whether the op reads the base its dense samples are measured from is
    // wired, so the first dense sample and the last are a compile's.
    bool dense = Dense(plan->made);
    const RigExecBakedPathLeaves &leaves = revision.leaves;
    for (size_t c = 0; c < kept.size(); ++c) {
        if (kept[c]) {
            dense = dense || Dense({revision.blendChannels[c]});
            continue;
        }
        // A chain's final value is read again as it is bound (Apply); a
        // phased record's is Build's.
        for (const int k : LeavesOf(revision.blendChannels[c]))
            if (leaves.exactRecordIndices[size_t(k)] >= 0)
                return "a phased read drives a shape taken away";
    }
    if (dense != Dense(revision.blendChannels))
        return "the first dense sample came or the last went";
    return nullptr;
}

/// The step writing pose weight \p slot, or kRigExecInvalidIndex.
uint32_t
WriterOfPoseWeight(const Baked &B, int slot)
{
    for (size_t i = 0; i < B.steps.size(); ++i)
        for (const RigExecBakedSlotRange &range : B.steps[i].writes)
            if (range.domain == Domain::PoseWeight &&
                uint32_t(slot) >= range.begin && uint32_t(slot) < range.end)
                return uint32_t(i);
    return kRigExecInvalidIndex;
}

/// The pose weights the head of an op chain reads for its members' shapes.
std::set<int>
PoseWeightsOf(const Baked &B, uint32_t head)
{
    std::vector<int> members;
    RigExecBakedOpStepRevisions(B, B.steps[head], &members);
    std::set<int> slots;
    for (const int id : members) {
        const auto &[c, r] = B.revisionIndex[size_t(id)];
        for (const Channel &channel :
             B.chains[size_t(c)].revisions[size_t(r)].blendChannels)
            if (channel.poseWeight >= 0)
                slots.insert(channel.poseWeight);
    }
    return slots;
}

/// Makes room for \p count path leaves past the program's: the head leaves
/// are numbered after them and move up.
void
GrowPathLeaves(Baked *program, size_t count)
{
    Baked &B = *program;
    const size_t room =
        std::max({count, size_t(256), B.pathLeafRefs.size() / 8});
    const size_t headBase = B.leafRefs.size() + B.pathLeafRefs.size();
    for (auto &[path, ids] : B.leafByPath)
        for (uint32_t &id : ids)
            if (id >= headBase)
                id += uint32_t(room);
    for (auto *steps : {&B.steps, &B.excludedSteps})
        for (RigExecBakedStep &step : *steps)
            for (uint32_t &id : step.bindingLeaves)
                if (id >= headBase)
                    id += uint32_t(room);
    RigExecBakedPathLeafRef none;
    none.owner = RigExecBakedPathLeafOwner::None;
    // Taken from the back, so the lowest go first.
    for (size_t i = room; i-- > 0;)
        B.sparePathLeaves.push_back(uint32_t(B.pathLeafRefs.size() + i));
    B.pathLeafRefs.resize(B.pathLeafRefs.size() + room, none);
}

/// Files or unfiles leaf \p id under what key \p k of \p leaves can read.
void
FileLeaf(Baked *B, const RigExecBakedPathLeaves &leaves, int k, bool file)
{
    const uint32_t id = uint32_t(B->leafRefs.size()) + leaves.refs[size_t(k)];
    for (const SdfPath &hop : leaves.hops[size_t(k)]) {
        if (file) {
            B->leafByPath[hop].push_back(id);
            continue;
        }
        const auto found = B->leafByPath.find(hop);
        if (found == B->leafByPath.end())
            continue;
        auto &ids = found->second;
        ids.erase(std::remove(ids.begin(), ids.end(), id), ids.end());
        if (ids.empty())
            B->leafByPath.erase(found);
    }
}

/// Has the source watch wake step \p op for the path leaves \p refs, new to
/// the program, and the next run build that step's source key again.
void
Watch(Baked *B, uint32_t op, const std::vector<uint32_t> &refs)
{
    RigExecBakedSourceWatch &watch = B->sourceWatch;
    if (!watch.index)
        return;
    using Index = RigExecBakedSourceLeafIndex;
    if (!refs.empty() || watch.index->pathLeafRefs != B->pathLeafRefs.size()) {
        auto index = std::make_shared<Index>(*watch.index);
        const bool held = watch.values.size() == index->entries.size() &&
                          watch.words.size() == index->entries.size();
        index->pathLeafRefs = B->pathLeafRefs.size();
        for (const uint32_t ref : refs) {
            index->alwaysEntries.push_back(uint32_t(index->entries.size()));
            index->entries.push_back({Index::Kind::PathVersion, 0, ref});
            index->ops.push_back(op);
            index->begin.push_back(uint32_t(index->ops.size()));
        }
        if (held) {
            watch.values.resize(index->entries.size());
            watch.words.resize(index->entries.size(), 0);
        }
        watch.index = std::move(index);
    }
    if (op < watch.exact.size())
        watch.exact[op] = 0;
    watch.standingStale = true;
}

/// What the head of an op chain reads of the property chains.
struct HeadReads {
    std::vector<int> walks;
    /// With Build's repeats.
    std::vector<RigExecBakedSlotRange> reads;
    std::set<uint32_t> versions;
    std::set<RigExecBakedWatchedSource> sources;

    void Settle(const Baked &B, uint32_t head = 0)
    {
        versions.clear();
        for (const RigExecBakedSlotRange &range : reads)
            for (uint32_t v = range.begin; v < range.end; ++v)
                versions.insert(v);
        sources.clear();
        for (const int walk : walks) {
            const RigExecBakedReaderWalk &reader = B.readerWalks[size_t(walk)];
            for (const uint32_t leaf : reader.leaves)
                sources.insert({false, leaf, head});
            for (const uint32_t slot : reader.slots)
                sources.insert({true, slot, head});
        }
    }
};

HeadReads
HeadReadsOf(const Baked &B, uint32_t head)
{
    HeadReads held;
    held.walks = B.steps[head].readerWalks;
    for (const RigExecBakedSlotRange &range : B.steps[head].reads)
        if (range.domain == Domain::PropertyResult)
            held.reads.push_back(range);
    held.Settle(B, head);
    return held;
}

/// Has step \p head declare \p now where it declared \p before, as Build
/// would: the reads, the walks, and who a moved version or walk reaches.
void
PlaceHeadReads(Baked *program, uint32_t head, const HeadReads &before,
               HeadReads now)
{
    Baked &B = *program;
    now.Settle(B, head);
    RigExecBakedStep &step = B.steps[head];
    step.reads.erase(std::remove_if(step.reads.begin(), step.reads.end(),
                                    [](const RigExecBakedSlotRange &range) {
                                        return range.domain ==
                                               Domain::PropertyResult;
                                    }),
                     step.reads.end());
    step.reads.insert(step.reads.end(), now.reads.begin(), now.reads.end());
    step.readerWalks = now.walks;
    const auto take = [head](std::vector<int> *readers) {
        readers->erase(std::remove(readers->begin(), readers->end(), int(head)),
                       readers->end());
    };
    const auto put = [head](std::vector<int> *readers) {
        readers->insert(
            std::upper_bound(readers->begin(), readers->end(), int(head)),
            int(head));
    };
    RigExecBakedCones &cones = B.cones;
    for (const uint32_t version : before.versions)
        if (version < cones.headReaders.size())
            take(&cones.headReaders[version]);
    for (const RigExecBakedSlotRange &range : now.reads)
        for (uint32_t v = range.begin;
             v < range.end && v < cones.headReaders.size(); ++v)
            put(&cones.headReaders[v]);
    cones.walkReaders.resize(B.readerWalks.size());
    for (const int walk : before.walks)
        take(&cones.walkReaders[size_t(walk)]);
    for (const int walk : now.walks)
        put(&cones.walkReaders[size_t(walk)]);
    std::set<RigExecBakedWatchedSource> gained, lost;
    for (const auto &source : now.sources)
        if (!before.sources.count(source))
            gained.insert(source);
    for (const auto &source : before.sources)
        if (!now.sources.count(source))
            lost.insert(source);
    if (!gained.empty() || !lost.empty())
        RigExecBakedEditSourceWatch(&B, gained, lost);
    std::set<uint32_t> idle;
    for (const auto &source : lost)
        if (!source.slot)
            idle.insert(source.at);
    RigExecBakedUnfileIdleHeads(&B, idle);
}

/// The op programs kept for splices to write: one for the edit at hand, one a
/// snapshot of the last may still run.
constexpr size_t kSpareOps = 2;

std::shared_ptr<RigExecBakedOpProgram>
CopyOp(const Baked &B)
{
    auto op = std::make_shared<RigExecBakedOpProgram>(*B.opProgram);
    if (!op->stateOf)
        op->stateOf = B.opProgram;
    return op;
}

/// A copy of the op program to write: one a splice replaced that no clone runs
/// any more, of which only the lookups are not what they are now, or a new one.
std::shared_ptr<RigExecBakedOpProgram>
SpareOp(Baked *program)
{
    Baked &B = *program;
    const RigExecBakedOpProgram *made =
        B.opProgram->stateOf ? B.opProgram->stateOf.get() : B.opProgram.get();
    std::shared_ptr<RigExecBakedOpProgram> op;
    for (size_t i = 0; i < B.spareOps.size() && !op; ++i)
        if (B.spareOps[i].use_count() == 1 &&
            B.spareOps[i]->stateOf.get() == made) {
            op = std::move(B.spareOps[i]);
            B.spareOps.erase(B.spareOps.begin() + std::ptrdiff_t(i));
        }
    if (!op)
        return CopyOp(B);
    // After the last read of whichever thread let go of it.
    std::atomic_thread_fence(std::memory_order_acquire);
    op->layout.lookups = B.opProgram->layout.lookups;
    return op;
}

/// Has the op at \p plan's node list \p count channel weights.
void
ListWeights(Baked *program, const Plan &plan, size_t count)
{
    Baked &B = *program;
    auto op = SpareOp(&B);
    std::vector<eval::OpLookup> &lookups = op->layout.lookups;
    const uint32_t list = op->layout.hostInputs[plan.weights].object;
    const auto weight = [&plan](size_t channel) {
        eval::OpLookup lookup;
        lookup.source = uint8_t(eval::OpLookupSource::RevisionLeaf);
        lookup.object = uint32_t(plan.id);
        lookup.part = int32_t(channel);
        lookup.read = uint8_t(eval::OpRevisionRead::BlendChannelWeight);
        return lookup;
    };
    // A list that shrank keeps its room, still reading as its channels.
    const auto held = [&](size_t channel) {
        const size_t at = size_t(lookups[list].object) + channel;
        const eval::OpLookup wanted = weight(channel);
        return at < lookups.size() && lookups[at].source == wanted.source &&
               lookups[at].object == wanted.object &&
               lookups[at].part == wanted.part &&
               lookups[at].read == wanted.read;
    };
    if (!held(count - 1)) {
        // Twice the room each time it runs out: a list that keeps growing
        // leaves no more behind than it holds.
        lookups[list].object = uint32_t(lookups.size());
        for (size_t c = 0; c < std::max(count * 2, size_t(16)); ++c)
            lookups.push_back(weight(c));
        B.propertyKeyHold.resize(lookups.size());
        B.propertyPointHold.resize(lookups.size());
        B.revisionLeafHold.resize(lookups.size());
        B.chainVersionGather.resize(lookups.size());
    }
    lookups[list].part = int32_t(count);
    if (B.opProgram->stateOf && B.spareOps.size() < kSpareOps)
        B.spareOps.push_back(
            std::const_pointer_cast<RigExecBakedOpProgram>(B.opProgram));
    B.opProgram = std::move(op);
}

bool
Apply(Baked *program, const RigExecBakedWriters &writers, Plan *plan,
      RigExecBakedReplacedValues *replaced)
{
    Baked &B = *program;
    const RigExecBakedBlendSplice &splice = *plan->splice;
    Baked::GeomChain &chain = B.chains[size_t(splice.chain)];
    Revision &revision = chain.revisions[size_t(splice.revision)];
    RigExecBakedPathLeaves &leaves = revision.leaves;
    const uint32_t leafBase = uint32_t(B.leafRefs.size());
    const std::set<int> posesBefore = PoseWeightsOf(B, plan->head);
    const HeadReads readsBefore = HeadReadsOf(B, plan->head);

    // The payload the op stands on, whose layouts the kept channels share.
    const auto standing = replaced->blends.find(plan->node);
    const rigExecOps::BlendShapePayload held =
        standing != replaced->blends.end() ? *standing->second
                                           : RigExecBakedBlendPayload(revision);

    // Out with the channels that go.
    std::vector<char> kept(revision.blendChannels.size(), 0);
    for (const int from : plan->from)
        if (from >= 0)
            kept[size_t(from)] = 1;
    std::set<int> gone;
    for (size_t c = 0; c < kept.size(); ++c) {
        if (kept[c])
            continue;
        const Channel &channel = revision.blendChannels[c];
        RigExecBakedUnfileChannelPaths(&B, channel.paths);
        for (const int k : LeavesOf(channel)) {
            FileLeaf(&B, leaves, k, false);
            gone.insert(k);
        }
    }
    for (const int k : gone) {
        // The walk a chain's weight was read through goes with its leaf.
        if (leaves.walks[size_t(k)] >= 0)
            B.readerWalks[size_t(leaves.walks[size_t(k)])] =
                RigExecBakedReaderWalk();
        leaves.walks[size_t(k)] = -1;
        leaves.exactVersions[size_t(k)] = -1;
        leaves.exactValueTypes[size_t(k)] = -1;
        RigExecBakedDropPathLeaf(&leaves, k);
    }
    revision.pins.erase(std::remove_if(revision.pins.begin(),
                                       revision.pins.end(),
                                       [&gone](const RigExecBakedRolePin &pin) {
                                           return gone.count(pin.leaf) > 0;
                                       }),
                        revision.pins.end());
    std::vector<uint32_t> &binds = B.steps[plan->head].bindingLeaves;
    binds.erase(std::remove_if(binds.begin(), binds.end(),
                               [&](uint32_t id) {
                                   return std::any_of(
                                       gone.begin(), gone.end(), [&](int k) {
                                           return id ==
                                                  leafBase +
                                                      leaves.refs[size_t(k)];
                                       });
                               }),
                binds.end());

    // In with the new ones, in the order the accumulation is defined over.
    std::vector<Channel> channels;
    std::vector<std::vector<Revision::OpBlendSample>> samples;
    std::vector<std::vector<uint32_t>> reached;
    rigExecOps::BlendShapePayload payload;
    payload.surfaceFrame = held.surfaceFrame;
    std::vector<int> flatBefore(1, 0);
    for (const Channel &channel : revision.blendChannels)
        flatBefore.push_back(flatBefore.back() + int(channel.samples.size()));
    int flat = 0;
    size_t made = 0;
    for (const int from : plan->from) {
        if (from >= 0) {
            const size_t c = size_t(from);
            channels.push_back(std::move(revision.blendChannels[c]));
            samples.push_back(std::move(revision.opBlendSamples[c]));
            reached.push_back(std::move(revision.blendChannelGroups[c]));
            payload.channels.push_back(held.channels[c]);
            for (auto &sample : samples.back())
                sample.flat += flat - flatBefore[c];
        } else {
            channels.push_back(std::move(plan->made[made++]));
            samples.emplace_back();
            reached.emplace_back();
            payload.channels.emplace_back();
        }
        flat += int(channels.back().samples.size());
    }
    revision.blendChannels = std::move(channels);
    revision.opBlendSamples = std::move(samples);
    revision.blendChannelGroups = std::move(reached);

    const int owner = splice.chain;
    std::vector<uint32_t> fresh;
    for (size_t c = 0; c < plan->from.size(); ++c) {
        if (plan->from[c] >= 0)
            continue;
        Channel &channel = revision.blendChannels[c];
        RigExecBakedDeclareBlendLeaves(
            &channel, [&](RigExecRevisionLeafKey key) {
                return RigExecBakedAddPathLeaf(B.stage, &leaves,
                                               std::move(key));
            });
        const std::vector<int> added = LeavesOf(channel);
        for (const auto &sample : channel.samples)
            for (const int k : {sample.offsetsLeaf, sample.indicesLeaf})
                if (k >= 0)
                    leaves.compiledRig[size_t(k)] = 1;
        if (B.sparePathLeaves.size() < added.size())
            GrowPathLeaves(&B, added.size());
        for (const int k : added) {
            uint32_t &ref = leaves.refs[size_t(k)];
            if (ref == kRigExecInvalidIndex) {
                ref = B.sparePathLeaves.back();
                B.sparePathLeaves.pop_back();
                B.pathLeafRefs[ref] = {RigExecBakedPathLeafOwner::Revision,
                                       uint32_t(owner),
                                       uint32_t(splice.revision), uint32_t(k)};
                fresh.push_back(ref);
            }
            FileLeaf(&B, leaves, k, true);
            binds.push_back(leafBase + ref);
        }
        if (ChainWritten(B, channel.weight))
            for (const int k : {channel.weightHeldLeaf, channel.weightLeaf}) {
                std::string why;
                if (k >= 0 && !RigExecBakedBindSplicedPathLeaf(&B, &leaves,
                                                               size_t(k), &why))
                    return false;
            }
        if (!RigExecBakedKeyBlendChannel(B, chain, &revision, c))
            return false;
        int first = 0;
        for (size_t before = 0; before < c; ++before)
            first += int(revision.blendChannels[before].samples.size());
        for (auto &sample : revision.opBlendSamples[c])
            sample.flat += first;
        RigExecBakedFileChannelPaths(&B, channel.paths);
        Revision one;
        one.opBlendSamples.push_back(revision.opBlendSamples[c]);
        payload.channels[c] = RigExecBakedBlendPayload(one).channels[0];
    }
    for (auto &chunk : revision.chunks)
        chunk.key.clear();
    for (size_t c = 0; c < revision.blendChannelGroups.size(); ++c)
        for (const uint32_t g : revision.blendChannelGroups[c])
            revision.chunks[g].key.push_back(int(c));
    revision.binding = splice.binding;
    revision.kernelRecord.binding = splice.binding;
    revision.kernelRecord.leaves = leaves.decl;

    // The arrays an edit replaced are known by channel number, which moved:
    // the next edit measures from what stands now.
    for (auto at = replaced->content.begin(); at != replaced->content.end();) {
        const auto &key = at->first;
        if (key[0] == int(RigExecBakedPinnedValue::Kind::BlendSample) &&
            key[1] == splice.chain && key[2] == splice.revision)
            at = replaced->content.erase(at);
        else
            ++at;
    }
    replaced->blends[plan->node] =
        std::make_shared<const rigExecOps::BlendShapePayload>(
            std::move(payload));
    replaced->nodes.insert(plan->node);
    ListWeights(&B, *plan, plan->from.size());
    Watch(&B, plan->head, fresh);

    // The head waits on the pose interpolators its shapes' weights come from.
    const std::set<int> posesNow = PoseWeightsOf(B, plan->head);
    std::vector<RigExecBakedStepRead> gained, lost;
    const auto read = [&](int slot, std::vector<RigExecBakedStepRead> *reads) {
        const uint32_t writer = WriterOfPoseWeight(B, slot);
        if (writer != kRigExecInvalidIndex)
            reads->push_back(
                {writer, plan->head, Domain::PoseWeight, uint32_t(slot)});
        return writer != kRigExecInvalidIndex;
    };
    const auto chainRead = [&](uint32_t version,
                               std::vector<RigExecBakedStepRead> *reads) {
        const uint32_t writer = writers.Of(Domain::PropertyResult, version);
        if (writer != kRigExecInvalidIndex)
            reads->push_back(
                {writer, plan->head, Domain::PropertyResult, version});
        return writer != kRigExecInvalidIndex;
    };
    for (const int slot : posesNow)
        if (!posesBefore.count(slot) && !read(slot, &gained))
            return false;
    for (const int slot : posesBefore)
        if (!posesNow.count(slot) && !read(slot, &lost))
            return false;
    // And on the chains that make them.
    HeadReads readsNow;
    RigExecBakedSplicedHeadReads(B, B.steps[plan->head], &readsNow.walks,
                                 &readsNow.reads);
    readsNow.Settle(B);
    for (const uint32_t version : readsNow.versions)
        if (!readsBefore.versions.count(version) &&
            !chainRead(version, &gained))
            return false;
    for (const uint32_t version : readsBefore.versions)
        if (!readsNow.versions.count(version) && !chainRead(version, &lost))
            return false;
    RigExecBakedDropReads(&B, lost);
    if (!gained.empty() &&
        (!RigExecBakedReadsFit(B, gained) || !RigExecBakedAddReads(&B, gained)))
        return false;
    PlaceHeadReads(&B, plan->head, readsBefore, readsNow);
    RigExecBakedSeedChain(&B, B.opProgram->layout.chainOf[plan->node]);
    return true;
}

} // namespace

void
RigExecBakedKeepSpareOps(Baked *program)
{
    while (program->opProgram && program->spareOps.size() < kSpareOps)
        program->spareOps.push_back(CopyOp(*program));
}

bool
RigExecBakedReadBesideShapes(const Baked &B, const SdfPath &prim,
                             const std::set<SdfPath> &replaced,
                             const std::set<SdfPath> &standing,
                             const std::set<SdfPath> &gone)
{
    const auto beside = [&](const auto &index, const auto &owned) {
        for (auto at = index.lower_bound(prim);
             at != index.end() && at->HasPrefix(prim); ++at)
            if (!owned.count(*at) && !RigExecBakedIsDrivePath(B, *at))
                return true;
        return false;
    };
    const auto any = [&](const auto &index) {
        for (auto at = index.lower_bound(prim);
             at != index.end() && at->first.HasPrefix(prim); ++at)
            if (!RigExecBakedIsDrivePath(B, at->first))
                return true;
        return false;
    };
    const RigExecBakedOwnedPaths &owned = B.channelPaths;
    static const std::set<SdfPath> none;
    if (beside(B.rebuild, owned.rebuild) || beside(B.named, owned.named) ||
        beside(B.prims, owned.prims) ||
        beside(B.resolvedRoutedPrims, owned.routed) ||
        beside(B.xformPrims, none) || beside(B.sourceBackedPaths, none) ||
        any(B.overridableInputs))
        return true;
    const size_t first = B.leafRefs.size();
    // Whether only chains that go, and shapes under the prim through their
    // own walks, read head leaf \p leaf.
    const auto goes = [&](uint32_t leaf) {
        using Chain = RigExecBakedPropertyChain;
        std::vector<char> going(B.propertyChains.size(), 0);
        for (size_t c = 0; c < going.size(); ++c)
            going[c] = !B.propertyChains[c].spare &&
                       gone.count(B.propertyChains[c].target);
        for (const auto *steps : {&B.steps, &B.excludedSteps})
            for (const RigExecBakedStep &step : *steps) {
                if (std::find(step.leaves.begin(), step.leaves.end(), leaf) ==
                    step.leaves.end())
                    continue;
                size_t chain = 0, part = 0;
                if (!RigExecBakedPropertyPartOf(B, step, &chain, &part) ||
                    !going[chain])
                    return false;
            }
        for (size_t c = 0; c < going.size(); ++c) {
            const Chain &chain = B.propertyChains[c];
            if (chain.spare || going[c])
                continue;
            if (chain.ownLeaf == int(leaf))
                return false;
            for (const Chain::Revision &r : chain.revisions)
                for (const RigExecBakedWalk *walk :
                     {&r.enabled, &r.defaultWeight, &r.value, &r.minimum,
                      &r.maximum, &r.keys, &r.tangents, &r.pathPoints})
                    for (const auto *hops : {&walk->hops, &walk->doubleHops})
                        for (const RigExecBakedWalkHop &hop : *hops)
                            if (hop.leaf == int(leaf))
                                return false;
        }
        const auto reads = [leaf](const RigExecBakedReaderWalk &reader) {
            return reader.rawLeaf == int(leaf) ||
                   std::find(reader.leaves.begin(), reader.leaves.end(),
                             leaf) != reader.leaves.end();
        };
        std::vector<char> shapes(B.readerWalks.size(), 0);
        for (const Baked::GeomChain &chain : B.chains)
            for (const Revision &revision : chain.revisions)
                for (size_t k = 0; k < revision.leaves.walks.size(); ++k)
                    if (revision.leaves.walks[k] >= 0 &&
                        revision.leaves.decl.keys[k].path.HasPrefix(prim))
                        shapes[size_t(revision.leaves.walks[k])] = 1;
        for (size_t w = 0; w < shapes.size(); ++w)
            if (!shapes[w] && reads(B.readerWalks[w]))
                return false;
        for (const auto &field : B.weightFields)
            for (const RigExecBakedReaderWalk &reader : field.scalarReads)
                if (reads(reader))
                    return false;
        for (const RigExecCrossDomainRead &cross : B.crossDomainReads)
            if (cross.rawLeaf == int(leaf))
                return false;
        return true;
    };
    for (auto at = B.leafByPath.lower_bound(prim);
         at != B.leafByPath.end() && at->first.HasPrefix(prim); ++at)
        for (const uint32_t id : at->second) {
            if (standing.count(at->first) ||
                (id < first && RigExecBakedIsDrivePath(B, at->first)))
                continue;
            if (id >= first + B.pathLeafRefs.size() && !gone.empty() &&
                goes(uint32_t(id - first - B.pathLeafRefs.size())))
                continue;
            if (id < first || id - first >= B.pathLeafRefs.size())
                return true;
            const RigExecBakedPathLeafRef &ref = B.pathLeafRefs[id - first];
            const RigExecBakedPathLeaves *leaves =
                RigExecBakedPathLeavesOf(B, ref);
            // A leaf of a shape elsewhere that a connection leads here.
            if (ref.owner != RigExecBakedPathLeafOwner::Revision || !leaves ||
                std::none_of(
                    replaced.begin(), replaced.end(), [&](const SdfPath &one) {
                        return leaves->decl.keys[ref.key].path.HasPrefix(one);
                    }))
                return true;
        }
    return false;
}

bool
RigExecBakedSpliceBlends(Baked *program,
                         const std::vector<RigExecBakedBlendSplice> &splices,
                         bool *touched, std::string *why)
{
    Baked &B = *program;
    std::vector<Plan> plans(splices.size());
    for (size_t i = 0; i < splices.size(); ++i)
        if (const char *refused = Judge(B, splices[i], &plans[i])) {
            *why = refused;
            return false;
        }
    if (plans.empty())
        return true;
    *touched = true;
    // Clones share what is replaced already, so an edit makes a new table.
    auto replaced =
        B.replacedValues
            ? std::make_shared<RigExecBakedReplacedValues>(*B.replacedValues)
            : std::make_shared<RigExecBakedReplacedValues>();
    const RigExecBakedWriters writers(B);
    for (Plan &plan : plans)
        if (!Apply(&B, writers, &plan, replaced.get())) {
            *why = "a new shape is not fixed";
            return false;
        }
    B.replacedValues = replaced;
    ++B.spliceSerial;
    ++B.valueEditSerial;
    B.anyEdited = true;
    B.upstreamSetsBuilt = false;
    B.connectedSourcesFilled = false;
    RigExecBakedIndexPinnedValues(&B);
    if (!RigExecBakedBindRepins(B, B.opState->run.get())) {
        *why = "the op refused its shapes";
        return false;
    }
    return true;
}

} // namespace rigExec
