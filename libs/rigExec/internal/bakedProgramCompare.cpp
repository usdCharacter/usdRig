#include "rigExec/internal/bakedProgramCompare.h"

#include "rigExec/internal/bakedOpGraph.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/frozenContextInternal.h"

#include "pxr/base/tf/stringUtils.h"

#include <algorithm>
#include <iterator>
#include <map>
#include <set>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;

std::string
Num(int64_t value)
{
    return std::to_string(value);
}

template <class T>
uint64_t
HashArray(const T *data, size_t count)
{
    const uint64_t seed = 1469598103934665603ULL;
    return count ? frozenDetail::_HashBytes(seed, data, count * sizeof(T))
                 : seed;
}

/// Names what a program numbers.
class Names {
public:
    explicit Names(const Baked &program) : B(program)
    {
        for (size_t node = 0; node < B.opNodeOrigins.size(); ++node)
            if (B.opNodeOrigins[node].family ==
                    RigExecBakedOpFamily::PoseInterpolator ||
                B.opNodeOrigins[node].family == RigExecBakedOpFamily::Property)
                _interpolatorNodes.push_back(int(node));
        const auto written = [this](const RigExecBakedStep &step) {
            std::map<int, uint32_t> count;
            for (const RigExecBakedSlotRange &range : step.writes)
                for (uint32_t slot = range.begin; slot < range.end; ++slot)
                    _writers[{int(range.domain), slot}] =
                        Step(step) + "/" + Num(int(range.domain)) + "." +
                        Num(count[int(range.domain)]++);
        };
        for (const RigExecBakedStep &step : B.steps)
            written(step);
        for (const RigExecBakedStep &step : B.excludedSteps)
            written(step);
        // A pose's weight stands in any slot of its interpolator's.
        for (size_t slot = 0; slot < B.poseWeightPaths.size(); ++slot)
            _writers[{int(RigExecBakedSlotDomain::PoseWeight),
                      uint32_t(slot)}] =
                B.poseWeightPaths[slot].IsEmpty()
                    ? std::string()
                    : "pose weight " + B.poseWeightPaths[slot].GetString();
        for (const auto &[path, slot] : B.headOverrideSlots)
            _overrides[slot] = path.GetString();
        _leaves.reserve(B.leafRefs.size());
        frozenDetail::_ForEachPatchableInput(B, [this](const auto &input) {
            const size_t id = _leaves.size();
            if (id < B.leafRefs.size())
                _typed[{int(B.leafRefs[id].type), B.leafRefs[id].index}] =
                    uint32_t(id);
            const int type =
                id < B.leafRefs.size() ? int(B.leafRefs[id].type) : -1;
            _leaves.push_back(
                "input " + Num(type) + " " +
                (input.head ? input.head.GetPath().GetString() : "none"));
        });
    }

    std::string Slot(RigExecBakedSlotDomain domain, uint32_t slot) const
    {
        const auto found = _writers.find({int(domain), slot});
        return found != _writers.end() ? found->second
                                       : Num(int(domain)) + ":" + Num(slot);
    }

    /// \p step's key. One naming a node by its number alone counts none of
    /// the interpolators' nodes or the property chains': a program with room
    /// has more of them.
    std::string Step(const RigExecBakedStep &step) const
    {
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        const std::string numbered = "op/" + Num(id.object);
        if (id.kind != RigExecBakedOpOriginKind::OpNode ||
            step.label != numbered)
            return step.descriptorKey;
        const auto below =
            std::lower_bound(_interpolatorNodes.begin(),
                             _interpolatorNodes.end(), id.object) -
            _interpolatorNodes.begin();
        return "op/" + Num(id.object - int(below)) +
               step.descriptorKey.substr(numbered.size());
    }

    std::string Version(int64_t id) const
    {
        return id < 0
                   ? "raw"
                   : Slot(RigExecBakedSlotDomain::PropertyResult, uint32_t(id));
    }

    std::string Record(int64_t index) const
    {
        return index >= 0 && size_t(index) < B.propertyRecords.size()
                   ? B.propertyRecords[size_t(index)].consumer.GetString()
                   : "none";
    }

    std::string Chain(int64_t index) const
    {
        return index >= 0 && size_t(index) < B.propertyChains.size()
                   ? B.propertyChains[size_t(index)].target.GetString()
                   : "none";
    }

    std::string Head(uint32_t id) const
    {
        if (id >= B.headLeaves.size())
            return "head out of range";
        const RigExecBakedHeadLeaf &leaf = B.headLeaves[id];
        return "head " + Num(int(leaf.type)) + (leaf.typeMatches ? " " : " !") +
               leaf.path.GetString();
    }

    std::string Override(uint32_t slot) const
    {
        const auto found = _overrides.find(slot);
        return "override " +
               (found != _overrides.end() ? found->second : "out of range");
    }

    std::string Owner(const RigExecBakedPathLeafRef &ref) const
    {
        const std::string kind = Num(int(ref.owner)) + " ";
        switch (ref.owner) {
        case RigExecBakedPathLeafOwner::Provider:
            return kind;
        case RigExecBakedPathLeafOwner::Revision:
            return kind + Revision(B.chains[ref.a].revisions[ref.b]);
        case RigExecBakedPathLeafOwner::Derived:
            return kind + Revision(B.chains[ref.a].derived[ref.b].revision) +
                   B.chains[ref.a].derived[ref.b].target.GetString();
        case RigExecBakedPathLeafOwner::Weight:
        case RigExecBakedPathLeafOwner::WeightField:
            return kind + B.weightObjects[ref.a].path.GetString();
        case RigExecBakedPathLeafOwner::None:
            break;
        }
        return kind;
    }

    /// Whether path leaf \p i is one a splice may take: it reads nothing.
    bool Spare(size_t i) const
    {
        const RigExecBakedPathLeafRef &ref = B.pathLeafRefs[i];
        if (ref.owner == RigExecBakedPathLeafOwner::None)
            return true;
        const RigExecBakedPathLeaves *leaves = RigExecBakedPathLeavesOf(B, ref);
        return leaves && std::find(leaves->spare.begin(), leaves->spare.end(),
                                   int(ref.key)) != leaves->spare.end();
    }

    std::string PathLeaf(size_t i) const
    {
        const RigExecBakedPathLeafRef &ref = B.pathLeafRefs[i];
        const RigExecBakedPathLeaves *leaves = RigExecBakedPathLeavesOf(B, ref);
        if (!leaves || ref.key >= leaves->decl.keys.size())
            return "path out of range";
        return "path " + Owner(ref) + " " + Key(*leaves, ref.key);
    }

    /// Key \p k of \p leaves, by what it reads.
    std::string Key(const RigExecBakedPathLeaves &leaves, int k) const
    {
        if (k < 0 || size_t(k) >= leaves.decl.keys.size())
            return "none";
        const RigExecRevisionLeafKey &key = leaves.decl.keys[size_t(k)];
        return key.path.GetString() + " " + Num(int(key.type)) + "." +
               Num(int(key.time)) + "." + Num(int(key.flavour));
    }

    /// A leaf by the one numbering bindings, path leaves and head leaves
    /// share.
    std::string Leaf(uint32_t id) const
    {
        if (id < _leaves.size())
            return _leaves[id];
        const size_t path = id - B.leafRefs.size();
        if (path < B.pathLeafRefs.size())
            return PathLeaf(path);
        return Head(uint32_t(path - B.pathLeafRefs.size()));
    }

    /// The bound input that is entry \p at of the leaves of \p type.
    std::string Typed(int type, uint32_t at) const
    {
        const auto found = _typed.find({type, at});
        return found != _typed.end() ? _leaves[found->second] : "unbound";
    }

    std::string Walk(int index) const
    {
        if (index < 0)
            return "none";
        if (size_t(index) >= B.readerWalks.size())
            return "walk out of range";
        const RigExecBakedReaderWalk &reader = B.readerWalks[size_t(index)];
        std::string text = "walk " + reader.head.GetString() + " " +
                           Num(int(reader.walk.type)) + "." +
                           Num(int(reader.walk.flavour));
        for (const auto *hops : {&reader.walk.hops, &reader.walk.doubleHops}) {
            text += " |";
            for (const RigExecBakedWalkHop &hop : *hops)
                text += " " + hop.path.GetString() + ">" + Chain(hop.chain) +
                        ">" + Record(hop.record);
        }
        if (reader.rawLeaf >= 0)
            text += " raw " + Head(uint32_t(reader.rawLeaf));
        std::set<std::string> parts;
        for (const uint32_t id : reader.leaves)
            parts.insert(Head(id));
        for (const uint32_t id : reader.slots)
            parts.insert(Override(id));
        for (const uint32_t id : reader.versions)
            parts.insert(Version(id));
        for (const auto &[version, record] : reader.shadowed)
            parts.insert(Version(version) + " past " + Record(record));
        for (const std::string &part : parts)
            text += "; " + part;
        return text;
    }

    static std::string Revision(const Baked::GeomRevision &revision)
    {
        return revision.moverPathText + " on " + revision.target.GetString();
    }

private:
    const Baked &B;
    std::map<std::pair<int, uint32_t>, std::string> _writers;
    std::map<uint32_t, std::string> _overrides;
    std::vector<std::string> _leaves;
    std::map<std::pair<int, uint32_t>, uint32_t> _typed;
    std::vector<int> _interpolatorNodes;
};

using Facts = std::vector<std::string>;

void
AddPaths(const Baked &B, Facts *facts)
{
    const auto add = [facts](const char *name, const std::set<SdfPath> &paths) {
        for (const SdfPath &path : paths)
            facts->push_back(std::string(name) + " " + path.GetString());
    };
    add("rebuild", B.rebuild);
    add("shapeFolded", B.shapeFolded);
    add("liveInput", B.liveInputPaths);
    add("pinnedQuery", B.pinnedQueryPaths);
    add("sourceBacked", B.sourceBackedPaths);
    add("named", B.named);
    add("prim", B.prims);
    add("xformPrim", B.xformPrims);
    add("folded", B.folded);
    add("routedPrim", B.resolvedRoutedPrims);
    add("chainTarget", B.chainTargets);
}

void
AddLeaves(const Baked &B, const Names &names, Facts *facts)
{
    for (size_t i = 0; i < B.pathLeafRefs.size(); ++i) {
        if (names.Spare(i))
            continue;
        const RigExecBakedPathLeafRef &ref = B.pathLeafRefs[i];
        const RigExecBakedPathLeaves *leaves = RigExecBakedPathLeavesOf(B, ref);
        if (!leaves || ref.key >= leaves->decl.keys.size()) {
            facts->push_back("leaf " + names.PathLeaf(i));
            continue;
        }
        const size_t k = ref.key;
        const auto held = [k](const auto &list, int none) {
            return k < list.size() ? int(list[k]) : none;
        };
        std::string text = "leaf " + names.PathLeaf(i) + " version " +
                           names.Version(held(leaves->exactVersions, -1)) +
                           " record " +
                           names.Record(held(leaves->exactRecordIndices, -1)) +
                           " as " + Num(held(leaves->exactValueTypes, -1)) +
                           " varying " + Num(held(leaves->varying, 0)) +
                           " topology " + Num(held(leaves->compiledRig, 0)) +
                           " " + names.Walk(held(leaves->walks, -1));
        if (k < leaves->hops.size())
            for (const SdfPath &hop : leaves->hops[k])
                text += " > " + hop.GetString();
        facts->push_back(std::move(text));
    }
    for (const auto &[path, ids] : B.leafByPath)
        for (const uint32_t id : ids)
            facts->push_back("filed " + path.GetString() + " " +
                             names.Leaf(id));
    for (const auto &[path, numbers] : B.overridableInputs)
        for (const int number : numbers)
            facts->push_back(
                "overridable " + path.GetString() + " " +
                (number >= 0 && size_t(number) < B.leafOfOverride.size() &&
                         B.leafOfOverride[size_t(number)] >= 0
                     ? names.Leaf(uint32_t(B.leafOfOverride[size_t(number)]))
                     : "none") +
                " route " +
                (number >= 0 && size_t(number) < B.cones.editRoute.size()
                     ? Num(B.cones.editRoute[size_t(number)])
                     : "none"));
}

/// Revision \p revision's blend channels and the payload its op holds.
void
AddBlend(const Baked &B, const Names &names, int id,
         const Baked::GeomRevision &revision, const std::string &name,
         Facts *facts)
{
    std::shared_ptr<const rigExecOps::BlendShapePayload> payload;
    if (B.opProgram)
        for (size_t n = 0; n < B.opProgram->nodeRevision.size(); ++n)
            if (B.opProgram->nodeRevision[n] == id && B.replacedValues) {
                const auto found =
                    B.replacedValues->blends.find(RigExecNodeId(n));
                if (found != B.replacedValues->blends.end())
                    payload = found->second;
            }
    if (!payload)
        payload = std::make_shared<rigExecOps::BlendShapePayload>(
            RigExecBakedBlendPayload(revision));
    const auto &leaves = revision.leaves;
    facts->push_back(name + " payload channels " +
                     Num(int64_t(payload->channels.size())) + " frame " +
                     Num(payload->surfaceFrame) + " live " +
                     Num(revision.opBlendLiveActivations) + " error " +
                     revision.opBlendError);
    for (size_t c = 0; c < revision.blendChannels.size(); ++c) {
        const auto &channel = revision.blendChannels[c];
        const std::string at = name + " channel " + Num(int64_t(c)) + " ";
        facts->push_back(
            at + channel.weightPath.GetString() + " pose " +
            (channel.poseWeight < 0 ||
                     size_t(channel.poseWeight) >= B.poseWeightPaths.size()
                 ? std::string("none")
                 : B.poseWeightPaths[size_t(channel.poseWeight)].GetString()) +
            " weight " + names.Key(leaves, channel.weightLeaf) + " held " +
            names.Key(leaves, channel.weightHeldLeaf));
        for (size_t s = 0; s < channel.samples.size(); ++s) {
            const auto &sample = channel.samples[s];
            facts->push_back(at + "sample " + Num(int64_t(s)) + " " +
                             sample.samplePath.GetString() + " " +
                             sample.activationPath.GetString() + " " +
                             sample.pointsPath.GetString() + " " +
                             sample.blendShape.GetString() + " " +
                             Num(sample.shapeValid) +
                             Num(sample.layoutRefused) + " " +
                             names.Key(leaves, sample.activationLeaf) + " " +
                             names.Key(leaves, sample.pointsLeaf) + " " +
                             names.Key(leaves, sample.offsetsLeaf) + " " +
                             names.Key(leaves, sample.indicesLeaf));
        }
        if (c < revision.opBlendSamples.size() && c < payload->channels.size())
            for (size_t s = 0; s < revision.opBlendSamples[c].size() &&
                               s < payload->channels[c].samples.size();
                 ++s) {
                const auto &held = revision.opBlendSamples[c][s];
                const auto &sample = payload->channels[c].samples[s];
                uint64_t shape =
                    HashArray(sample.points.data(), sample.points.size());
                if (sample.layout)
                    shape = HashArray(sample.layout->offsets.data(),
                                      sample.layout->offsets.size()) *
                                3 +
                            HashArray(sample.layout->indices.data(),
                                      sample.layout->indices.size());
                facts->push_back(at + "op sample " + Num(int64_t(s)) +
                                 " flat " + Num(held.flat) + " target " +
                                 Num(sample.target) + " sparse " +
                                 Num(sample.sparse) + " at " +
                                 std::to_string(sample.activation) + " shape " +
                                 std::to_string(shape));
            }
        if (c < revision.blendChannelGroups.size()) {
            std::string groups = at + "groups";
            for (const uint32_t g : revision.blendChannelGroups[c])
                groups += " " + Num(g);
            facts->push_back(std::move(groups));
        }
    }
}

void
AddRevisions(const Baked &B, const Names &names, Facts *facts)
{
    int id = 0;
    for (const Baked::GeomChain &chain : B.chains)
        for (const Baked::GeomRevision &revision : chain.revisions) {
            const std::string name = "revision " + Names::Revision(revision);
            std::string text = name + " number " + Num(id) + " op " +
                               Num(int(revision.op)) + " whole " +
                               Num(revision.opWhole) + " inputs";
            for (const SdfPath &input : revision.binding.blendInputs)
                text += " " + input.GetString();
            facts->push_back(std::move(text));
            for (const RigExecBakedRolePin &pin : revision.pins)
                facts->push_back(name + " pin " + Num(int(pin.kind)) + " " +
                                 names.Key(revision.leaves, pin.leaf) + " " +
                                 pin.token.GetString() + " " +
                                 Num(pin.weightObject));
            for (size_t g = 0; g < revision.chunks.size(); ++g) {
                const RigExecBakedGeomChunk &chunk = revision.chunks[g];
                std::string keyed = name + " group " + Num(int64_t(g)) + " [" +
                                    Num(chunk.begin) + ", " + Num(chunk.end) +
                                    ")";
                for (const int k : chunk.key)
                    keyed += " " + Num(k);
                facts->push_back(std::move(keyed));
            }
            if (revision.blendChunked)
                AddBlend(B, names, id, revision, name, facts);
            ++id;
        }
    for (const auto &[path, owners] : B.pinnedValues)
        for (const RigExecBakedPinnedValue &owner : owners)
            facts->push_back("pinned " + path.GetString() + " " +
                             Num(int(owner.kind)) + " " + Num(owner.chain) +
                             "." + Num(owner.revision) + "." +
                             Num(owner.channel) + "." + Num(owner.sample));
}

void
AddProperties(const Baked &B, const Names &names, Facts *facts)
{
    for (const RigExecBakedPropertyChain &chain : B.propertyChains) {
        if (chain.spare)
            continue;
        std::string text = "property " + chain.target.GetString() + " " +
                           Num(chain.targetExists) + " " + Num(int(chain.arm));
        for (const RigExecBakedPropertyChain::Revision &revision :
             chain.revisions)
            text += " " + revision.mover.GetString() + ":" +
                    Num(revision.opValid ? int(revision.op) : -1);
        for (const uint32_t record : chain.records)
            text += " > " + names.Record(record);
        facts->push_back(std::move(text));
    }
    for (const RigExecBakedPoseInterpolator &interp : B.poseInterpolators) {
        if (interp.spare)
            continue;
        const auto provider = [&B](int slot) {
            return slot < 0 ? std::string("none")
                            : B.paths[size_t(slot)].GetString();
        };
        std::string text = "interpolator " + interp.path.GetString() + " " +
                           interp.pathText + " of " +
                           provider(interp.driverSlot) + " in " +
                           provider(interp.parentSlot);
        for (const int slot : interp.poseSlots)
            text += " " + B.poseWeightPaths[size_t(slot)].GetString();
        text += " off";
        for (const int slot : interp.disabledSlots)
            text += " " + B.poseWeightPaths[size_t(slot)].GetString();
        facts->push_back(std::move(text));
    }
    for (const auto &[path, slot] : B.poseWeightIndex)
        facts->push_back(
            "pose weight " + path.GetString() + " " +
            names.Slot(RigExecBakedSlotDomain::PoseWeight, uint32_t(slot)));
}

void
AddSteps(const Baked &B, const Names &names, Facts *facts)
{
    // The graph's own reads and edges, beside the steps'.
    const auto &graph = *B.opGraph;
    const auto &values = B.opAdapter.values;
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const RigExecBakedStep &step = B.steps[i];
        if (RigExecBakedIsRoom(B, step))
            continue;
        std::set<std::string> parts;
        const auto slots = [&](const char *what, const auto &ranges) {
            for (const RigExecBakedSlotRange &range : ranges)
                for (uint32_t slot = range.begin; slot < range.end; ++slot)
                    if (const std::string name = names.Slot(range.domain, slot);
                        !name.empty())
                        parts.insert(what + name);
        };
        slots("reads ", step.reads);
        slots("writes ", step.writes);
        for (const uint32_t id : step.bindingLeaves)
            parts.insert("binds " + names.Leaf(id));
        for (const uint32_t id : step.leaves)
            parts.insert("samples " + names.Head(id));
        for (const uint32_t id : step.overrideSlots)
            parts.insert("reads " + names.Override(id));
        for (const uint32_t at : step.interveningReads)
            parts.insert("intervening " + Num(at));
        for (const int walk : step.readerWalks)
            parts.insert(names.Walk(walk));
        for (const auto &[version, record] : step.shadowedReads)
            parts.insert("shadowed " + names.Version(version) + " " +
                         names.Record(record));
        for (const int number : step.overrideInputs)
            parts.insert(
                "numbered " +
                (number >= 0 && size_t(number) < B.leafOfOverride.size() &&
                         B.leafOfOverride[size_t(number)] >= 0
                     ? names.Leaf(uint32_t(B.leafOfOverride[size_t(number)]))
                     : std::string("none")));
        for (const int pred : step.preds)
            parts.insert("after " + names.Step(B.steps[size_t(pred)]));
        parts.insert("varying " + Num(step.varyingInputs) +
                     Num(step.varyingLeaves) + Num(step.alwaysRuns) +
                     Num(step.isHead));
        if (i < graph.ops.size()) {
            const RigExecCompiledOp &op = graph.ops[i];
            for (const RigExecValueId id : op.descriptor.reads) {
                const auto &value = values[size_t(id)];
                parts.insert("op reads " +
                             names.Slot(RigExecBakedSlotDomain(value.domain),
                                        value.slot));
                const auto readers = graph.readers.find(id);
                if (readers == graph.readers.end() ||
                    std::find(readers->second.begin(), readers->second.end(),
                              uint32_t(i)) == readers->second.end())
                    parts.insert("is no reader of what it reads");
            }
            for (const uint32_t pred : op.predecessors)
                parts.insert("op after " + names.Step(B.steps[size_t(pred)]));
            parts.insert("constant source " +
                         Num(i < B.opAdapter.constantSource.size()
                                 ? B.opAdapter.constantSource[i]
                                 : -1));
        }
        for (const std::string &part : parts)
            facts->push_back("step " + names.Step(step) + " " + part);
    }
    for (const RigExecBakedStep &step : B.excludedSteps)
        facts->push_back("excluded " + names.Step(step));
    for (const auto &[id, readers] : graph.readers)
        for (const uint32_t reader : readers) {
            const auto &reads = graph.ops[reader].descriptor.reads;
            if (std::find(reads.begin(), reads.end(), id) == reads.end())
                facts->push_back("reader of a value it does not read: " +
                                 names.Step(B.steps[reader]));
        }
}

/// Which steps each source reaches: the watch behind the source keys and the
/// tables a run seeds its closure from.
void
AddRoutes(const Baked &B, const Names &names, Facts *facts)
{
    using K = RigExecBakedSourceLeafIndex::Kind;
    if (const auto &index = B.sourceWatch.index)
        for (size_t w = 0; w < index->entries.size(); ++w) {
            const auto &entry = index->entries[w];
            if (entry.kind == K::PathVersion && names.Spare(entry.at))
                continue;
            std::string name = "watch " + Num(int(entry.kind)) + " ";
            if (entry.kind == K::Head)
                name += names.Head(entry.at);
            else if (entry.kind == K::PathVersion || entry.kind == K::PathValue)
                name += names.PathLeaf(entry.at);
            else if (entry.kind == K::Override)
                name += names.Override(entry.at);
            else if (entry.kind == K::Typed)
                name += names.Typed(entry.type, entry.at);
            else if (entry.kind == K::AvarConstant) {
                // By the avar, not by where its binding stands in a table:
                // one avar more in the other table renumbers the rest.
                const auto &list =
                    entry.type ? B.avarConstantBindings : B.avarBindings;
                name += Num(entry.type) + "." +
                        (entry.at < list.size() && list[entry.at].input.head
                             ? list[entry.at].input.head.GetPath().GetString()
                             : Num(entry.at));
            } else
                name += Num(entry.type) + "." + Num(entry.at);
            for (uint32_t r = index->begin[w]; r < index->begin[w + 1]; ++r)
                if (!RigExecBakedIsRoom(B, B.steps[index->ops[r]]))
                    facts->push_back(name + " wakes " +
                                     names.Step(B.steps[index->ops[r]]));
        }
    const auto reach = [&](const std::string &name,
                           const std::vector<int> &steps) {
        for (const int step : steps)
            if (!RigExecBakedIsRoom(B, B.steps[size_t(step)]))
                facts->push_back("reach " + name + " " +
                                 names.Step(B.steps[size_t(step)]));
    };
    for (size_t v = 0; v < B.cones.headReaders.size(); ++v)
        reach(names.Version(int64_t(v)), B.cones.headReaders[v]);
    for (size_t w = 0; w < B.cones.walkReaders.size(); ++w)
        reach(names.Walk(int(w)), B.cones.walkReaders[w]);
    reach("time", B.cones.varyingSteps);
    reach("overrides", B.cones.overrideSteps);
    const auto &cones = B.cones.Cone();
    size_t uncovered = 0, backward = 0;
    for (size_t i = 0; i < B.steps.size(); ++i)
        for (const int succ : B.steps[i].succs) {
            const int from = B.steps[i].cluster;
            const int to = B.steps[size_t(succ)].cluster;
            uncovered +=
                size_t(from) < cones.size() && !cones[size_t(from)].Test(to);
            backward += B.steps[size_t(succ)].level <= B.steps[i].level;
        }
    facts->push_back("edges outside the closures " + Num(int64_t(uncovered)));
    // A cluster reaches itself and what its successors reach, no more.
    size_t inexact = cones.size() != B.clustering.clusters.size();
    for (size_t c = 0; !inexact && c < cones.size(); ++c) {
        RigExecBakedClusterSet reached;
        reached.Resize(cones.size());
        reached.Set(int(c));
        for (const int succ : B.clustering.clusters[c].succs)
            reached.Union(cones[size_t(succ)]);
        inexact += !reached.Holds(cones[c]);
    }
    facts->push_back("inexact closures " + Num(int64_t(inexact)));
    facts->push_back("edges against the levels " + Num(int64_t(backward)));
}

} // namespace

std::vector<std::string>
RigExecBakedProgramFacts(const RigExecBakedProgramImpl &B)
{
    const Names names(B);
    Facts facts;
    AddPaths(B, &facts);
    AddLeaves(B, names, &facts);
    AddRevisions(B, names, &facts);
    AddProperties(B, names, &facts);
    AddSteps(B, names, &facts);
    AddRoutes(B, names, &facts);
    std::sort(facts.begin(), facts.end());
    return facts;
}

std::string
RigExecBakedProgramDifference(const RigExecBakedProgramImpl &a,
                              const RigExecBakedProgramImpl &b, size_t limit)
{
    const Facts ours = RigExecBakedProgramFacts(a);
    const Facts theirs = RigExecBakedProgramFacts(b);
    Facts lacking, extra;
    std::set_difference(theirs.begin(), theirs.end(), ours.begin(), ours.end(),
                        std::back_inserter(lacking));
    std::set_difference(ours.begin(), ours.end(), theirs.begin(), theirs.end(),
                        std::back_inserter(extra));
    std::string text;
    size_t lines = 0;
    for (const auto &[sign, facts] :
         {std::make_pair("- ", &lacking), std::make_pair("+ ", &extra)})
        for (const std::string &fact : *facts)
            if (lines++ < limit)
                text += sign + fact + "\n";
    if (lines > limit)
        text += "and " + std::to_string(lines - limit) + " more\n";
    return text;
}

std::string
RigExecBakedDifferenceBeyondPromotedAvars(const std::string &difference,
                                          const std::vector<SdfPath> &promoted)
{
    if (promoted.empty())
        return difference;
    std::vector<std::string> lines;
    for (const std::string &line : TfStringSplit(difference, "\n"))
        if (!line.empty())
            lines.push_back(line);
    std::vector<char> goes(lines.size(), 0);
    const auto after = [](const std::string &line, const std::string &head,
                          std::string *rest) {
        if (!TfStringStartsWith(line, head))
            return false;
        *rest = line.substr(head.size());
        return true;
    };
    // The avar's own lines, and the steps its constant wakes.
    std::set<std::string> woken;
    std::string rest;
    for (size_t i = 0; i < lines.size(); ++i) {
        for (const SdfPath &attribute : promoted) {
            const std::string &name = attribute.GetString();
            if (lines[i] == "+ rebuild " + name ||
                lines[i] == "- liveInput " + name ||
                after(lines[i], "- watch 5 0." + name + " wakes ", &rest))
                goes[i] = 1;
            if (after(lines[i], "+ watch 5 1." + name + " wakes ", &rest)) {
                goes[i] = 1;
                woken.insert(rest);
            }
        }
    }
    // What a compile holds of those steps in its place: reached by time,
    // and varying by its inputs.
    std::map<std::string, std::pair<int, int>> flags;
    const std::string varying = " varying ";
    for (size_t i = 0; i < lines.size(); ++i) {
        if (after(lines[i], "- reach time ", &rest)) {
            if (woken.count(rest))
                goes[i] = 1;
        } else if (after(lines[i], "- step ", &rest) ||
                   after(lines[i], "+ step ", &rest)) {
            const size_t at = rest.rfind(varying);
            if (at == std::string::npos ||
                rest.size() != at + varying.size() + 4 ||
                !woken.count(rest.substr(0, at)))
                continue;
            auto &pair =
                flags.try_emplace(rest.substr(0, at), -1, -1).first->second;
            (lines[i][0] == '-' ? pair.first : pair.second) = int(i);
        }
    }
    for (const auto &[step, pair] : flags) {
        if (pair.first < 0 || pair.second < 0)
            continue;
        const std::string &theirs = lines[size_t(pair.first)];
        const std::string &ours = lines[size_t(pair.second)];
        if (theirs[theirs.size() - 4] == '1' && ours[ours.size() - 4] == '0' &&
            theirs.substr(theirs.size() - 3) == ours.substr(ours.size() - 3))
            goes[size_t(pair.first)] = goes[size_t(pair.second)] = 1;
    }
    std::string kept;
    for (size_t i = 0; i < lines.size(); ++i)
        if (!goes[i])
            kept += lines[i] + "\n";
    return kept;
}

bool
RigExecBakedIsRoom(const RigExecBakedProgramImpl &B,
                   const RigExecBakedStep &step)
{
    const RigExecBakedOpOrigin *origin = RigExecBakedOriginOf(B, step);
    if (origin && origin->family == RigExecBakedOpFamily::Property)
        return B.propertyChains[size_t(origin->object)].spare;
    return origin && origin->family == RigExecBakedOpFamily::PoseInterpolator &&
           B.poseInterpolators[size_t(origin->object)].spare;
}

std::vector<std::string>
RigExecBakedProgramClosedSteps(const RigExecBakedProgramImpl &B)
{
    const Names names(B);
    std::vector<std::string> closed;
    for (size_t i = 0; i < B.steps.size(); ++i)
        if (B.closedSteps.Test(int(i)) && !RigExecBakedIsRoom(B, B.steps[i]))
            closed.push_back(names.Step(B.steps[i]));
    std::sort(closed.begin(), closed.end());
    return closed;
}

} // namespace rigExec
