#include "rigExec/internal/bakedSpliceChains.h"

#include "rigExec/internal/bakedGeometryShared.h"
#include "rigExec/internal/bakedGraphEdits.h"
#include "rigExec/internal/bakedKeyTable.h"
#include "rigExec/internal/bakedOpValues.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/internal/pathText.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <map>
#include <memory>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Chain = RigExecBakedPropertyChain;
using Domain = RigExecBakedSlotDomain;
using Source = RigExecBakedWatchedSource;

/// Whether only Build makes or unmakes \p chain: a splice binds floats
/// through plain math and nothing a record hands on.
bool
OnlyBuilt(const Chain &chain)
{
    if (chain.arm != Chain::Arm::Float || !chain.records.empty() ||
        !chain.targetExists)
        return true;
    for (const Chain::Revision &r : chain.revisions)
        if (!r.moverExists || r.measure || !r.opValid ||
            !r.weightObject.IsEmpty() || r.op == RigExecPropertyOp::Curve ||
            r.op == RigExecPropertyOp::Path)
            return true;
    return false;
}

/// The steps running the revisions of chain \p c, the first one's first;
/// kRigExecInvalidIndex for one not found.
std::vector<uint32_t>
StepsOf(const Baked &B, size_t c)
{
    const Chain &held = B.propertyChains[c];
    const size_t n = held.revisions.size();
    std::vector<uint32_t> steps(n, kRigExecInvalidIndex);
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const RigExecBakedStep &step = B.steps[i];
        if (step.kind != RigExecBakedStepKind::OpNode ||
            step.object < int(held.firstNode) ||
            step.object >= int(held.firstNode + n))
            continue;
        size_t chain = 0, at = 0;
        if (RigExecBakedPropertyPartOf(B, step, &chain, &at) && chain == c &&
            at >= 1 && at <= n && step.object == int(held.firstNode + at - 1) &&
            steps[at - 1] == kRigExecInvalidIndex)
            steps[at - 1] = uint32_t(i);
    }
    return steps;
}

/// Names step \p s, of revision \p part of chain \p c, as Build names it.
void
NameStep(Baked *program, uint32_t s, size_t c, size_t part)
{
    Baked &B = *program;
    RigExecBakedStep &step = B.steps[s];
    const Chain &chain = B.propertyChains[c];
    const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
    RigExecPathText text;
    step.label = chain.spare ? "room/chain/" + std::to_string(c)
                             : text(chain.revisions[part - 1].mover);
    step.descriptorKey = step.label +
                         "/category:" + std::to_string(int(id.kind)) +
                         "/stack:-1/target:" + text(chain.target) +
                         "/revision:" + std::to_string(part) +
                         "/subindex:" + std::to_string(id.part);
    B.opGraph.Mutable().ops[s].descriptor.key = step.descriptorKey;
}

/// What step \p s of revision \p part of chain \p c reads of other steps.
bool
ReadsOf(const Baked &B, const RigExecBakedWriters &writers, uint32_t s,
        size_t c, size_t part, std::vector<RigExecBakedStepRead> *reads,
        std::set<Source> *sources)
{
    std::set<uint32_t> versions, leaves, slots, poseWeights;
    RigExecBakedSplicedStepReads(B, c, part, &versions, &leaves, &slots,
                                 &poseWeights);
    const Chain &chain = B.propertyChains[c];
    for (const uint32_t version : versions) {
        if (version >= chain.versionBase &&
            version <= chain.versionBase + chain.revisions.size())
            return false;
        const uint32_t writer = writers.Of(Domain::PropertyResult, version);
        if (writer == kRigExecInvalidIndex)
            return false;
        reads->push_back({writer, s, Domain::PropertyResult, version});
    }
    for (const uint32_t slot : poseWeights) {
        const uint32_t writer = writers.Of(Domain::PoseWeight, slot);
        if (writer == kRigExecInvalidIndex)
            return false;
        reads->push_back({writer, s, Domain::PoseWeight, slot});
    }
    for (const uint32_t leaf : leaves)
        sources->insert({false, leaf, s});
    for (const uint32_t slot : slots)
        sources->insert({true, slot, s});
    return true;
}

/// Has step \p s keyed, or not, as its lists now ask.
void
Classify(Baked *program, uint32_t s)
{
    Baked &B = *program;
    auto &state = B.opAdapter;
    if (s >= state.constantSource.size())
        return;
    const RigExecBakedStep &step = B.steps[s];
    const bool constant = RigExecBakedOpInputKeyIsConstant(B, step);
    state.constantSource[s] = constant ? 1 : 0;
    const bool visited = !constant || step.alwaysRuns;
    const auto at = std::lower_bound(state.sourceVisits.begin(),
                                     state.sourceVisits.end(), s);
    const bool listed = at != state.sourceVisits.end() && *at == s;
    if (visited && !listed)
        state.sourceVisits.insert(at, s);
    else if (!visited && listed)
        state.sourceVisits.erase(at);
    // A constant key keeps the bytes of its last build.
    if (constant && s < state.sourceKeys.size())
        RigExecBakedOpInputKey(B, step, &state.sourceKeys[s]);
}

bool
Empty(Baked *program, const RigExecBakedWriters &writers, size_t c,
      std::set<Source> *lost, std::string *why)
{
    Baked &B = *program;
    Chain &chain = B.propertyChains[c];
    if (OnlyBuilt(chain)) {
        *why = "a chain taken away is not plain float math";
        return false;
    }
    const size_t n = chain.revisions.size();
    std::vector<RigExecBakedStepRead> reads;
    const std::vector<uint32_t> steps = StepsOf(B, c);
    for (size_t part = 1; part <= n; ++part) {
        const uint32_t s = steps[part - 1];
        if (s == kRigExecInvalidIndex ||
            !ReadsOf(B, writers, s, c, part, &reads, lost)) {
            *why = "a chain's steps are not found";
            return false;
        }
    }
    RigExecBakedDropReads(&B, reads);
    RigExecBakedUnfileChannelPaths(&B, chain.paths);
    B.chainTargets.erase(chain.target);
    if (B.resolvedInputs)
        B.resolvedInputs->ClearProperty(chain.target);
    B.propertyResults.erase(chain.target);
    for (uint32_t v = chain.versionBase; v <= chain.versionBase + n; ++v) {
        RigExecBakedResetPropertyResult(B, v);
        B.propertyChanged[v] = 0;
    }
    B.chainValid[c] = 0;
    B.chainFinal[c] = VtValue();
    RigExecBakedUnbindSplicedChain(&B, c);
    for (size_t part = 1; part <= n; ++part) {
        RigExecBakedStep &step = B.steps[steps[part - 1]];
        step.leaves.clear();
        step.overrideSlots.clear();
        step.lines.clear();
        step.failed = false;
        step.diagnostics.clear();
        NameStep(&B, steps[part - 1], c, part);
    }
    return true;
}

bool
Fill(Baked *program, const RigExecBakedWriters &writers, size_t c,
     const RigExecBakedChainSplice &splice,
     RigExecBakedReplacedValues *replaced, std::set<Source> *gained,
     std::string *why)
{
    Baked &B = *program;
    if (!RigExecBakedBindSplicedChain(&B, c, splice.target, splice.revisions,
                                      why))
        return false;
    Chain &chain = B.propertyChains[c];
    const size_t n = chain.revisions.size();
    chain.paths = RigExecBakedChannelPaths();
    chain.paths.prims.push_back(splice.target.GetPrimPath());
    chain.paths.routed.push_back(splice.target.GetPrimPath());
    chain.paths.named.push_back(splice.target);
    for (const Chain::Revision &r : chain.revisions)
        RigExecBakedAddPropertyMoverPaths(r.mover, &chain.paths);
    RigExecBakedFileChannelPaths(&B, chain.paths);
    B.chainTargets.insert(chain.target);
    B.hasPropertyChains = true;
    B.chainValid[c] = 0;
    B.chainFinal[c] = VtValue();
    std::vector<RigExecBakedStepRead> reads;
    const std::vector<uint32_t> steps = StepsOf(B, c);
    for (size_t part = 1; part <= n; ++part) {
        const uint32_t s = steps[part - 1];
        std::set<Source> sources;
        if (s == kRigExecInvalidIndex ||
            !ReadsOf(B, writers, s, c, part, &reads, &sources)) {
            *why = "a chain reads what no step writes";
            return false;
        }
        RigExecBakedStep &step = B.steps[s];
        step.leaves.clear();
        step.overrideSlots.clear();
        for (const Source &source : sources)
            (source.slot ? step.overrideSlots : step.leaves)
                .push_back(source.at);
        gained->insert(sources.begin(), sources.end());
        NameStep(&B, s, c, part);
    }
    if (!RigExecBakedReadsFit(B, reads) || !RigExecBakedAddReads(&B, reads)) {
        *why = "a chain reads what runs after its room";
        return false;
    }
    for (size_t part = 1; part <= n; ++part) {
        const RigExecNodeId node = RigExecNodeId(chain.firstNode + part - 1);
        replaced->mathOps[node] = uint32_t(chain.revisions[part - 1].op);
        replaced->nodes.insert(node);
        RigExecBakedSeedStep(&B, steps[part - 1]);
    }
    return true;
}

} // namespace

uint32_t
RigExecBakedWriters::Of(Domain domain, uint32_t slot) const
{
    if (!_listed) {
        _listed = true;
        // The first step to write a slot, as a search from the start finds.
        for (size_t i = _program.steps.size(); i-- > 0;)
            for (const RigExecBakedSlotRange &range :
                 _program.steps[i].writes) {
                if (range.domain != Domain::PropertyResult &&
                    range.domain != Domain::PoseWeight)
                    continue;
                std::vector<uint32_t> &writers =
                    range.domain == Domain::PropertyResult ? _results
                                                           : _poseWeights;
                if (writers.size() < range.end)
                    writers.resize(range.end, kRigExecInvalidIndex);
                std::fill(writers.begin() + range.begin,
                          writers.begin() + range.end, uint32_t(i));
            }
    }
    const std::vector<uint32_t> &writers =
        domain == Domain::PropertyResult ? _results : _poseWeights;
    return slot < writers.size() ? writers[slot] : kRigExecInvalidIndex;
}

void
RigExecBakedEditSourceWatch(Baked *program, const std::set<Source> &gained,
                            const std::set<Source> &lost)
{
    Baked &B = *program;
    std::set<uint32_t> ops;
    for (const auto *sources : {&gained, &lost})
        for (const Source &source : *sources)
            ops.insert(source.op);
    for (const uint32_t op : ops)
        Classify(&B, op);
    RigExecBakedSourceWatch &watch = B.sourceWatch;
    if (!watch.index)
        return;
    using Index = RigExecBakedSourceLeafIndex;
    auto index = std::make_shared<Index>(*watch.index);
    const bool held = watch.values.size() == index->entries.size() &&
                      watch.words.size() == index->entries.size();
    // The entries of the sources the edit names: the first of each, of the
    // many a character has.
    std::map<std::pair<bool, uint32_t>, uint32_t> entryOf;
    {
        std::set<std::pair<bool, uint32_t>> named;
        for (const auto *sources : {&gained, &lost})
            for (const Source &source : *sources)
                named.emplace(source.slot, source.at);
        for (size_t w = 0;
             w < index->entries.size() && entryOf.size() < named.size(); ++w) {
            const Index::Entry &entry = index->entries[w];
            if (entry.kind != Index::Kind::Head &&
                entry.kind != Index::Kind::Override)
                continue;
            const auto key =
                std::make_pair(entry.kind == Index::Kind::Override, entry.at);
            if (named.count(key))
                entryOf.emplace(key, uint32_t(w));
        }
    }
    // Per entry the edit touches: its readers, then the rows again.
    std::map<uint32_t, std::set<uint32_t>> readers;
    const auto of = [&](const Source &source,
                        bool make) -> std::set<uint32_t> * {
        auto found = entryOf.find({source.slot, source.at});
        if (found == entryOf.end()) {
            if (!make)
                return nullptr;
            const uint32_t w = uint32_t(index->entries.size());
            index->entries.push_back(
                {source.slot ? Index::Kind::Override : Index::Kind::Head, 0,
                 source.at});
            if (!source.slot)
                index->alwaysEntries.push_back(w);
            index->begin.push_back(index->begin.back());
            found = entryOf.emplace(std::make_pair(source.slot, source.at), w)
                        .first;
        }
        const uint32_t w = found->second;
        auto row = readers.find(w);
        if (row == readers.end())
            row = readers
                      .emplace(w, std::set<uint32_t>(
                                      index->ops.begin() + index->begin[w],
                                      index->ops.begin() + index->begin[w + 1]))
                      .first;
        return &row->second;
    };
    for (const Source &source : lost)
        if (std::set<uint32_t> *row = of(source, false))
            row->erase(source.op);
    for (const Source &source : gained)
        of(source, true)->insert(source.op);
    std::vector<uint32_t> begin(1, 0), rows;
    rows.reserve(index->ops.size() + gained.size());
    for (size_t w = 0; w + 1 < index->begin.size(); ++w) {
        const auto row = readers.find(uint32_t(w));
        if (row != readers.end())
            rows.insert(rows.end(), row->second.begin(), row->second.end());
        else
            rows.insert(rows.end(), index->ops.begin() + index->begin[w],
                        index->ops.begin() + index->begin[w + 1]);
        begin.push_back(uint32_t(rows.size()));
    }
    index->begin = std::move(begin);
    index->ops = std::move(rows);
    index->overrideEntry.resize(B.headOverrideSlots.size(), -1);
    for (const auto &[key, w] : entryOf)
        if (key.first && key.second < index->overrideEntry.size())
            index->overrideEntry[key.second] = int32_t(w);
    if (held) {
        watch.values.resize(index->entries.size());
        watch.words.resize(index->entries.size(), 0);
    }
    watch.index = std::move(index);
    for (const uint32_t op : ops)
        if (op < watch.exact.size())
            watch.exact[op] = 0;
    watch.standingStale = true;
}

bool
RigExecBakedChainsFit(const Baked &B, const std::vector<SdfPath> &gone,
                      const std::vector<RigExecBakedChainSplice> &chains)
{
    if (!B.editRoom || !B.opProgram || !B.opState || !B.stage ||
        B.roleMode != RigExecBakedRoleMode::Live)
        return false;
    std::map<size_t, int> room;
    size_t found = 0;
    for (const Chain &chain : B.propertyChains) {
        const bool goes = !chain.spare && std::find(gone.begin(), gone.end(),
                                                    chain.target) != gone.end();
        if (goes && OnlyBuilt(chain))
            return false;
        found += goes ? 1 : 0;
        if (chain.spare || goes)
            ++room[chain.revisions.size()];
    }
    if (found != gone.size())
        return false;
    for (const RigExecBakedChainSplice &chain : chains)
        if (--room[chain.revisions.size()] < 0)
            return false;
    return true;
}

bool
RigExecBakedSpliceChains(Baked *program, const std::vector<SdfPath> &gone,
                         const std::vector<RigExecBakedChainSplice> &made,
                         std::string *why)
{
    Baked &B = *program;
    if (gone.empty() && made.empty())
        return true;
    if (!RigExecBakedChainsFit(B, gone, made)) {
        *why = "the program keeps no room for the chains";
        return false;
    }
    const RigExecBakedWriters writers(B);
    std::set<Source> gained, lost;
    for (const SdfPath &target : gone)
        for (size_t c = 0; c < B.propertyChains.size(); ++c)
            if (!B.propertyChains[c].spare &&
                B.propertyChains[c].target == target &&
                !Empty(&B, writers, c, &lost, why))
                return false;
    // Clones share what is replaced already, so an edit makes a new table.
    auto replaced =
        B.replacedValues
            ? std::make_shared<RigExecBakedReplacedValues>(*B.replacedValues)
            : std::make_shared<RigExecBakedReplacedValues>();
    for (const RigExecBakedChainSplice &chain : made) {
        size_t c = 0;
        while (
            c < B.propertyChains.size() &&
            !(B.propertyChains[c].spare &&
              B.propertyChains[c].revisions.size() == chain.revisions.size()))
            ++c;
        if (c == B.propertyChains.size()) {
            *why = "the program keeps no room for the chains";
            return false;
        }
        if (!Fill(&B, writers, c, chain, replaced.get(), &gained, why))
            return false;
    }
    std::set<uint32_t> idle;
    for (const Source &source : lost)
        if (!source.slot)
            idle.insert(source.at);
    for (auto source = lost.begin(); source != lost.end();)
        if (gained.erase(*source))
            source = lost.erase(source);
        else
            ++source;
    RigExecBakedEditSourceWatch(&B, gained, lost);
    RigExecBakedUnfileIdleHeads(&B, idle);
    B.hasPropertyChains = false;
    for (const Chain &chain : B.propertyChains)
        B.hasPropertyChains = B.hasPropertyChains || !chain.spare;
    // The keys name the chains' targets, and nothing else of them.
    std::set<SdfPath> before(gone.begin(), gone.end()), after;
    for (const RigExecBakedChainSplice &chain : made)
        after.insert(chain.target);
    if (before != after)
        B.epilogue.keys = RigExecBakedMoveKeys(B, *B.epilogue.keys);
    B.replacedValues = replaced;
    ++B.spliceSerial;
    ++B.valueEditSerial;
    B.anyEdited = true;
    B.upstreamSetsBuilt = false;
    B.connectedSourcesFilled = false;
    if (!RigExecBakedBindRepins(B, B.opState->run.get())) {
        *why = "the op refused its operation";
        return false;
    }
    return true;
}

bool
RigExecBakedChainReadersSettled(Baked *program,
                                const std::set<SdfPath> &targets,
                                std::string *why)
{
    Baked &B = *program;
    std::map<SdfPath, int> chainOf;
    for (size_t c = 0; c < B.propertyChains.size(); ++c)
        if (!B.propertyChains[c].spare)
            chainOf.emplace(B.propertyChains[c].target, int(c));
    const auto settled = [&](const RigExecBakedWalkHop &hop, int reader) {
        if (!targets.count(hop.path))
            return true;
        const auto chain = chainOf.find(hop.path);
        const int expect = chain == chainOf.end() || chain->second == reader
                               ? -1
                               : chain->second;
        return hop.chain == expect || (hop.chain < 0 && hop.poseWeight >= 0);
    };
    const auto walked = [&](const RigExecBakedWalk &walk, int reader) {
        for (const auto *hops : {&walk.hops, &walk.doubleHops})
            for (const RigExecBakedWalkHop &hop : *hops)
                if (!settled(hop, reader))
                    return false;
        return true;
    };
    for (size_t c = 0; c < B.propertyChains.size(); ++c) {
        if (B.propertyChains[c].spare)
            continue;
        for (const Chain::Revision &r : B.propertyChains[c].revisions)
            for (const RigExecBakedWalk *walk :
                 {&r.enabled, &r.defaultWeight, &r.value, &r.minimum,
                  &r.maximum, &r.keys, &r.tangents, &r.pathPoints})
                if (!walked(*walk, int(c))) {
                    *why = "a chain reads a weight a chain came to write";
                    return false;
                }
    }
    std::vector<char> live(B.readerWalks.size(), 0);
    for (const RigExecBakedStep &step : B.steps)
        for (const int walk : step.readerWalks)
            if (walk >= 0 && size_t(walk) < live.size())
                live[size_t(walk)] = 1;
    for (size_t w = 0; w < live.size(); ++w)
        if (live[w] && !walked(B.readerWalks[w].walk, -1)) {
            *why = "a step reads a weight a chain came to write";
            return false;
        }
    for (const auto &field : B.weightFields)
        for (const RigExecBakedReaderWalk &reader : field.scalarReads)
            if (!walked(reader.walk, -1)) {
                *why = "a weight object reads a weight a chain came to write";
                return false;
            }
    // What a step keys by the weight alone: a typed leaf never meets a
    // chain, and a path leaf reads the chain's version or none.
    const size_t headBase = B.leafRefs.size() + B.pathLeafRefs.size();
    for (const SdfPath &target : targets) {
        const auto filed = B.leafByPath.find(target);
        if (filed == B.leafByPath.end())
            continue;
        const bool made = chainOf.count(target) > 0;
        for (const uint32_t id : filed->second) {
            if (id >= headBase)
                continue;
            if (id < B.leafRefs.size()) {
                *why = "a step reads a weight a chain came to write";
                return false;
            }
            const RigExecBakedPathLeafRef &ref =
                B.pathLeafRefs[id - B.leafRefs.size()];
            if (ref.owner != RigExecBakedPathLeafOwner::Revision) {
                *why = "a step reads a weight a chain came to write";
                return false;
            }
            const RigExecBakedPathLeaves &leaves =
                B.chains[ref.a].revisions[ref.b].leaves;
            const size_t k = ref.key;
            const RigExecRevisionLeafKey &key = leaves.decl.keys[k];
            const bool versioned =
                made && key.path == target &&
                key.time == RigExecRevisionLeafTime::AtTime &&
                key.flavour != RigExecRevisionLeafFlavour::Raw;
            if (key.path != target ||
                (leaves.exactVersions[k] >= 0) != versioned ||
                (!made && leaves.walks[k] >= 0)) {
                *why = "a shape reads a weight a chain came to write";
                return false;
            }
        }
    }
    return true;
}

} // namespace rigExec
