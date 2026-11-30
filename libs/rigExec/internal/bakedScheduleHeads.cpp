#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/internal/bakedOpGraph.h"
#include "bakedSchedule.h"
#include "bakedOpGraph.h"
#include "rigExecEvalCore/closure.h"
#include "rigExecScene/solverProgram.h"
#include "rigExec/internal/bakedExecCrossCheckRows.h"

#include "rigExec/internal/bakedTrace.h"
#include "rigExec/internal/bodyPurity.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/profiler.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/value.h"
#include "pxr/base/work/dispatcher.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/base/work/withScopedParallelism.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace rigExec {

// The head tier.

namespace {

constexpr size_t kHeadDomainCount = RigExecBakedSlotDomainCount;

// Per head domain, the head step writing each slot (-1 for none); a slot
// with two writers keeps the first, and `*duplicate` names the slot.
std::array<std::vector<int>, kHeadDomainCount>
HeadWriters(const RigExecBakedProgramImpl &B, std::string *duplicate)
{
    std::array<std::vector<int>, kHeadDomainCount> writers;
    for (size_t i = 0; i < B.steps.size(); ++i) {
        if (!B.steps[i].isHead)
            continue;
        for (const RigExecBakedSlotRange &range : B.steps[i].writes) {
            std::vector<int> &table = writers[size_t(range.domain)];
            if (table.size() < range.end) {
                table.resize(range.end, -1);
            }
            for (uint32_t slot = range.begin; slot < range.end; ++slot) {
                if (table[slot] >= 0) {
                    if (duplicate && duplicate->empty()) {
                        *duplicate = std::string("head ") +
                                     RigExecBakedSlotDomainName(range.domain) +
                                     " slot " + std::to_string(slot) +
                                     " has more than one head producer";
                    }
                    continue;
                }
                table[slot] = int(i);
            }
        }
    }
    return writers;
}

} // namespace

bool
RigExecBakedValidateHeadTier(const RigExecBakedProgramImpl &B,
                             std::string *error)
{
    const auto heads = RigExecBakedHeadIndices(B);
    size_t count = 0;
    std::string first;
    const auto add = [&](const std::string &violation) {
        if (count++ == 0) {
            first = violation;
        }
    };
    for (const auto &step : B.steps) {
        if (const int f = RigExecBakedWeightFieldOf(B, step); f >= 0) {
            if (size_t(f) >= B.weightFields.size()) {
                add("WeightField step " + step.label +
                    " names an invalid field");
                continue;
            }
            const auto &field = B.weightFields[size_t(f)];
            if (field.object < 0 ||
                size_t(field.object) >= B.weightObjects.size())
                add("WeightField step " + step.label +
                    " names an invalid weight object");
            if (field.scalarReads.size() != field.scalarObjects.size() ||
                field.scalarReads.size() != field.scalarMembers.size())
                add("WeightField step " + step.label +
                    " has inconsistent scalar provenance");
            const auto own =
                RigExecBakedOne(RigExecBakedSlotDomain::WeightField, f);
            const int node = B.opNodeOrigins[size_t(step.object)].part;
            const bool root = size_t(node) + 1 == field.nodeObjects.size();
            const std::vector<char> objects =
                RigExecBakedWeightFieldNodeObjects(B, f, node);
            if (root != (std::find(step.writes.begin(), step.writes.end(),
                                   own) != step.writes.end()))
                add("WeightField step " + step.label +
                    (root ? " does not write its field"
                          : " writes a field it does not finish"));
            if (field.form ==
                RigExecBakedProgramImpl::WeightField::Form::EnvelopeProperty) {
                if (field.consumer < 0 ||
                    size_t(field.consumer) >= B.propertyChains.size() ||
                    field.part <= 0 ||
                    size_t(field.part) >
                        B.propertyChains[size_t(field.consumer)]
                            .revisions.size() ||
                    B.propertyChains[size_t(field.consumer)]
                            .revisions[size_t(field.part - 1)]
                            .weightField != f)
                    add("WeightField step " + step.label +
                        " has no matching property consumer");
            } else if (field.form == RigExecBakedProgramImpl::WeightField::
                                         Form::EnvelopeConstraint) {
                if (field.consumer < 0 ||
                    size_t(field.consumer) >= B.walkSteps.size()) {
                    add("WeightField step " + step.label +
                        " names an invalid constraint consumer");
                } else {
                    const auto &walk = B.walkSteps[size_t(field.consumer)];
                    if (walk.solverBatch || walk.index < 0 ||
                        size_t(walk.index) >= B.constraints.size() ||
                        B.constraints[size_t(walk.index)].weightField != f)
                        add("WeightField step " + step.label +
                            " has no matching constraint consumer");
                }
            } else if (field.form ==
                       RigExecBakedProgramImpl::WeightField::Form::Revision) {
                if (field.consumer < 0 ||
                    size_t(field.consumer) >= B.revisionIndex.size()) {
                    add("WeightField step " + step.label +
                        " names an invalid revision consumer");
                } else {
                    const auto [chain, part] =
                        B.revisionIndex[size_t(field.consumer)];
                    const auto covers = [&](RigExecBakedSlotDomain domain,
                                            uint32_t slot) {
                        return std::any_of(
                            step.reads.begin(), step.reads.end(),
                            [&](const RigExecBakedSlotRange &range) {
                                return range.domain == domain &&
                                       slot >= range.begin && slot < range.end;
                            });
                    };
                    if (!covers(RigExecBakedSlotDomain::ChainBase,
                                uint32_t(chain)))
                        add("WeightField step " + step.label +
                            " omits its entering base");
                    // An op chain's entering version is its groups' slots.
                    const auto &geom = B.chains[size_t(chain)];
                    if (RigExecBakedWeightFieldNodeReadsChain(B, f, objects)) {
                        std::vector<RigExecBakedSlotRange> groups;
                        for (size_t g = 0; g + 1 < geom.groupBounds.size(); ++g)
                            RigExecBakedDeclareGroupRead(B, chain, size_t(part),
                                                         g, &groups);
                        for (const RigExecBakedSlotRange &read : groups)
                            if (!covers(read.domain, read.begin))
                                add("WeightField step " + step.label +
                                    " omits an entering group");
                    }
                    if (B.chains[chain].revisions[part].weightField != f)
                        add("WeightField step " + step.label +
                            " has no matching revision consumer");
                }
            } else
                add("WeightField step " + step.label +
                    " has an unknown consumer form");
            for (size_t r = 0; r < field.scalarReads.size(); ++r) {
                if (!objects[size_t(field.scalarObjects[r])])
                    continue;
                for (uint32_t version : field.scalarReads[r].versions) {
                    const auto declared = RigExecBakedOne(
                        RigExecBakedSlotDomain::PropertyResult, int(version));
                    if (std::find(step.reads.begin(), step.reads.end(),
                                  declared) == step.reads.end())
                        add("WeightField step " + step.label +
                            " omits an oracle property version");
                }
            }
            for (int object : field.objects) {
                const int slot = B.weightObjects[size_t(object)].providerSlot;
                if (slot < 0 || !objects[size_t(object)])
                    continue;
                if (size_t(slot) >= B.paths.size()) {
                    add("WeightField step " + step.label +
                        " names an invalid placement slot");
                    continue;
                }
                const auto domain =
                    field.placementPhase ==
                            RigExecBakedProgramImpl::WeightField::
                                PlacementPhase::Base
                        ? RigExecBakedSlotDomain::WeightFramesBase
                        : RigExecBakedSlotDomain::WeightFrames;
                const auto declared = RigExecBakedOne(domain, slot);
                if (std::find(step.reads.begin(), step.reads.end(), declared) ==
                    step.reads.end())
                    add("WeightField step " + step.label +
                        " omits its placement read");
            }
        }
        const RigExecBakedStepIdentity identity =
            RigExecBakedIdentityOf(B, step);
        const bool headKind =
            RigExecBakedPropertyPartOf(B, step, nullptr, nullptr) ||
            identity.kind == RigExecBakedOpOriginKind::RestCompose ||
            identity.kind == RigExecBakedOpOriginKind::LadderCompose ||
            (RigExecBakedWeightFieldOf(B, step) >= 0 &&
             B.weightFields[size_t(RigExecBakedWeightFieldOf(B, step))].form !=
                 RigExecBakedProgramImpl::WeightField::Form::Revision);
        if (step.isHead != headKind)
            add("step " + step.label + " has inconsistent head kind");
    }
    std::string duplicate;
    const auto writers = HeadWriters(B, &duplicate);
    if (!duplicate.empty()) {
        add(duplicate);
    }
    std::vector<size_t> position(B.steps.size(), B.steps.size());
    for (size_t p = 0; p < heads.size(); ++p) {
        if (heads[p] < position.size()) {
            position[heads[p]] = p;
        }
    }
    for (size_t p = 0; p < heads.size(); ++p) {
        const uint32_t index = heads[p];
        if (index >= B.steps.size()) {
            add("head order names step " + std::to_string(index) +
                ", which does not exist");
            continue;
        }
        const RigExecBakedStep &step = B.steps[index];
        const auto contains = [](const auto &ranges,
                                 RigExecBakedSlotDomain domain, uint32_t id) {
            return std::any_of(
                ranges.begin(), ranges.end(), [&](const auto &r) {
                    return r.domain == domain && r.begin <= id && id < r.end;
                });
        };
        size_t propertyChain = 0, propertyPart = 0;
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        const bool composeHead =
            id.kind == RigExecBakedOpOriginKind::RestCompose ||
            id.kind == RigExecBakedOpOriginKind::LadderCompose;
        if (step.isHead && step.kind == RigExecBakedStepKind::OpNode &&
            !composeHead &&
            !RigExecBakedPropertyPartOf(B, step, &propertyChain,
                                        &propertyPart)) {
            add("head step " + step.label + " runs no property revision");
            continue;
        }
        if (step.kind == RigExecBakedStepKind::OpNode && step.isHead &&
            !composeHead) {
            const auto &chain = B.propertyChains[propertyChain];
            const uint32_t own = chain.versionBase + uint32_t(propertyPart);
            std::set<uint32_t> expected{own};
            if (propertyPart == 1)
                expected.insert(chain.versionBase);
            for (const uint32_t r : chain.records) {
                if (r >= B.propertyRecords.size()) {
                    add("head step " + step.label +
                        " has an invalid phased record");
                    continue;
                }
                const auto &record = B.propertyRecords[r];
                const size_t applied =
                    std::min(record.applied, chain.revisions.size());
                if (applied == propertyPart ||
                    (propertyPart == 1 && applied == 0))
                    expected.insert(record.id);
            }
            std::set<uint32_t> actual;
            for (const auto &range : step.writes) {
                if (range.domain != RigExecBakedSlotDomain::PropertyResult) {
                    add("head step " + step.label +
                        " writes a non-property domain");
                    continue;
                }
                for (uint32_t id = range.begin; id < range.end; ++id)
                    actual.insert(id);
            }
            if (actual != expected)
                add("head step " + step.label +
                    " does not write exactly its version and owned records");
            if (propertyPart > 1 &&
                !contains(step.reads, RigExecBakedSlotDomain::PropertyResult,
                          own - 1))
                add("head step " + step.label +
                    " omits its predecessor property version");
        } else if (composeHead) {
            if (id.object < 0 || size_t(id.object) >= B.composeGroups.size()) {
                add("head step " + step.label +
                    " has an invalid compose group");
                continue;
            }
            const auto &group = B.composeGroups[size_t(id.object)];
            const auto domain = id.kind == RigExecBakedOpOriginKind::RestCompose
                                    ? RigExecBakedSlotDomain::Rest
                                    : RigExecBakedSlotDomain::Ladder;
            if (id.part != (domain == RigExecBakedSlotDomain::Rest ? 0 : 1) ||
                step.writes.size() != 1 || step.writes[0].domain != domain ||
                step.writes[0].begin != uint32_t(group.begin) ||
                step.writes[0].end != uint32_t(group.end))
                add("head step " + step.label +
                    " does not write its complete compose group");
            const auto require = [&](RigExecBakedSlotDomain input, int slot) {
                if (slot >= 0 && size_t(slot) < B.paths.size() &&
                    !contains(step.reads, input, uint32_t(slot)))
                    add("head step " + step.label + " omits required " +
                        RigExecBakedSlotDomainName(input) + " slot " +
                        std::to_string(slot));
            };
            for (int slot = std::max(0, group.begin);
                 slot < std::min(int(B.paths.size()), group.end); ++slot) {
                if (domain == RigExecBakedSlotDomain::Ladder)
                    require(RigExecBakedSlotDomain::Rest, slot);
                if (size_t(slot) >= B.slotKind.size() ||
                    B.slotKind[size_t(slot)] !=
                        RigExecBakedSlotKind::FirstFramePose ||
                    size_t(slot) >= B.parent.size())
                    continue;
                const int parent = B.parent[size_t(slot)];
                if (parent < group.begin || parent >= group.end) {
                    require(RigExecBakedSlotDomain::Rest, parent);
                    if (domain == RigExecBakedSlotDomain::Ladder)
                        require(RigExecBakedSlotDomain::Ladder, parent);
                }
            }
        }
        // Completeness: every chain target or record consumer a walk of a
        // property revision meets is declared.
        if (!RigExecBakedPropertyPartOf(B, step, &propertyChain,
                                        &propertyPart)) {
            continue;
        }
        const RigExecBakedPropertyChain &chain =
            B.propertyChains[propertyChain];
        const auto declares = [&step](uint32_t id) {
            for (const RigExecBakedSlotRange &range : step.reads) {
                if (range.domain == RigExecBakedSlotDomain::PropertyResult &&
                    range.begin <= id && id < range.end) {
                    return true;
                }
            }
            return false;
        };
        const RigExecBakedPropertyChain::Revision &r =
            chain.revisions[propertyPart - 1];
        for (const RigExecBakedWalk *walk :
             {&r.enabled, &r.defaultWeight, &r.value, &r.minimum, &r.maximum,
              &r.keys, &r.tangents, &r.pathPoints}) {
            for (const std::vector<RigExecBakedWalkHop> *hops :
                 {&walk->hops, &walk->doubleHops}) {
                for (const RigExecBakedWalkHop &hop : *hops) {
                    if (hop.chain >= 0 &&
                        size_t(hop.chain) < B.propertyChains.size()) {
                        const RigExecBakedPropertyChain &other =
                            B.propertyChains[size_t(hop.chain)];
                        if (!declares(other.versionBase +
                                      uint32_t(other.revisions.size()))) {
                            add("walk " + hop.path.GetString() +
                                " meets chain target without declaring it");
                        }
                    }
                    if (hop.record >= 0 &&
                        size_t(hop.record) < B.propertyRecords.size() &&
                        !declares(B.propertyRecords[size_t(hop.record)].id)) {
                        add("walk " + hop.path.GetString() +
                            " meets record without declaring it");
                    }
                }
            }
        }
    }
    const auto &propertyWriters =
        writers[size_t(RigExecBakedSlotDomain::PropertyResult)];
    for (uint32_t id = 0; id < B.propertyVersionCount; ++id)
        if (id >= propertyWriters.size() || propertyWriters[id] < 0)
            add("property version " + std::to_string(id) +
                " has no head producer");
    if (heads.size() != std::count_if(B.steps.begin(), B.steps.end(),
                                      [](const auto &s) { return s.isHead; })) {
        add("the head order holds " + std::to_string(heads.size()) + " of " +
            std::to_string(B.steps.size()) + " head step(s)");
    }
    if (count == 0) {
        return true;
    }
    if (error) {
        *error = first;
        if (count > 1) {
            *error += " (and " + std::to_string(count - 1) + " more)";
        }
    }
    return false;
}

bool
RigExecBakedValidateHeadReads(const RigExecBakedProgramImpl &B,
                              std::string *error)
{
    size_t count = 0;
    std::string first;
    const auto add = [&](const std::string &violation) {
        if (count++ == 0) {
            first = violation;
        }
    };
    const auto writers = HeadWriters(B, nullptr);
    const auto producedIn = [&writers](RigExecBakedSlotDomain domain,
                                       uint32_t id) {
        const std::vector<int> &table = writers[size_t(domain)];
        return id < table.size() && table[id] >= 0;
    };
    const auto produced = [&producedIn](uint32_t id) {
        return producedIn(RigExecBakedSlotDomain::PropertyResult, id);
    };
    for (const RigExecBakedStep &step : B.steps) {
        if (step.isHead)
            continue;
        const auto declares = [&step](uint32_t id) {
            for (const RigExecBakedSlotRange &range : step.reads) {
                if (range.domain == RigExecBakedSlotDomain::PropertyResult &&
                    range.begin <= id && id < range.end) {
                    return true;
                }
            }
            return false;
        };
        for (const RigExecBakedSlotRange &range : step.reads) {
            if (!RigExecBakedIsHeadDomain(range.domain))
                continue;
            for (uint32_t id = range.begin; id < range.end; ++id) {
                if (!producedIn(range.domain, id)) {
                    add("step " + step.label + " reads " +
                        RigExecBakedSlotDomainName(range.domain) + " slot " +
                        std::to_string(id) + ", which no head step writes");
                }
            }
        }
        for (const auto &required : RigExecBakedRequiredRestReads(B, step)) {
            for (uint32_t id = required.begin; id < required.end; ++id) {
                const bool declared = std::any_of(
                    step.reads.begin(), step.reads.end(), [&](const auto &r) {
                        return r.domain == required.domain && r.begin <= id &&
                               id < r.end;
                    });
                if (!declared)
                    add("step " + step.label + " omits required " +
                        RigExecBakedSlotDomainName(required.domain) + " slot " +
                        std::to_string(id));
            }
        }
        // Completeness: every chain target or record consumer a walk the
        // step reads meets is declared.
        for (const int walk : step.readerWalks) {
            if (walk < 0 || size_t(walk) >= B.readerWalks.size()) {
                add("step " + step.label + " names reader walk " +
                    std::to_string(walk) + ", which does not exist");
                continue;
            }
            const RigExecBakedReaderWalk &reader = B.readerWalks[size_t(walk)];
            for (const std::vector<RigExecBakedWalkHop> *hops :
                 {&reader.walk.hops, &reader.walk.doubleHops}) {
                for (const RigExecBakedWalkHop &hop : *hops) {
                    if (hop.chain >= 0 &&
                        size_t(hop.chain) < B.propertyChains.size()) {
                        const RigExecBakedPropertyChain &chain =
                            B.propertyChains[size_t(hop.chain)];
                        if (!declares(chain.versionBase +
                                      uint32_t(chain.revisions.size()))) {
                            add("walk " + hop.path.GetString() +
                                " meets chain target without declaring it");
                        }
                    }
                    if (hop.record >= 0 &&
                        size_t(hop.record) < B.propertyRecords.size() &&
                        !declares(B.propertyRecords[size_t(hop.record)].id)) {
                        add("walk " + hop.path.GetString() +
                            " meets record without declaring it");
                    }
                }
            }
        }
    }
    for (size_t slot = 0; slot < B.avarHeadReads.size(); ++slot) {
        for (const uint32_t id : B.avarHeadReads[slot]) {
            if (!produced(id)) {
                add("avar slot " + std::to_string(slot) +
                    " reads PropertyVersion slot " + std::to_string(id) +
                    ", which no head step writes");
            }
        }
    }
    if (count == 0) {
        return true;
    }
    if (error) {
        *error = first;
        if (count > 1) {
            *error += " (and " + std::to_string(count - 1) + " more)";
        }
    }
    return false;
}

void
RigExecBakedPrepareHeadOps(RigExecBakedProgramImpl *program)
{
    auto &B = *program;
    std::fill(B.propertyChanged.begin(), B.propertyChanged.end(), uint8_t(0));
    for (int slot : B.restMoved)
        B.restChanged[size_t(slot)] = 0;
    for (int slot : B.ladderMoved)
        B.ladderChanged[size_t(slot)] = 0;
    B.restMoved.clear();
    B.ladderMoved.clear();
    for (auto &field : B.weightFields)
        field.changed = false;
}
void
RigExecBakedFinishHeadOp(RigExecBakedProgramImpl *B,
                         const RigExecBakedStep &step)
{
    size_t chain = 0, part = 0;
    if (!RigExecBakedPropertyPartOf(*B, step, &chain, &part))
        return;
    RigExecBakedFinishPropertyStep(B, chain, part);
}
std::vector<RigExecBakedClusterSet>
RigExecBakedHeadOpSeeds(const RigExecBakedProgramImpl &B)
{
    const auto heads = RigExecBakedHeadIndices(B);
    const size_t clusters = B.clustering.clusters.size();
    std::vector<RigExecBakedClusterSet> seeds(B.steps.size());
    // Reverse head order: every successor's set is final before a
    // predecessor unions it.
    for (size_t k = heads.size(); k-- > 0;) {
        const uint32_t i = heads[k];
        const RigExecBakedStep &step = B.steps[i];
        RigExecBakedClusterSet &set = seeds[i];
        set.Resize(clusters);
        const auto readers = [&](const std::vector<std::vector<int>> &table,
                                 uint32_t id) {
            if (id >= table.size()) {
                return;
            }
            for (const int reader : table[id]) {
                if (reader >= 0 && size_t(reader) < B.steps.size()) {
                    set.Set(B.steps[size_t(reader)].cluster);
                }
            }
        };
        for (const RigExecBakedSlotRange &range : step.writes) {
            for (uint32_t id = range.begin; id < range.end; ++id) {
                switch (range.domain) {
                case RigExecBakedSlotDomain::PropertyResult:
                    readers(B.cones.headReaders, id);
                    break;
                case RigExecBakedSlotDomain::Rest:
                    readers(B.cones.restReaders, id);
                    break;
                case RigExecBakedSlotDomain::Ladder:
                    readers(B.cones.ladderReaders, id);
                    break;
                case RigExecBakedSlotDomain::WeightField:
                    readers(B.cones.fieldReaders, id);
                    break;
                }
            }
        }
        for (const uint32_t succ : step.succs) {
            set.Union(seeds[succ]);
        }
    }
    return seeds;
}

std::vector<int>
RigExecBakedHeadSeedsFrom(const RigExecBakedProgramImpl &B,
                          const std::vector<RigExecBakedClusterSet> &opSeeds,
                          const std::vector<uint32_t> &ops)
{
    RigExecBakedClusterSet set;
    set.Resize(B.clustering.clusters.size());
    for (const uint32_t op : ops) {
        if (op < opSeeds.size()) {
            set.Union(opSeeds[op]);
        }
    }
    std::vector<int> out;
    for (size_t c = 0; c < B.clustering.clusters.size(); ++c) {
        if (set.Test(int(c))) {
            out.push_back(int(c));
        }
    }
    return out;
}

std::vector<uint32_t>
RigExecBakedHeadOpsReading(const RigExecBakedProgramImpl &B, int index)
{
    std::vector<uint32_t> ops;
    if (index < 0 || size_t(index) >= B.leafOfOverride.size() ||
        B.leafOfOverride[size_t(index)] < 0) {
        return ops;
    }
    const uint32_t leaf = uint32_t(B.leafOfOverride[size_t(index)]);
    for (size_t i = 0; i < B.steps.size(); ++i) {
        if (!B.steps[i].isHead)
            continue;
        const std::vector<uint32_t> &leaves = B.steps[i].bindingLeaves;
        if (std::find(leaves.begin(), leaves.end(), leaf) != leaves.end()) {
            ops.push_back(uint32_t(i));
        }
    }
    return ops;
}

std::vector<int>
RigExecBakedHeadSeeds(const RigExecBakedProgramImpl &B, int index)
{
    return RigExecBakedHeadSeedsFrom(B, RigExecBakedHeadOpSeeds(B),
                                     RigExecBakedHeadOpsReading(B, index));
}

} // namespace rigExec
