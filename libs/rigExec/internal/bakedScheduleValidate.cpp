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

// Validation.
// The sweep sees only writers it has already passed, so a read whose
// producer comes later, or never, leaves no trace in the edges. Build asks
// here instead, once, before any executor is handed the program.

namespace {

/// What the validator found: the first violation in full, and how many.
struct GraphViolations {
    std::string first;
    size_t count = 0;

    void Add(std::string line)
    {
        if (count++ == 0) {
            first = std::move(line);
        }
    }
};

std::string
NameStep(const RigExecBakedProgramImpl &B, int index)
{
    std::string out = "step " + std::to_string(index);
    if (index >= 0 && size_t(index) < B.steps.size() &&
        !B.steps[size_t(index)].label.empty()) {
        out += " (" + B.steps[size_t(index)].label + ")";
    }
    return out;
}

bool
SortedUnique(const std::vector<int> &values)
{
    return std::adjacent_find(values.begin(), values.end(),
                              std::greater_equal<int>()) == values.end();
}

bool
SortedContains(const std::vector<int> &values, int value)
{
    return std::binary_search(values.begin(), values.end(), value);
}

/// The commit a constraint or PoseCommit op step works on, or -1.
int
CommitStepObject(const RigExecBakedProgramImpl &B, const RigExecBakedStep &step)
{
    const RigExecBakedOpOrigin *origin = RigExecBakedOriginOf(B, step);
    if (origin && origin->family == RigExecBakedOpFamily::PoseCommit)
        return origin->object;
    if (origin && origin->family == RigExecBakedOpFamily::Constraint)
        return origin->part < 0 ? origin->object : -1;
    return -1;
}

/// preds point backward and succs forward, each sorted, unique and the
/// inverse of the other.
void
ValidateStepEdges(const RigExecBakedProgramImpl &B, GraphViolations *out)
{
    const int count = int(B.steps.size());
    for (int index = 0; index < count; ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        if (!SortedUnique(step.preds) || !SortedUnique(step.succs)) {
            out->Add(NameStep(B, index) +
                     " lists an edge out of order or twice");
            continue;
        }
        for (const int pred : step.preds) {
            if (pred < 0 || pred >= index) {
                out->Add(NameStep(B, index) + " depends on " +
                         NameStep(B, pred) +
                         ", which is not earlier in program order");
            } else if (!SortedContains(B.steps[size_t(pred)].succs, index)) {
                out->Add(NameStep(B, index) + " depends on " +
                         NameStep(B, pred) +
                         ", which does not list it as a successor");
            }
        }
        for (const int succ : step.succs) {
            if (succ <= index || succ >= count) {
                out->Add(NameStep(B, index) + " names successor " +
                         NameStep(B, succ) +
                         ", which is not later in program order");
            } else if (!SortedContains(B.steps[size_t(succ)].preds, index)) {
                out->Add(NameStep(B, index) + " names successor " +
                         NameStep(B, succ) + ", which does not depend on it");
            }
        }
    }
}

bool
IsDeclaredSeedOrExcluded(const RigExecBakedProgramImpl &B,
                         RigExecBakedSlotDomain domain, uint32_t entry)
{
    if ((domain == RigExecBakedSlotDomain::PoseFin ||
         domain == RigExecBakedSlotDomain::PoseBase) &&
        entry < B.paths.size() &&
        std::find(B.xformSlots.begin(), B.xformSlots.end(), int(entry)) !=
            B.xformSlots.end())
        return true;
    for (const auto id : B.opAdapter.excludedValues) {
        if (id >= B.opAdapter.values.size())
            continue;
        const auto &value = B.opAdapter.values[size_t(id)];
        if (value.domain == uint32_t(domain) && value.slot == entry)
            return true;
    }
    return false;
}

/// Every slot read in a domain the prologue does not fill has a writer at a
/// strictly lower index.
// Solver input requirements are declared semantic edges, independent of typed
// numerical reads. Validate their captured identities before inspecting the
// generated dependency graph; a generated pred is not authority.
void
ValidateSemanticRequirements(const RigExecBakedProgramImpl &B,
                             GraphViolations *out)
{
    std::map<std::string, int> active;
    for (size_t i = 0; i < B.steps.size(); ++i)
        if (!B.steps[i].descriptorKey.empty() &&
            !active.emplace(B.steps[i].descriptorKey, int(i)).second)
            out->Add(NameStep(B, int(i)) + " repeats a descriptor key");
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const auto &step = B.steps[i];
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        if (id.kind != RigExecBakedOpOriginKind::Solve) {
            if (!step.semanticPredecessorKeys.empty())
                out->Add(NameStep(B, int(i)) +
                         " declares solver requirements on another body");
            continue;
        }
        if (id.object < 0 || size_t(id.object) >= B.solvers.size())
            continue;
        const auto &solver = B.solvers[size_t(id.object)];
        // Pure numerical fixtures have no authored relationship metadata.
        if (solver.solveDescriptorKey.empty() &&
            solver.relationshipRequirements.empty() &&
            step.semanticPredecessorKeys.empty())
            continue;
        if (!solver.solveDescriptorKey.empty() &&
            solver.solveDescriptorKey != step.descriptorKey)
            out->Add(NameStep(B, int(i)) +
                     " differs from its solver descriptor identity");
        const auto ports = RigExecSolverRelationshipPorts(solver.kind);
        std::set<std::pair<std::string, int>> seen;
        std::map<std::string, size_t> portCounts;
        std::vector<std::string> required;
        for (const auto &requirement : solver.relationshipRequirements) {
            if (std::find(ports.begin(), ports.end(), requirement.first) ==
                    ports.end() ||
                !seen.insert(requirement).second ||
                (requirement.first != SchemaAttrText::rigExecControls &&
                 !(solver.kind == RigExecSolverKind::Ribbon &&
                   requirement.first != SchemaAttrText::rigExecDriverCurve) &&
                 ++portCounts[requirement.first] > 1) ||
                requirement.second < 0 ||
                size_t(requirement.second) >= B.solvers.size()) {
                out->Add(NameStep(B, int(i)) +
                         " has an invalid solver relationship requirement");
                continue;
            }
            if (solver.kind == RigExecSolverKind::BlendPointFrames &&
                ((requirement.first == SchemaAttrText::rigExecInputA &&
                  requirement.second != solver.inA) ||
                 (requirement.first == SchemaAttrText::rigExecInputB &&
                  requirement.second != solver.inB)))
                out->Add(
                    NameStep(B, int(i)) +
                    " has a relationship differing from its aggregate binding");
            const auto &source = B.solvers[size_t(requirement.second)];
            if (source.solveDescriptorKey.empty()) {
                out->Add(NameStep(B, int(i)) +
                         " requires a solver with no descriptor identity");
                continue;
            }
            required.push_back(source.solveDescriptorKey);
            const auto found = active.find(source.solveDescriptorKey);
            if (found != active.end()) {
                const RigExecBakedStepIdentity producer =
                    RigExecBakedIdentityOf(B, B.steps[size_t(found->second)]);
                if (producer.kind != RigExecBakedOpOriginKind::Solve ||
                    producer.object != requirement.second ||
                    !SortedContains(step.preds, found->second))
                    out->Add(NameStep(B, int(i)) +
                             " omits its declared solver prerequisite");
            } else if (!IsDeclaredSeedOrExcluded(
                           B, RigExecBakedSlotDomain::Aggregate,
                           uint32_t(requirement.second)) ||
                       !IsDeclaredSeedOrExcluded(
                           B, RigExecBakedSlotDomain::Candidates,
                           uint32_t(requirement.second)))
                out->Add(
                    NameStep(B, int(i)) +
                    " requires a solver that is neither active nor excluded");
        }
        if (solver.kind == RigExecSolverKind::BlendPointFrames) {
            if (solver.inA >= 0 &&
                !seen.count({SchemaAttrText::rigExecInputA, solver.inA}))
                out->Add(NameStep(B, int(i)) +
                         " omits its inputA relationship requirement");
            if (solver.inB >= 0 &&
                !seen.count({SchemaAttrText::rigExecInputB, solver.inB}))
                out->Add(NameStep(B, int(i)) +
                         " omits its inputB relationship requirement");
        }
        std::sort(required.begin(), required.end());
        required.erase(std::unique(required.begin(), required.end()),
                       required.end());
        if (step.semanticPredecessorKeys != required)
            out->Add(NameStep(B, int(i)) +
                     " differs from its declared solver prerequisites");
    }
}

void
ValidateSlotProducers(const RigExecBakedProgramImpl &B, GraphViolations *out)
{
    const auto checked = [](RigExecBakedSlotDomain domain) {
        return !RigExecBakedIsSourceDomain(domain);
    };
    for (int index = 0; index < int(B.steps.size()); ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        for (const auto *ranges : {&step.reads, &step.writes}) {
            for (const RigExecBakedSlotRange &range : *ranges) {
                if (range.domain ==
                        RigExecBakedSlotDomain::RequiredStageFramesAdmission &&
                    (range.begin != 0 || range.end != 1 ||
                     ranges == &step.writes))
                    out->Add(NameStep(B, index) +
                             " has an invalid source-only stage-frame "
                             "admission range");
            }
        }
    }
    // The lowest step whose declared writes cover each slot; -1 for none.
    std::array<std::vector<int>, RigExecBakedSlotDomainCount> firstWriter;
    for (int index = 0; index < int(B.steps.size()); ++index) {
        for (const RigExecBakedSlotRange &write :
             B.steps[size_t(index)].writes) {
            if (!checked(write.domain) || write.IsEmpty()) {
                continue;
            }
            std::vector<int> &table = firstWriter[size_t(write.domain)];
            if (table.size() < write.end) {
                table.resize(write.end, -1);
            }
            for (uint32_t slot = write.begin; slot < write.end; ++slot) {
                if (table[slot] < 0) {
                    table[slot] = index;
                }
            }
        }
    }
    for (int index = 0; index < int(B.steps.size()); ++index) {
        for (const RigExecBakedSlotRange &read : B.steps[size_t(index)].reads) {
            if (read.IsEmpty()) {
                continue;
            }
            // Formatted only for a violation: this runs over every read of
            // every step at each Build.
            const auto range = [&read]() {
                return std::string(RigExecBakedSlotDomainName(read.domain)) +
                       "[" + std::to_string(read.begin) + "," +
                       std::to_string(read.end) + ")";
            };
            if (!checked(read.domain)) {
                continue;
            }
            const std::vector<int> &table = firstWriter[size_t(read.domain)];
            uint32_t bad = 0, firstBad = 0;
            int badWriter = -1;
            for (uint32_t slot = read.begin; slot < read.end; ++slot) {
                const int writer = slot < table.size() ? table[slot] : -1;
                if (writer >= 0 && writer < index) {
                    if (!SortedContains(B.steps[size_t(index)].preds, writer))
                        out->Add(NameStep(B, index) + " reads " +
                                 RigExecBakedSlotDomainName(read.domain) + "[" +
                                 std::to_string(slot) +
                                 "] without an edge from its producer " +
                                 NameStep(B, writer));
                    continue;
                }
                if (writer < 0 &&
                    IsDeclaredSeedOrExcluded(B, read.domain, slot))
                    continue;
                if (bad++ == 0) {
                    firstBad = slot;
                    badWriter = writer;
                }
            }
            if (bad == 0) {
                continue;
            }
            std::string line = NameStep(B, index) + " reads " +
                               RigExecBakedSlotDomainName(read.domain) + "[" +
                               std::to_string(firstBad) + "]";
            line += badWriter < 0
                        ? ", which no step writes"
                        : ", which no step before it writes (the first "
                          "writer is " +
                              NameStep(B, badWriter) + ")";
            if (bad > 1) {
                line += "; " + std::to_string(bad) + " slots of " + range() +
                        " are unproduced";
            }
            out->Add(line);
        }
    }
}

/// Every pose version a reader is bound to (BindPoseVersions) was written by
/// an earlier step. The slot check cannot see this: a pose slot's first
/// writer is its compose, ahead of every commit, so a binding to a version a
/// LATER commit writes passes it.
void
ValidatePoseVersions(const RigExecBakedProgramImpl &B, GraphViolations *out)
{
    const size_t n = B.paths.size();
    if (n == 0) {
        return; // No pose slots, so nothing is bound.
    }
    if (B.finLast.size() != n || B.baseLast.size() != n) {
        out->Add("the last-version table holds " +
                 std::to_string(B.finLast.size()) + " PoseFin and " +
                 std::to_string(B.baseLast.size()) + " PoseBase entries for " +
                 std::to_string(n) + " pose slots");
        return;
    }
    constexpr RigExecBakedSlotDomain kFin = RigExecBakedSlotDomain::PoseFin;
    constexpr RigExecBakedSlotDomain kBase = RigExecBakedSlotDomain::PoseBase;
    // Which step writes each entry, and which slot it is a version of. Entry
    // i < n is slot i's compose; the others are commit write-backs, each
    // written by its commit's last step. BindPoseVersions hands every entry
    // to one writer at most.
    std::vector<int> finWriter(B.fin.size(), -1), baseWriter(B.base.size(), -1);
    std::vector<int> finSlot(B.fin.size(), -1), baseSlot(B.base.size(), -1);
    std::vector<int> commitFirst(B.commits.size(), -1),
        commitLast(B.commits.size(), -1);
    std::vector<int> frameRecordStep(B.frameRecords.size(), -1);
    const auto record = [&](RigExecBakedSlotDomain domain, uint32_t entry,
                            int step, int slot) {
        std::vector<int> &writer = domain == kFin ? finWriter : baseWriter;
        std::vector<int> &slotOf = domain == kFin ? finSlot : baseSlot;
        const auto what = [&]() {
            return NameStep(B, step) + " writes " +
                   RigExecBakedSlotDomainName(domain) + " version " +
                   std::to_string(entry);
        };
        if (entry >= writer.size()) {
            out->Add(what() + ", past the table's " +
                     std::to_string(writer.size()) + " entries");
        } else if (writer[entry] >= 0) {
            out->Add(what() + ", which " + NameStep(B, writer[entry]) +
                     " writes too");
        } else {
            writer[entry] = step;
            slotOf[entry] = slot;
        }
    };
    for (int index = 0; index < int(B.steps.size()); ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        // A FrameMatrix step indexes the record table with no "no object"
        // value, so a negative object is out of range like a too-large one.
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        if (id.kind == RigExecBakedOpOriginKind::FrameMatrix) {
            if (id.object < 0 || size_t(id.object) >= B.frameRecords.size()) {
                out->Add(NameStep(B, index) + " names frame record " +
                         std::to_string(id.object) + " of " +
                         std::to_string(B.frameRecords.size()));
            } else if (frameRecordStep[size_t(id.object)] >= 0) {
                out->Add(NameStep(B, index) +
                         " evaluates the same frame record as " +
                         NameStep(B, frameRecordStep[size_t(id.object)]));
            } else {
                frameRecordStep[size_t(id.object)] = index;
            }
            continue;
        }
        if (step.object < 0) {
            continue;
        }
        const size_t object = size_t(step.object);
        if (const RigExecBakedStepIdentity compose =
                RigExecBakedIdentityOf(B, step);
            compose.kind == RigExecBakedOpOriginKind::ComposeSubtree &&
            size_t(compose.object) < B.composeGroups.size()) {
            const RigExecBakedComposeGroup &group =
                B.composeGroups[size_t(compose.object)];
            for (int slot = group.begin; slot < group.end; ++slot) {
                record(kFin, uint32_t(slot), index, slot);
                record(kBase, uint32_t(slot), index, slot);
            }
        } else if (const int w = CommitStepObject(B, step);
                   w >= 0 && size_t(w) < B.commits.size()) {
            if (commitFirst[size_t(w)] < 0) {
                commitFirst[size_t(w)] = index;
            }
            commitLast[size_t(w)] = index;
        }
    }
    for (size_t w = 0; w < B.commits.size(); ++w) {
        const RigExecBakedCommit &commit = B.commits[w];
        const int writer = commitLast[w];
        if (writer < 0) {
            continue;
        }
        for (size_t k = 0; k < commit.slots.size(); ++k) {
            if (k < commit.slotWrites.size()) {
                record(kFin, commit.slotWrites[k], writer, commit.slots[k]);
            }
            if (k < commit.slotBaseWrites.size()) {
                record(kBase, commit.slotBaseWrites[k], writer,
                       commit.slots[k]);
            }
        }
        for (size_t k = 0; k < commit.propagate.size(); ++k) {
            if (k < commit.descendantWrites.size()) {
                record(kFin, commit.descendantWrites[k], writer,
                       commit.propagate[k].first);
            }
            if (k < commit.descendantBaseWrites.size()) {
                record(kBase, commit.descendantBaseWrites[k], writer,
                       commit.propagate[k].first);
            }
        }
    }

    for (int index = 0; index < int(B.steps.size()); ++index) {
        const auto &step = B.steps[size_t(index)];
        if (RigExecBakedIdentityOf(B, step).kind ==
                RigExecBakedOpOriginKind::ComposeSubtree ||
            CommitStepObject(B, step) >= 0)
            continue;
        for (const auto &write : step.writes) {
            if (write.domain != kFin && write.domain != kBase)
                continue;
            for (uint32_t entry = write.begin; entry < write.end; ++entry)
                record(write.domain, entry, index, -1);
        }
    }
    const auto covers = [](const auto &ranges, RigExecBakedSlotDomain domain,
                           uint32_t entry) {
        return std::any_of(ranges.begin(), ranges.end(),
                           [&](const auto &range) {
                               return range.domain == domain &&
                                      range.begin <= entry && entry < range.end;
                           });
    };
    // A carry may name a value written within the same apply body. Every
    // other binding must name its declared SSA input and its unique producer.
    const auto check = [&](RigExecBakedSlotDomain domain, uint32_t entry,
                           int reader, int own) {
        if (reader < 0 || size_t(reader) >= B.steps.size())
            return;
        const auto &step = B.steps[size_t(reader)];
        const std::vector<int> &writers =
            domain == kFin ? finWriter : baseWriter;
        const int writer = entry < writers.size() ? writers[entry] : -1;
        const bool internal = writer == own && own == reader &&
                              covers(step.writes, domain, entry);
        const bool available = writer >= 0
                                   ? writer < reader || internal
                                   : IsDeclaredSeedOrExcluded(B, domain, entry);
        const auto line = [&] {
            std::string text = NameStep(B, reader) + " is bound to " +
                               RigExecBakedSlotDomainName(domain) +
                               " version " + std::to_string(entry);
            const std::vector<int> &slots = domain == kFin ? finSlot : baseSlot;
            const int slot = entry < slots.size() ? slots[entry] : -1;
            if (slot >= 0 && size_t(slot) < n)
                text += " of " + B.paths[size_t(slot)].GetString();
            return text;
        };
        if (!available) {
            out->Add(line() + (writer < 0
                                   ? std::string(", which no step writes")
                                   : ", which " + NameStep(B, writer) +
                                         " writes at or after it"));
            return;
        }
        if (internal)
            return;
        if (!covers(step.reads, domain, entry)) {
            out->Add(line() + " without declaring it");
            return;
        }
        if (writer >= 0 && !SortedContains(step.preds, writer))
            out->Add(line() + " without an edge from its producer " +
                     NameStep(B, writer));
    };

    for (int reader = 0; reader < int(B.steps.size()); ++reader) {
        const auto &step = B.steps[size_t(reader)];
        const auto all = [&](RigExecBakedSlotDomain domain, const auto &values,
                             int own = -1) {
            for (const auto value : values)
                check(domain, value, reader, own);
        };
        if (const int si = RigExecBakedSolverOf(B, step);
            si >= 0 && size_t(si) < B.solvers.size()) {
            const auto &solver = B.solvers[size_t(si)];
            all(kFin, solver.controlReads);
            for (const auto binding :
                 {std::make_pair(solver.start, solver.startRead),
                  std::make_pair(solver.root, solver.rootRead),
                  std::make_pair(solver.mid, solver.midRead),
                  std::make_pair(solver.end, solver.endRead),
                  std::make_pair(solver.pole, solver.poleRead),
                  std::make_pair(solver.spaceSlot, uint32_t(solver.spaceRead))})
                if (binding.first >= 0)
                    check(kFin, binding.second, reader, -1);
            for (size_t k = 0; k < solver.restReads.size(); ++k)
                if (k < solver.restIsLive.size() && solver.restIsLive[k])
                    check(kFin, solver.restReads[k], reader, -1);
        } else if (const int w = CommitStepObject(B, step);
                   w >= 0 && size_t(w) < B.commits.size()) {
            const auto &commit = B.commits[size_t(w)];
            const bool solve = RigExecBakedIdentityOf(B, step).kind ==
                               RigExecBakedOpOriginKind::Constraint;
            if (solve && size_t(w) < B.walkSteps.size()) {
                const int constraint = B.walkSteps[size_t(w)].index;
                if (constraint >= 0 &&
                    size_t(constraint) < B.constraints.size()) {
                    const auto &c = B.constraints[size_t(constraint)];
                    for (size_t k = 0;
                         k < c.sources.size() && k < commit.sourceReads.size();
                         ++k)
                        if (c.sources[k] >= 0)
                            check(kFin, commit.sourceReads[k], reader, -1);
                    if (c.target >= 0)
                        check(kFin, commit.targetRead, reader, -1);
                    all(kFin, commit.targetReads);
                    if (c.worldUpObject >= 0)
                        check(kFin, commit.worldUpRead, reader, -1);
                    if (c.effector >= 0)
                        check(kFin, commit.effectorRead, reader, -1);
                    for (size_t k = 0; k < c.poleObjects.size() &&
                                       k < commit.poleReads.size();
                         ++k)
                        if (c.poleObjects[k] >= 0)
                            check(kFin, commit.poleReads[k], reader, -1);
                    const auto ancestors = [&](const auto &values) {
                        for (const auto &value : values) {
                            check(kFin, value.fin, reader, -1);
                            check(kBase, value.base, reader, -1);
                        }
                    };
                    for (const auto &values : commit.sourceAncestors)
                        ancestors(values);
                    for (const auto &values : commit.poleAncestors)
                        ancestors(values);
                    ancestors(commit.worldUpAncestors);
                    ancestors(commit.effectorAncestors);
                }
            }
            const bool apply = !solve;
            if (apply) {
                all(kFin, commit.slotReads);
                for (size_t k = 0; k < commit.propagate.size(); ++k) {
                    if (k < commit.descendantReads.size())
                        check(kFin, commit.descendantReads[k], reader, -1);
                    if (k < commit.closestReads.size())
                        check(kFin, commit.closestReads[k], reader, -1);
                }
            }
            if (apply) {
                all(kFin, commit.slotCarry);
                all(kBase, commit.slotBaseCarry);
                const auto descendantCarries =
                    [&](RigExecBakedSlotDomain domain, const auto &values,
                        const auto &candidateWrites) {
                        for (size_t k = 0; k < values.size(); ++k) {
                            bool earlierCandidate = false;
                            for (size_t pos = 0; pos < commit.slots.size() &&
                                                 pos < candidateWrites.size();
                                 ++pos)
                                if (k < commit.propagate.size() &&
                                    commit.slots[pos] ==
                                        commit.propagate[k].first &&
                                    candidateWrites[pos] == values[k])
                                    earlierCandidate = true;
                            check(domain, values[k], reader,
                                  earlierCandidate ? reader : -1);
                        }
                    };
                // The commit finish writes all candidate outcomes, including
                // their fallback copies, before a descendant can carry one.
                descendantCarries(kFin, commit.descendantCarry,
                                  commit.slotWrites);
                descendantCarries(kBase, commit.descendantBaseCarry,
                                  commit.slotBaseWrites);
            }
        } else if (const int index = RigExecBakedProviderRefreshOf(B, step);
                   index >= 0) {
            const auto &refresh = B.providerRefreshes[size_t(index)];
            check(kBase, refresh.baseRead, reader, -1);
            check(kFin, refresh.finRead, reader, -1);
            for (const auto &carry : refresh.carries) {
                check(kBase, carry.baseRead, reader, -1);
                check(kFin, carry.finRead, reader, -1);
            }
            for (const auto value : {refresh.baseValue, refresh.currentValue}) {
                if (value >= B.providerValues.values.size() ||
                    !covers(step.reads, RigExecBakedSlotDomain::SpaceValue,
                            uint32_t(value)))
                    out->Add(NameStep(B, reader) + " consumes SpaceValue[" +
                             std::to_string(value) + "] without declaring it");
            }
            for (const auto &prior : refresh.priorConstraints)
                if (!covers(step.reads, RigExecBakedSlotDomain::CommitTable,
                            prior.first))
                    out->Add(NameStep(B, reader) + " inspects commit " +
                             std::to_string(prior.first) +
                             " without declaring it");
        } else if (const RigExecBakedStepIdentity id =
                       RigExecBakedIdentityOf(B, step);
                   id.kind == RigExecBakedOpOriginKind::ProviderMatrix &&
                   id.object >= 0 && size_t(id.object) < n) {
            const size_t slot = size_t(id.object);
            if (id.part)
                check(kFin, B.finLast[slot], reader, -1);
            check(kBase, B.baseLast[slot], reader, -1);
        } else if (id.kind == RigExecBakedOpOriginKind::PoseInterpolator &&
                   id.object >= 0 &&
                   size_t(id.object) < B.poseInterpolators.size()) {
            const auto &interp = B.poseInterpolators[size_t(id.object)];
            if (interp.driverSlot >= 0 && size_t(interp.driverSlot) < n)
                check(kFin, B.finLast[size_t(interp.driverSlot)], reader, -1);
            if (interp.parentSlot >= 0 && size_t(interp.parentSlot) < n)
                check(kFin, B.finLast[size_t(interp.parentSlot)], reader, -1);
            for (size_t e = 0; e < interp.extraDriverSlots.size(); ++e) {
                for (const int slot :
                     {interp.extraDriverSlots[e], interp.extraParentSlots[e]})
                    if (slot >= 0 && size_t(slot) < n)
                        check(kFin, B.finLast[size_t(slot)], reader, -1);
            }
        }
    }
    // A frame record reads the version its writer left the provider in,
    // which is usually not the slot's last, and its commit's table -- a
    // constraint's exit flags, a solver batch's `present` bytes -- which the
    // commit's first step writes.
    for (size_t r = 0; r < B.frameRecords.size(); ++r) {
        const RigExecBakedFrameRecord &frameRecord = B.frameRecords[r];
        const int reader = frameRecordStep[r];
        if (reader < 0) {
            out->Add("frame record " + std::to_string(r) + " of " +
                     (frameRecord.slot >= 0 && size_t(frameRecord.slot) < n
                          ? B.paths[size_t(frameRecord.slot)].GetString()
                          : std::string("slot ") +
                                std::to_string(frameRecord.slot)) +
                     " after " + frameRecord.mover.GetString() +
                     " has no FrameMatrix step");
            continue;
        }
        if (frameRecord.commit < 0 ||
            size_t(frameRecord.commit) >= B.commits.size()) {
            out->Add(NameStep(B, reader) + " names commit " +
                     std::to_string(frameRecord.commit) + " of " +
                     std::to_string(B.commits.size()));
            continue;
        }
        check(kFin, frameRecord.version, reader, -1);
        const int slot = frameRecord.version < finSlot.size()
                             ? finSlot[frameRecord.version]
                             : -1;
        if (slot >= 0 && slot != frameRecord.slot) {
            out->Add(NameStep(B, reader) + " is bound to PoseFin version " +
                     std::to_string(frameRecord.version) + " of " +
                     B.paths[size_t(slot)].GetString() +
                     ", not of the provider it records");
        }
        const RigExecBakedCommit &recordCommit =
            B.commits[size_t(frameRecord.commit)];
        if (recordCommit.solverOutput &&
            (frameRecord.position < 0 ||
             size_t(frameRecord.position) >= recordCommit.slots.size() ||
             recordCommit.slots[size_t(frameRecord.position)] !=
                 frameRecord.slot)) {
            out->Add(NameStep(B, reader) + " reads position " +
                     std::to_string(frameRecord.position) + " of commit " +
                     std::to_string(frameRecord.commit) +
                     ", which is not the provider it records");
        }
        const int head = commitFirst[size_t(frameRecord.commit)];
        if (head < 0 &&
            IsDeclaredSeedOrExcluded(B, RigExecBakedSlotDomain::CommitTable,
                                     uint32_t(frameRecord.commit)))
            continue;
        if (head < 0 || head >= reader) {
            out->Add(NameStep(B, reader) + " reads the exit of commit " +
                     std::to_string(frameRecord.commit) + ", which " +
                     (head < 0 ? std::string("no step writes")
                               : NameStep(B, head) + " writes at or after it"));
        } else if (!covers(B.steps[size_t(reader)].reads,
                           RigExecBakedSlotDomain::CommitTable,
                           uint32_t(frameRecord.commit)) ||
                   !SortedContains(B.steps[size_t(reader)].preds, head)) {
            out->Add(NameStep(B, reader) + " reads the exit of commit " +
                     std::to_string(frameRecord.commit) +
                     " without its declared value and producer edge");
        }
    }
    // Declarations already contain exact SSA identities. A version number
    // must never be reinterpreted as a provider slot and mapped through last.
    for (int index = 0; index < int(B.steps.size()); ++index) {
        for (const auto &read : B.steps[size_t(index)].reads) {
            if (read.domain != kFin && read.domain != kBase)
                continue;
            for (uint32_t entry = read.begin; entry < read.end; ++entry)
                check(read.domain, entry, index, -1);
        }
    }
}

/// The clusters partition the steps with members in program order, their
/// edges are mutual inverses covering every step edge between two clusters,
/// and the topological order names each cluster once, after its
/// predecessors.
void
ValidateClusters(const RigExecBakedProgramImpl &B, GraphViolations *out)
{
    const RigExecBakedClustering &C = B.clustering;
    const int steps = int(B.steps.size());
    const int clusters = int(C.clusters.size());
    const auto name = [](int c) { return "cluster " + std::to_string(c); };
    if (C.clusterOf.size() != B.steps.size()) {
        out->Add("the clustering assigns " +
                 std::to_string(C.clusterOf.size()) + " of " +
                 std::to_string(steps) + " steps");
        return;
    }
    for (int index = 0; index < steps; ++index) {
        const int cluster = C.clusterOf[size_t(index)];
        if (cluster < 0 || cluster >= clusters ||
            B.steps[size_t(index)].cluster != cluster) {
            out->Add(NameStep(B, index) + " is in " +
                     name(B.steps[size_t(index)].cluster) +
                     " but the clustering puts it in " + name(cluster));
            return;
        }
    }
    size_t members = 0;
    for (int c = 0; c < clusters; ++c) {
        const RigExecBakedCluster &cluster = C.clusters[size_t(c)];
        members += cluster.members.size();
        if (!SortedUnique(cluster.members)) {
            out->Add(name(c) + " does not hold its members in program order");
        }
        for (const int member : cluster.members) {
            if (member < 0 || member >= steps ||
                C.clusterOf[size_t(member)] != c) {
                out->Add(name(c) + " holds " + NameStep(B, member) +
                         ", which the clustering puts elsewhere");
            }
        }
        if (!SortedUnique(cluster.preds) || !SortedUnique(cluster.succs)) {
            out->Add(name(c) + " lists an edge out of order or twice");
            continue;
        }
        for (const int pred : cluster.preds) {
            if (pred < 0 || pred >= clusters || pred == c ||
                !SortedContains(C.clusters[size_t(pred)].succs, c)) {
                out->Add(name(c) + " depends on " + name(pred) +
                         ", which does not list it as a successor");
            }
        }
        for (const int succ : cluster.succs) {
            if (succ < 0 || succ >= clusters || succ == c ||
                !SortedContains(C.clusters[size_t(succ)].preds, c)) {
                out->Add(name(c) + " names successor " + name(succ) +
                         ", which does not depend on it");
            }
        }
    }
    if (members != B.steps.size()) {
        out->Add("the clusters hold " + std::to_string(members) +
                 " members for " + std::to_string(steps) + " steps");
    }
    for (int index = 0; index < steps; ++index) {
        const int to = C.clusterOf[size_t(index)];
        for (const int pred : B.steps[size_t(index)].preds) {
            if (pred < 0 || pred >= steps) {
                continue; // ValidateStepEdges reports it.
            }
            const int from = C.clusterOf[size_t(pred)];
            if (from != to &&
                !SortedContains(C.clusters[size_t(to)].preds, from)) {
                out->Add(NameStep(B, index) + " depends on " +
                         NameStep(B, pred) + ", but " + name(to) +
                         " does not depend on " + name(from));
            }
        }
    }
    std::vector<int> position(size_t(clusters), -1);
    for (size_t k = 0; k < C.topologicalOrder.size(); ++k) {
        const int c = C.topologicalOrder[k];
        if (c < 0 || c >= clusters || position[size_t(c)] >= 0) {
            out->Add("the cluster order names " + name(c) +
                     " out of range or twice");
            return;
        }
        position[size_t(c)] = int(k);
    }
    if (C.topologicalOrder.size() != C.clusters.size()) {
        out->Add("the cluster order holds " +
                 std::to_string(C.topologicalOrder.size()) + " of " +
                 std::to_string(clusters) + " clusters");
        return;
    }
    for (int c = 0; c < clusters; ++c) {
        for (const int pred : C.clusters[size_t(c)].preds) {
            if (pred >= 0 && pred < clusters &&
                position[size_t(pred)] > position[size_t(c)]) {
                out->Add("the cluster order puts " + name(c) +
                         " before its predecessor " + name(pred));
            }
        }
    }
}

/// Every point-chain reader declares the version it reads, and that
/// version's producer precedes it. Version v > 0 of a chain is addressed by
/// RevisionDone and ChainDirty of revision first + v - 1, and the only writer
/// of either is that revision's fuse (revisionFuseStep). The declaration is
/// checked from the revision tables rather than from the sweep, so a version
/// read the builder dropped is reported even though no edge is missing for it.
/// In a range chain a group step reads exactly group `part` of the entering
/// version (its writer's RevisionOut slot, or ChainBase) and no version; a
/// join reads its written groups and the version; a Whole fuse publishes and
/// reads every group besides the version. Each RevisionOut slot has one
/// writer, and a slot nobody writes (a gated group) has no reader.
void
ValidatePointVersions(const RigExecBakedProgramImpl &B, GraphViolations *out)
{
    const size_t revisions = B.revisionIndex.size();
    if (B.revisionFuseStep.size() != revisions) {
        out->Add("the program records " +
                 std::to_string(B.revisionFuseStep.size()) +
                 " fuse steps for " + std::to_string(revisions) + " revisions");
        return;
    }
    const int count = int(B.steps.size());
    for (size_t r = 0; r < revisions; ++r) {
        const int fuse = B.revisionFuseStep[r];
        const bool tail =
            fuse >= 0 && fuse < count &&
            B.steps[size_t(fuse)].kind == RigExecBakedStepKind::OpChainTail &&
            B.steps[size_t(fuse)].object == B.revisionIndex[r].first;
        if (!tail) {
            out->Add("revision " + std::to_string(r) +
                     "'s fuse is recorded "
                     "as " +
                     NameStep(B, fuse) + ", which is not its fuse");
            return;
        }
    }
    const auto chainDomain = [](RigExecBakedSlotDomain domain) {
        return domain == RigExecBakedSlotDomain::RevisionDone ||
               domain == RigExecBakedSlotDomain::ChainDirty;
    };
    const auto covers = [](const std::vector<RigExecBakedSlotRange> &ranges,
                           RigExecBakedSlotDomain domain, int slot) {
        for (const RigExecBakedSlotRange &range : ranges) {
            if (range.domain == domain && range.begin <= uint32_t(slot) &&
                uint32_t(slot) < range.end) {
                return true;
            }
        }
        return false;
    };
    for (int index = 0; index < count; ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        // The producer: one writer per version slot, the revision's fuse.
        for (const RigExecBakedSlotRange &write : step.writes) {
            if (!chainDomain(write.domain)) {
                continue;
            }
            if (!write.IsEmpty() && write.end > revisions) {
                out->Add(NameStep(B, index) + " writes " +
                         RigExecBakedSlotDomainName(write.domain) + "[" +
                         std::to_string(write.end - 1) + "], past the " +
                         "table's " + std::to_string(revisions) + " revisions");
            }
            for (uint32_t slot = write.begin;
                 slot < write.end && slot < revisions; ++slot) {
                if (B.revisionFuseStep[slot] != index) {
                    out->Add(NameStep(B, index) + " writes " +
                             RigExecBakedSlotDomainName(write.domain) + "[" +
                             std::to_string(slot) + "], which only " +
                             NameStep(B, B.revisionFuseStep[slot]) +
                             " may write");
                }
            }
        }
        // Every reader of a version slot is ordered after its fuse.
        for (const RigExecBakedSlotRange &read : step.reads) {
            if (!chainDomain(read.domain)) {
                continue;
            }
            if (!read.IsEmpty() && read.end > revisions) {
                out->Add(NameStep(B, index) + " reads " +
                         RigExecBakedSlotDomainName(read.domain) + "[" +
                         std::to_string(read.end - 1) + "], past the " +
                         "table's " + std::to_string(revisions) + " revisions");
            }
            for (uint32_t slot = read.begin;
                 slot < read.end && slot < revisions; ++slot) {
                const int fuse = B.revisionFuseStep[slot];
                if (!SortedContains(step.preds, fuse)) {
                    out->Add(NameStep(B, index) + " reads " +
                             RigExecBakedSlotDomainName(read.domain) + "[" +
                             std::to_string(slot) +
                             "] without an edge from "
                             "its producer " +
                             NameStep(B, fuse));
                }
            }
        }
        // Every point-binding candidate of the revision a step assembles (or
        // of a derived step's revision) is a slot that step declares: the
        // version's RevisionDone and ChainDirty, ChainBase for version 0, and
        // ChainPoints for a final read. That covers an own-chain `preceding`
        // binding, which reads version r without a current-phase field.
        // An op chain's head looks up its members' phased reads.
        std::vector<const RigExecBakedProgramImpl::GeomRevision *> bounds;
        if (const int derived = RigExecBakedDerivedOf(B, step);
            derived >= 0 && size_t(derived) < B.derivedIndex.size()) {
            const auto &[chain, d] = B.derivedIndex[size_t(derived)];
            bounds.push_back(
                &B.chains[size_t(chain)].derived[size_t(d)].revision);
        } else if (step.kind == RigExecBakedStepKind::OpChainHead) {
            std::vector<int> members;
            RigExecBakedOpStepRevisions(B, step, &members);
            for (const int id : members) {
                const auto &[chain, r] = B.revisionIndex[size_t(id)];
                bounds.push_back(&B.chains[size_t(chain)].revisions[size_t(r)]);
            }
        }
        for (const RigExecBakedProgramImpl::GeomRevision *bound : bounds) {
            const auto checkBinding = [&](const RigExecBakedPointsBinding
                                              &binding) {
                for (const RigExecBakedPointVersion &candidate :
                     binding.candidates) {
                    const std::string what =
                        " point version " + std::to_string(candidate.version) +
                        " of chain " + std::to_string(candidate.chain);
                    if (candidate.chain < 0 ||
                        size_t(candidate.chain) >=
                            B.chainRevisionBegin.size()) {
                        out->Add(NameStep(B, index) + " binds" + what +
                                 ", which is not a chain");
                        continue;
                    }
                    const int first =
                        B.chainRevisionBegin[size_t(candidate.chain)];
                    const int last =
                        B.chainRevisionEnd[size_t(candidate.chain)];
                    bool declared = false;
                    if (binding.finalRead) {
                        declared = covers(step.reads,
                                          RigExecBakedSlotDomain::ChainPoints,
                                          candidate.chain);
                    } else if (candidate.version == 0) {
                        declared = covers(step.reads,
                                          RigExecBakedSlotDomain::ChainBase,
                                          candidate.chain);
                    } else if (candidate.version < 0 ||
                               first + candidate.version - 1 >= last) {
                        out->Add(NameStep(B, index) + " binds" + what +
                                 ", past the chain's " +
                                 std::to_string(last - first) + " revisions");
                        continue;
                    } else {
                        const int slot = first + candidate.version - 1;
                        declared =
                            covers(step.reads,
                                   RigExecBakedSlotDomain::RevisionDone,
                                   slot) &&
                            covers(step.reads,
                                   RigExecBakedSlotDomain::ChainDirty, slot);
                        // An op chain's own version, read group by
                        // group.
                        const auto &chain = B.chains[size_t(candidate.chain)];
                        std::vector<RigExecBakedSlotRange> groups;
                        for (size_t g = 0;
                             !declared && g + 1 < chain.groupBounds.size(); ++g)
                            RigExecBakedDeclareGroupRead(
                                B, candidate.chain, size_t(candidate.version),
                                g, &groups);
                        if (!declared && !groups.empty())
                            declared = std::all_of(
                                groups.begin(), groups.end(),
                                [&](const RigExecBakedSlotRange &read) {
                                    return covers(step.reads, read.domain,
                                                  read.begin);
                                });
                    }
                    if (!declared) {
                        out->Add(NameStep(B, index) + " binds" + what +
                                 " without declaring it");
                    }
                }
            };
            for (const RigExecBakedPointsBinding &binding :
                 bound->pointBindings) {
                checkBinding(binding);
            }
            for (const RigExecBakedProgramImpl::GeomBlendChannel &channel :
                 bound->blendChannels) {
                for (const auto &sample : channel.samples) {
                    checkBinding(sample.pointBinding);
                }
            }
        }
        // The declaration: the steps that read the points entering revision
        // r name version r.
        int enteringRevision = -1;
        const int named = step.kind == RigExecBakedStepKind::OpChainRange
                              ? RigExecBakedRevisionOfOpStep(B, step)
                              : -1;
        const bool opGroup = named >= 0;
        if (opGroup)
            enteringRevision = named;
        else if (const int f = RigExecBakedWeightFieldOf(B, step);
                 f >= 0 &&
                 B.weightFields[size_t(f)].form ==
                     RigExecBakedProgramImpl::WeightField::Form::Revision)
            enteringRevision = B.weightFields[size_t(f)].consumer;
        if (enteringRevision < 0 || size_t(enteringRevision) >= revisions)
            continue;
        const auto &[chain, r] = B.revisionIndex[size_t(enteringRevision)];
        const RigExecBakedProgramImpl::GeomRevision &own =
            B.chains[size_t(chain)].revisions[size_t(r)];
        if (opGroup) {
            if (B.revisionChunkBase.size() != revisions ||
                B.revisionChunkCount.size() != revisions) {
                out->Add(NameStep(B, index) +
                         " belongs to a range-chain "
                         "revision of a program without its chunk tables");
                continue;
            }
            const int id = enteringRevision;
            const int base = B.revisionChunkBase[size_t(id)];
            const size_t groups = own.groupWritten.size();
            const std::string version = " of point version " +
                                        std::to_string(r) + " of chain " +
                                        std::to_string(chain);
            // Group g of the version entering the revision: its last
            // writer's slot, or -1 for the base. (A lambda may not capture
            // a structured binding in C++17, so the chain is copied.)
            const int chainIndex = chain;
            const auto groupSlot = [&](size_t g) {
                const int writer =
                    g < own.enteringWriter.size() ? own.enteringWriter[g] : -1;
                return writer < 0
                           ? -1
                           : RigExecBakedGroupSlot(
                                 B,
                                 B.chainRevisionBegin[size_t(chainIndex)] +
                                     writer,
                                 g);
            };
            const auto readsGroup = [&](size_t g) {
                const int slot = groupSlot(g);
                return slot < 0
                           ? covers(step.reads,
                                    RigExecBakedSlotDomain::ChainBase,
                                    chainIndex)
                           : covers(step.reads,
                                    RigExecBakedSlotDomain::RevisionOut, slot);
            };
            // A group step: group `part` of the entering version and
            // nothing else of it.
            int part = -1;
            RigExecBakedRevisionOfOpStep(B, step, &part);
            const size_t g = size_t(part);
            if (part < 0 || g >= groups || !own.groupWritten[g]) {
                out->Add(NameStep(B, index) + " is group " +
                         std::to_string(part) + " of revision " +
                         std::to_string(id) +
                         ", which writes no such "
                         "group");
                continue;
            }
            if (!covers(step.writes, RigExecBakedSlotDomain::RevisionOut,
                        base + int(g))) {
                out->Add(NameStep(B, index) + " does not write group " +
                         std::to_string(g) + " of revision " +
                         std::to_string(id) + " (RevisionOut[" +
                         std::to_string(base + int(g)) + "])");
            }
            // An op member fed by the member before it reads that
            // member's groups as op values; a whole member reads every
            // group of the entering version.
            const bool fedByNode =
                opGroup &&
                std::any_of(step.reads.begin(), step.reads.end(),
                            [](const RigExecBakedSlotRange &read) {
                                return read.domain ==
                                       RigExecBakedSlotDomain::OpGroupValue;
                            });
            const bool whole = opGroup && own.opWhole;
            if (!readsGroup(g) && !fedByNode && !whole) {
                out->Add(NameStep(B, index) + " reads group " +
                         std::to_string(g) + version +
                         " without declaring its writer's slot");
            }
            // A Range Smooth also reads its halo groups of that version.
            std::vector<int> allowed{groupSlot(g)};
            if (g < own.haloGroups.size()) {
                for (const int h : own.haloGroups[g]) {
                    if (!readsGroup(size_t(h))) {
                        out->Add(NameStep(B, index) + " reads halo group " +
                                 std::to_string(h) + version +
                                 " without declaring its writer's slot");
                    }
                    allowed.push_back(groupSlot(size_t(h)));
                }
            }
            for (const RigExecBakedSlotRange &read : step.reads) {
                if (read.domain != RigExecBakedSlotDomain::RevisionOut ||
                    whole) {
                    continue;
                }
                for (uint32_t slot = read.begin;
                     slot < read.end && slot < B.chunkRevision.size(); ++slot) {
                    if (std::find(allowed.begin(), allowed.end(), int(slot)) ==
                        allowed.end()) {
                        out->Add(NameStep(B, index) + " reads RevisionOut[" +
                                 std::to_string(slot) +
                                 "], which is not "
                                 "group " +
                                 std::to_string(g) + version);
                    }
                }
            }
            if (r > 0 &&
                (covers(step.reads, RigExecBakedSlotDomain::RevisionDone,
                        id - 1) ||
                 covers(step.reads, RigExecBakedSlotDomain::ChainDirty,
                        id - 1))) {
                out->Add(NameStep(B, index) + " reads point version " +
                         std::to_string(r) + " of chain " +
                         std::to_string(chain) +
                         ", which a group step "
                         "must not wait for");
            }
            continue;
        }
        // Version 0 is the source ChainBase, which every chain step reads
        // whether or not it reads points, so there is nothing to check.
        if (r == 0) {
            continue;
        }
        bool declared = covers(step.reads, RigExecBakedSlotDomain::RevisionDone,
                               enteringRevision - 1) &&
                        covers(step.reads, RigExecBakedSlotDomain::ChainDirty,
                               enteringRevision - 1);
        // An op chain's version is its groups' slots.
        const auto &geom = B.chains[size_t(chain)];
        if (!declared) {
            std::vector<RigExecBakedSlotRange> groups;
            for (size_t g = 0; g + 1 < geom.groupBounds.size(); ++g)
                RigExecBakedDeclareGroupRead(B, chain, size_t(r), g, &groups);
            declared = !groups.empty() &&
                       std::all_of(groups.begin(), groups.end(),
                                   [&](const RigExecBakedSlotRange &read) {
                                       return covers(step.reads, read.domain,
                                                     read.begin);
                                   });
        }
        if (!declared) {
            out->Add(NameStep(B, index) + " reads point version " +
                     std::to_string(r) + " of chain " + std::to_string(chain) +
                     " without declaring it");
        }
    }
    // An op chain's tail joins every revision of its chain: it reads each
    // group a revision writes.
    for (int index = 0; index < count; ++index) {
        const RigExecBakedStep &step = B.steps[size_t(index)];
        if (step.kind != RigExecBakedStepKind::OpChainTail || step.object < 0 ||
            size_t(step.object) >= B.chains.size())
            continue;
        const int first = B.chainRevisionBegin[size_t(step.object)];
        const auto &revisions = B.chains[size_t(step.object)].revisions;
        for (size_t r = 0; r < revisions.size(); ++r) {
            const int id = first + int(r);
            const int base = B.revisionChunkBase[size_t(id)];
            for (size_t g = 0; g < revisions[r].groupWritten.size(); ++g)
                if (revisions[r].groupWritten[g] &&
                    !covers(step.reads, RigExecBakedSlotDomain::RevisionOut,
                            base + int(g)))
                    out->Add(NameStep(B, index) + " joins revision " +
                             std::to_string(id) +
                             " without declaring RevisionOut[" +
                             std::to_string(base + int(g)) + "]");
        }
    }
    // One writer per RevisionOut slot, and a reader only of a written one.
    const size_t outSlots = B.chunkRevision.size();
    std::vector<int> outWriter(outSlots, -1);
    for (int index = 0; index < count; ++index) {
        for (const RigExecBakedSlotRange &write :
             B.steps[size_t(index)].writes) {
            if (write.domain != RigExecBakedSlotDomain::RevisionOut) {
                continue;
            }
            for (uint32_t slot = write.begin;
                 slot < write.end && slot < outSlots; ++slot) {
                if (outWriter[slot] >= 0 && outWriter[slot] != index) {
                    out->Add(NameStep(B, index) + " writes RevisionOut[" +
                             std::to_string(slot) + "], which " +
                             NameStep(B, outWriter[slot]) + " writes too");
                }
                outWriter[slot] = index;
            }
        }
    }
    for (int index = 0; index < count; ++index) {
        for (const RigExecBakedSlotRange &read : B.steps[size_t(index)].reads) {
            if (read.domain != RigExecBakedSlotDomain::RevisionOut) {
                continue;
            }
            for (uint32_t slot = read.begin; slot < read.end && slot < outSlots;
                 ++slot) {
                if (outWriter[slot] < 0) {
                    out->Add(NameStep(B, index) + " reads RevisionOut[" +
                             std::to_string(slot) + "], which no step writes");
                }
            }
        }
    }
}

} // namespace

bool
RigExecBakedValidateStepGraph(const RigExecBakedProgramImpl &program,
                              std::string *error)
{
    GraphViolations violations;
    ValidateStepEdges(program, &violations);
    ValidateSemanticRequirements(program, &violations);
    ValidateSlotProducers(program, &violations);
    const auto admissionReads =
        RigExecBakedExpectedStageFramesAdmissionReads(program);
    for (size_t i = 0; i < program.steps.size(); ++i) {
        const auto count = std::count_if(
            program.steps[i].reads.begin(), program.steps[i].reads.end(),
            [](const auto &range) {
                return range.domain ==
                       RigExecBakedSlotDomain::RequiredStageFramesAdmission;
            });
        if (size_t(count) != size_t(bool(admissionReads[i])))
            violations.Add(
                NameStep(program, int(i)) +
                " differs from its required stage-frame admission role");
    }
    std::string headError;
    if (!RigExecBakedValidateHeadTier(program, &headError))
        violations.Add(headError);
    if (!RigExecBakedValidateHeadReads(program, &headError))
        violations.Add(headError);
    ValidatePoseVersions(program, &violations);
    ValidatePointVersions(program, &violations);
    ValidateClusters(program, &violations);
    if (violations.count == 0) {
        return true;
    }
    if (error) {
        *error = violations.first;
        if (violations.count > 1) {
            *error +=
                " (and " + std::to_string(violations.count - 1) + " more)";
        }
    }
    return false;
}

} // namespace rigExec
