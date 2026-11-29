#include "rigExec/internal/bakedKeyTable.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/program/program.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/tf/staticTokens.h"

#include <algorithm>
#include <utility>

PXR_NAMESPACE_USING_DIRECTIVE

TF_DEFINE_PRIVATE_TOKENS(
    _tokens,
    ((outputsIkValues, rigExec::SchemaAttrText::outputsIkValues))
    ((outputsFkValues, rigExec::SchemaAttrText::outputsFkValues))
    ((spacesMatchValues, rigExec::SchemaAttrText::spacesMatchValues)));

namespace rigExec {

namespace {

using D = RigExecFrameDomain;
using T = eval::OpOutputTarget;

struct Producer {
    uint32_t output = kRigExecInvalidIndex;
    uint32_t element = kRigExecInvalidIndex;
    bool host = false;
};

void
Claim(std::vector<Producer> *producers, size_t version, uint32_t output,
      uint32_t element)
{
    if (version >= producers->size())
        return;
    Producer &p = (*producers)[version];
    if (p.output != kRigExecInvalidIndex)
        p.host = true;
    p.output = output;
    p.element = element;
}

void
Hold(std::vector<Producer> *producers, size_t version)
{
    if (version < producers->size())
        (*producers)[version].host = true;
}

RigExecBakedPublishedKey
HostKey(const SdfPath &path)
{
    RigExecBakedPublishedKey key;
    key.path = path;
    return key;
}

RigExecBakedPublishedKey
VersionKey(const SdfPath &path, const std::vector<Producer> &producers,
           size_t version)
{
    RigExecBakedPublishedKey key = HostKey(path);
    if (version < producers.size() && !producers[version].host) {
        key.output = producers[version].output;
        key.element = producers[version].element;
    }
    return key;
}

void
Settle(std::vector<RigExecBakedPublishedKey> *keys)
{
    std::stable_sort(
        keys->begin(), keys->end(),
        [](const RigExecBakedPublishedKey &a,
           const RigExecBakedPublishedKey &b) { return a.path < b.path; });
    size_t kept = 0;
    for (size_t i = 0; i < keys->size(); ++i) {
        RigExecBakedPublishedKey &key = (*keys)[i];
        if (kept > 0 && (*keys)[kept - 1].path == key.path) {
            RigExecBakedPublishedKey &held = (*keys)[kept - 1];
            if (held.output != key.output || held.element != key.element)
                held = HostKey(held.path);
            continue;
        }
        if (kept != i)
            (*keys)[kept] = std::move(key);
        ++kept;
    }
    keys->resize(kept);
}

void
ClaimOutputs(const RigExecBakedProgramImpl &B, std::vector<Producer> *fin,
             std::vector<Producer> *base)
{
    if (!B.opProgram || !B.opProgram->layout.program)
        return;
    const eval::OpStepLayout &layout = B.opProgram->layout;
    const RigExecProgram &program = *layout.program;
    std::vector<uint32_t> outputOf(program.slots.size(), kRigExecInvalidIndex);
    for (uint32_t i = 0; i < program.outputSlots.size(); ++i)
        if (program.outputSlots[i] < outputOf.size())
            outputOf[program.outputSlots[i]] = i;
    for (const eval::OpHostOutput &h : layout.hostOutputs) {
        if (h.node >= program.nodes.size())
            continue;
        const RigExecProgramNode &node = program.nodes[h.node];
        if (h.port >= node.portCount)
            continue;
        const uint32_t slot = program.portSlots[node.firstPort + h.port];
        if (slot >= outputOf.size() || outputOf[slot] == kRigExecInvalidIndex)
            continue;
        const uint32_t output = outputOf[slot];
        switch (T(h.target)) {
        case T::ComposeBase:
            Claim(fin, h.object, output, kRigExecInvalidIndex);
            Claim(base, h.object, output, kRigExecInvalidIndex);
            break;
        case T::CommitSlots:
        case T::CommitDescendants:
        case T::CommitBaseSlots:
        case T::CommitBaseDescendants: {
            if (h.object >= B.commits.size())
                break;
            bool isBase = false;
            const std::vector<uint32_t> *versions = RigExecBakedCommitWrites(
                B.commits[h.object], h.target, &isBase);
            if (!versions)
                break;
            for (uint32_t i = 0; i < versions->size(); ++i)
                Claim(isBase ? base : fin, (*versions)[i], output, i);
            break;
        }
        case T::RefreshBase:
        case T::RefreshFinal: {
            if (h.object >= B.providerRefreshes.size())
                break;
            const auto &refresh = B.providerRefreshes[h.object];
            if (T(h.target) == T::RefreshBase)
                Claim(base, refresh.baseWrite, output, kRigExecInvalidIndex);
            else
                Claim(fin, refresh.finWrite, output, kRigExecInvalidIndex);
            break;
        }
        case T::RefreshCarryBase:
        case T::RefreshCarryFinal: {
            if (h.object >= B.providerRefreshes.size())
                break;
            const auto &carries = B.providerRefreshes[h.object].carries;
            for (uint32_t k = 0; k < carries.size(); ++k) {
                if (T(h.target) == T::RefreshCarryBase)
                    Claim(base, carries[k].baseWrite, output, k);
                else
                    Claim(fin, carries[k].finWrite, output, k);
            }
            break;
        }
        default:
            break;
        }
    }
}

} // namespace

const RigExecBakedPublishedKey *
RigExecBakedKeyTable::Find(RigExecFrameDomain domain, const SdfPath &path) const
{
    const std::vector<RigExecBakedPublishedKey> &keys = Keys(domain);
    const auto at =
        std::lower_bound(keys.begin(), keys.end(), path,
                         [](const RigExecBakedPublishedKey &key,
                            const SdfPath &p) { return key.path < p; });
    return at != keys.end() && at->path == path ? &*at : nullptr;
}

std::shared_ptr<const RigExecBakedKeyTable>
RigExecBakedBuildKeyTable(const RigExecBakedProgramImpl &B)
{
    auto table = std::make_shared<RigExecBakedKeyTable>();
    std::vector<Producer> fin(B.fin.size()), base(B.base.size());
    ClaimOutputs(B, &fin, &base);
    for (const int slot : B.xformSlots) {
        Hold(&fin, size_t(slot));
        Hold(&base, size_t(slot));
    }
    for (const RigExecValueId id : B.opAdapter.excludedValues) {
        if (size_t(id) >= B.opAdapter.values.size())
            continue;
        const auto &value = B.opAdapter.values[size_t(id)];
        if (value.domain == uint32_t(RigExecBakedSlotDomain::PoseFin))
            Hold(&fin, value.slot);
        else if (value.domain == uint32_t(RigExecBakedSlotDomain::PoseBase))
            Hold(&base, value.slot);
    }
    std::vector<char> presented(B.paths.size(), 0);
    const auto present = [&](int slot) {
        if (slot >= 0 && size_t(slot) < presented.size())
            presented[size_t(slot)] = 1;
    };
    auto &moved = table->domains[size_t(D::MovedProperty)];
    for (const auto &c : B.constraints) {
        if (!c.ikFkMatch || c.sources.size() != 10)
            continue;
        for (size_t k = 5; k < 10; ++k)
            present(c.sources[k]);
        for (const auto &[slot, rides] : c.matchRiders)
            present(slot);
        moved.push_back(
            HostKey(c.path.AppendProperty(_tokens->outputsIkValues)));
        moved.push_back(
            HostKey(c.path.AppendProperty(_tokens->outputsFkValues)));
    }
    for (const auto &sw : B.spaceSwitches)
        if (sw.slot >= 0 && size_t(sw.slot) < B.paths.size())
            moved.push_back(HostKey(B.paths[size_t(sw.slot)].AppendProperty(
                _tokens->spacesMatchValues)));
    for (const auto &chain : B.propertyChains) {
        moved.push_back(HostKey(chain.target));
        for (const uint32_t r : chain.records)
            if (r < B.propertyRecords.size())
                moved.push_back(HostKey(B.propertyRecords[r].consumer));
    }
    for (const SdfPath &path : B.poseWeightPaths)
        moved.push_back(HostKey(path));
    auto &fields = table->domains[size_t(D::WeightField)];
    for (const auto &chain : B.chains) {
        moved.push_back(HostKey(chain.target));
        for (const auto &derived : chain.derived)
            moved.push_back(HostKey(derived.target));
        for (const auto &revision : chain.revisions)
            if (revision.weightObject >= 0 &&
                size_t(revision.weightObject) < B.weightObjects.size())
                fields.push_back(HostKey(
                    B.weightObjects[size_t(revision.weightObject)].path));
    }
    auto &placed = table->domains[size_t(D::WeightFrame)];
    for (size_t i = 0; i < B.placedVolumes.size() && i < B.paths.size(); ++i)
        if (B.placedVolumes[i])
            placed.push_back(HostKey(B.paths[i]));

    auto &jointBase = table->domains[size_t(D::JointFrameBase)];
    auto &jointFinal = table->domains[size_t(D::JointFrameFinal)];
    auto &jointMatrix = table->domains[size_t(D::JointMatrix)];
    for (size_t k = 0; k < B.jointPaths.size() && k < B.jointSlots.size();
         ++k) {
        const size_t slot = size_t(B.jointSlots[k]);
        if (slot >= B.baseLast.size() || slot >= B.finLast.size())
            continue;
        jointBase.push_back(
            VersionKey(B.jointPaths[k], base, B.baseLast[slot]));
        jointFinal.push_back(VersionKey(B.jointPaths[k], fin, B.finLast[slot]));
        jointMatrix.push_back(HostKey(B.jointPaths[k]));
    }
    auto &controls = table->domains[size_t(D::ControlFrame)];
    for (size_t k = 0; k < B.controlPaths.size() && k < B.controlSlots.size();
         ++k) {
        const size_t slot = size_t(B.controlSlots[k]);
        if (slot >= B.finLast.size())
            continue;
        controls.push_back(
            slot < presented.size() && presented[slot]
                ? HostKey(B.controlPaths[k])
                : VersionKey(B.controlPaths[k], fin, B.finLast[slot]));
    }
    auto &xforms = table->domains[size_t(D::ProviderTransform)];
    auto &xformBases = table->domains[size_t(D::ProviderBaseTransform)];
    for (const int slot : B.xformSlots) {
        if (slot < 0 || size_t(slot) >= B.paths.size())
            continue;
        xforms.push_back(HostKey(B.paths[size_t(slot)]));
        xformBases.push_back(HostKey(B.paths[size_t(slot)]));
    }
    auto &solvers = table->domains[size_t(D::SolverFrames)];
    for (const auto &[path, solver] : B.solverArrays)
        solvers.push_back(HostKey(path));
    for (auto &keys : table->domains)
        Settle(&keys);
    return table;
}

} // namespace rigExec
