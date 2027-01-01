#include "rigExec/internal/bakedKeyTable.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/poseEvalHost.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/program/program.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecRigTypes/rigTypes.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/tf/staticTokens.h"

#include <algorithm>
#include <cstring>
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

using Producers = std::vector<eval::OpFrameProducer>;

struct BakedWrites {
    const RigExecBakedProgramImpl &B;

    const std::vector<uint32_t> *CommitWrites(uint32_t commit, uint8_t target,
                                              bool *base) const
    {
        return commit < B.commits.size()
                   ? RigExecBakedCommitWrites(B.commits[commit], target, base)
                   : nullptr;
    }
    bool RefreshWrite(uint32_t refresh, bool base, uint32_t *version) const
    {
        if (refresh >= B.providerRefreshes.size())
            return false;
        const auto &r = B.providerRefreshes[refresh];
        *version = base ? r.baseWrite : r.finWrite;
        return true;
    }
    size_t RefreshCarryCount(uint32_t refresh) const
    {
        return refresh < B.providerRefreshes.size()
                   ? B.providerRefreshes[refresh].carries.size()
                   : 0;
    }
    bool RefreshCarryWrite(uint32_t refresh, uint32_t k, bool base,
                           uint32_t *version) const
    {
        const auto &carry = B.providerRefreshes[refresh].carries[k];
        *version = base ? carry.baseWrite : carry.finWrite;
        return true;
    }
};

struct OutputIndex {
    std::vector<uint32_t> outputOf;
    const RigExecProgram *program = nullptr;

    uint32_t Of(const eval::OpFrameProducer &p) const
    {
        if (!program || !p.FromOp() || p.node >= program->nodes.size())
            return kRigExecInvalidIndex;
        const RigExecProgramNode &node = program->nodes[p.node];
        if (p.port >= node.portCount)
            return kRigExecInvalidIndex;
        const uint32_t slot = program->portSlots[node.firstPort + p.port];
        return slot < outputOf.size() ? outputOf[slot] : kRigExecInvalidIndex;
    }
};

RigExecBakedPublishedKey
HostKey(const SdfPath &path)
{
    RigExecBakedPublishedKey key;
    key.path = path;
    return key;
}

RigExecBakedPublishedKey
VersionKey(const SdfPath &path, const OutputIndex &outputs,
           const Producers &producers, size_t version)
{
    RigExecBakedPublishedKey key = HostKey(path);
    if (version < producers.size()) {
        const uint32_t output = outputs.Of(producers[version]);
        if (output != kRigExecInvalidIndex) {
            key.output = output;
            key.element = producers[version].element;
        }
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
Serve(const std::vector<uint32_t> &last, bool base, D domain,
      const std::vector<SdfPath> &paths, const std::vector<int> &slots,
      RigExecBakedKeyTable *table)
{
    const std::vector<RigExecBakedPublishedKey> &keys = table->Keys(domain);
    std::vector<uint32_t> versions(keys.size(), 0);
    for (size_t k = 0; k < paths.size() && k < slots.size(); ++k) {
        const RigExecBakedPublishedKey *key = table->Find(domain, paths[k]);
        if (key && size_t(slots[k]) < last.size())
            versions[size_t(key - keys.data())] = last[size_t(slots[k])];
    }
    std::vector<uint32_t> &at = table->at[size_t(domain)];
    at.assign(keys.size(), kRigExecInvalidIndex);
    for (size_t i = 0; i < keys.size(); ++i) {
        if (keys[i].HostValue()) {
            at[i] = uint32_t(table->hostReads.size());
            table->hostReads.push_back({versions[i], base});
        } else {
            table->servedOutputs.push_back(RigExecOutputId{keys[i].output});
        }
    }
    table->served[size_t(domain)] = 1;
}

bool
MatrixDomain(D domain)
{
    return domain == D::JointMatrix || domain == D::ProviderTransform ||
           domain == D::ProviderBaseTransform || domain == D::WeightFrame;
}

void
ServeMatrices(std::vector<std::pair<SdfPath, uint32_t>> slots, D domain,
              RigExecBakedKeyTable *table)
{
    std::stable_sort(
        slots.begin(), slots.end(),
        [](const auto &a, const auto &b) { return a.first < b.first; });
    const std::vector<RigExecBakedPublishedKey> &keys = table->Keys(domain);
    std::vector<uint32_t> &at = table->at[size_t(domain)];
    at.assign(keys.size(), kRigExecInvalidIndex);
    for (size_t i = 0; i < keys.size(); ++i) {
        if (keys[i].HostValue()) {
            const auto found =
                std::lower_bound(slots.begin(), slots.end(), keys[i].path,
                                 [](const auto &entry, const SdfPath &path) {
                                     return entry.first < path;
                                 });
            at[i] = uint32_t(table->hostMatrices.size());
            table->hostMatrices.push_back({domain, found->second});
        } else {
            table->servedOutputs.push_back(RigExecOutputId{keys[i].output});
        }
    }
    table->served[size_t(domain)] = 1;
}

void
ServeSolvers(const RigExecBakedProgramImpl &B, RigExecBakedKeyTable *table)
{
    const std::vector<RigExecBakedPublishedKey> &keys =
        table->Keys(D::SolverFrames);
    std::vector<uint32_t> &at = table->at[size_t(D::SolverFrames)];
    at.assign(keys.size(), kRigExecInvalidIndex);
    for (size_t i = 0; i < keys.size(); ++i) {
        if (!keys[i].HostValue()) {
            table->servedOutputs.push_back(RigExecOutputId{keys[i].output});
            continue;
        }
        for (const auto &[path, solver] : B.solverArrays) {
            if (path == keys[i].path) {
                at[i] = uint32_t(table->hostSolvers.size());
                table->hostSolvers.push_back(uint32_t(solver));
                break;
            }
        }
    }
    table->served[size_t(D::SolverFrames)] = 1;
}

void
Place(RigExecBakedKeyTable *table)
{
    std::vector<RigExecOutputId> &outputs = table->servedOutputs;
    std::sort(
        outputs.begin(), outputs.end(),
        [](RigExecOutputId a, RigExecOutputId b) { return a.index < b.index; });
    outputs.erase(std::unique(outputs.begin(), outputs.end(),
                              [](RigExecOutputId a, RigExecOutputId b) {
                                  return a.index == b.index;
                              }),
                  outputs.end());
    for (size_t d = 0; d < RigExecFrameDomainCount; ++d) {
        if (!table->served[d])
            continue;
        const std::vector<RigExecBakedPublishedKey> &keys = table->domains[d];
        if (MatrixDomain(D(d))) {
            table->heldStart[d] = table->heldMatrixCount;
            table->heldMatrixCount += uint32_t(keys.size());
        } else if (D(d) != D::SolverFrames) {
            table->heldStart[d] = table->heldCount;
            table->heldCount += uint32_t(keys.size());
        }
        for (size_t i = 0; i < keys.size(); ++i) {
            if (keys[i].HostValue())
                continue;
            const auto found =
                std::lower_bound(outputs.begin(), outputs.end(), keys[i].output,
                                 [](RigExecOutputId id, uint32_t index) {
                                     return id.index < index;
                                 });
            table->at[d][i] = uint32_t(found - outputs.begin());
        }
    }
}

/// Every property a mover, a switch or a pose moves, all of them read off the
/// program's arrays by path.
void
MovedKeys(const RigExecBakedProgramImpl &B,
          std::vector<RigExecBakedPublishedKey> *keys)
{
    std::vector<RigExecBakedPublishedKey> &moved = *keys;
    for (const auto &c : B.constraints) {
        if (!c.ikFkMatch || c.sources.size() != 10)
            continue;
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
        if (chain.spare)
            continue;
        moved.push_back(HostKey(chain.target));
        for (const uint32_t r : chain.records)
            if (r < B.propertyRecords.size())
                moved.push_back(HostKey(B.propertyRecords[r].consumer));
    }
    for (const SdfPath &path : B.poseWeightPaths)
        if (!path.IsEmpty())
            moved.push_back(HostKey(path));
    for (const auto &chain : B.chains) {
        moved.push_back(HostKey(chain.target));
        for (const auto &derived : chain.derived)
            moved.push_back(HostKey(derived.target));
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
    OutputIndex outputs;
    eval::OpFrameProducers producers;
    if (B.opProgram && B.opProgram->layout.program) {
        const eval::OpStepLayout &layout = B.opProgram->layout;
        outputs.program = layout.program.get();
        outputs.outputOf.assign(outputs.program->slots.size(),
                                kRigExecInvalidIndex);
        for (uint32_t i = 0; i < outputs.program->outputSlots.size(); ++i)
            if (outputs.program->outputSlots[i] < outputs.outputOf.size())
                outputs.outputOf[outputs.program->outputSlots[i]] = i;
        producers = eval::ClaimFrameProducers(layout, B.fin.size(),
                                              B.base.size(), B.solvers.size(),
                                              B.paths.size(), BakedWrites{B});
    } else {
        producers.fin.resize(B.fin.size());
        producers.base.resize(B.base.size());
        producers.solvers.resize(B.solvers.size());
        producers.placements.resize(B.paths.size());
        producers.finalMatrices.resize(B.paths.size());
        producers.presented.resize(B.paths.size());
    }
    Producers &fin = producers.fin, &base = producers.base,
              &solverProducers = producers.solvers,
              &placements = producers.placements,
              &finalMatrices = producers.finalMatrices;
    const Producers &presented = producers.presented;
    for (const int slot : B.xformSlots) {
        eval::HoldFrame(&fin, size_t(slot));
        eval::HoldFrame(&base, size_t(slot));
    }
    for (const RigExecValueId id : B.opAdapter.excludedValues) {
        if (size_t(id) >= B.opAdapter.values.size())
            continue;
        const auto &value = B.opAdapter.values[size_t(id)];
        if (value.domain == uint32_t(RigExecBakedSlotDomain::PoseFin))
            eval::HoldFrame(&fin, value.slot);
        else if (value.domain == uint32_t(RigExecBakedSlotDomain::PoseBase))
            eval::HoldFrame(&base, value.slot);
        else if (value.domain == uint32_t(RigExecBakedSlotDomain::Aggregate))
            eval::HoldFrame(&solverProducers, value.slot);
        else if (value.domain == uint32_t(RigExecBakedSlotDomain::WeightFrames))
            eval::HoldFrame(&placements, value.slot);
        else if (value.domain == uint32_t(RigExecBakedSlotDomain::FinalMatrix))
            eval::HoldFrame(&finalMatrices, value.slot);
    }
    MovedKeys(B, &table->domains[size_t(D::MovedProperty)]);
    auto &fields = table->domains[size_t(D::WeightField)];
    for (const auto &chain : B.chains) {
        for (const auto &revision : chain.revisions)
            if (revision.weightObject >= 0 &&
                size_t(revision.weightObject) < B.weightObjects.size())
                fields.push_back(HostKey(
                    B.weightObjects[size_t(revision.weightObject)].path));
    }
    auto &placed = table->domains[size_t(D::WeightFrame)];
    std::vector<std::pair<SdfPath, uint32_t>> placedSlots;
    for (size_t i = 0; i < B.placedVolumes.size() && i < B.paths.size() &&
                       i < B.volumePlacement.size();
         ++i)
        if (B.placedVolumes[i]) {
            placed.push_back(VersionKey(B.paths[i], outputs, placements, i));
            placedSlots.emplace_back(B.paths[i], uint32_t(i));
        }

    auto &jointBase = table->domains[size_t(D::JointFrameBase)];
    auto &jointFinal = table->domains[size_t(D::JointFrameFinal)];
    auto &jointMatrix = table->domains[size_t(D::JointMatrix)];
    std::vector<std::pair<SdfPath, uint32_t>> jointMatrixSlots;
    for (size_t k = 0; k < B.jointPaths.size() && k < B.jointSlots.size();
         ++k) {
        const size_t slot = size_t(B.jointSlots[k]);
        if (slot >= B.baseLast.size() || slot >= B.finLast.size())
            continue;
        jointBase.push_back(
            VersionKey(B.jointPaths[k], outputs, base, B.baseLast[slot]));
        jointFinal.push_back(
            VersionKey(B.jointPaths[k], outputs, fin, B.finLast[slot]));
        jointMatrix.push_back(
            VersionKey(B.jointPaths[k], outputs, finalMatrices, slot));
        jointMatrixSlots.emplace_back(B.jointPaths[k], uint32_t(slot));
    }
    auto &controls = table->domains[size_t(D::ControlFrame)];
    for (size_t k = 0; k < B.controlPaths.size() && k < B.controlSlots.size();
         ++k) {
        const size_t slot = size_t(B.controlSlots[k]);
        if (slot >= B.finLast.size())
            continue;
        controls.push_back(
            slot < presented.size() &&
                    outputs.Of(presented[slot]) != kRigExecInvalidIndex
                ? VersionKey(B.controlPaths[k], outputs, presented, slot)
                : VersionKey(B.controlPaths[k], outputs, fin, B.finLast[slot]));
    }
    auto &xforms = table->domains[size_t(D::ProviderTransform)];
    auto &xformBases = table->domains[size_t(D::ProviderBaseTransform)];
    std::vector<std::pair<SdfPath, uint32_t>> xformMatrixSlots, xformSeeds;
    for (size_t k = 0; k < B.xformSlots.size(); ++k) {
        const int slot = B.xformSlots[k];
        if (slot < 0 || size_t(slot) >= B.paths.size())
            continue;
        xforms.push_back(VersionKey(B.paths[size_t(slot)], outputs,
                                    finalMatrices, size_t(slot)));
        RigExecBakedPublishedKey seed = HostKey(B.paths[size_t(slot)]);
        if (B.opProgram && 2 * k + 1 < B.opProgram->xformInputs.size())
            seed.input = B.opProgram->xformInputs[2 * k + 1];
        xformBases.push_back(seed);
        xformMatrixSlots.emplace_back(B.paths[size_t(slot)], uint32_t(slot));
        xformSeeds.emplace_back(B.paths[size_t(slot)], uint32_t(k));
    }
    std::vector<char> alive(B.solvers.size(), 0);
    for (const RigExecBakedStep &step : B.steps)
        if (const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
            id.kind == RigExecBakedOpOriginKind::Solve &&
            size_t(id.object) < alive.size())
            alive[size_t(id.object)] = 1;
    auto &solvers = table->domains[size_t(D::SolverFrames)];
    for (const auto &[path, solver] : B.solverArrays) {
        if (solver < 0 || size_t(solver) >= alive.size() ||
            !alive[size_t(solver)])
            continue;
        RigExecBakedPublishedKey key =
            VersionKey(path, outputs, solverProducers, size_t(solver));
        if (!key.HostValue())
            key.element = uint32_t(
                RigExecBakedSolverLeadingFrames(B.solvers[size_t(solver)]));
        solvers.push_back(key);
    }
    for (auto &keys : table->domains)
        Settle(&keys);
    Serve(B.finLast, false, D::ControlFrame, B.controlPaths, B.controlSlots,
          table.get());
    Serve(B.baseLast, true, D::JointFrameBase, B.jointPaths, B.jointSlots,
          table.get());
    Serve(B.finLast, false, D::JointFrameFinal, B.jointPaths, B.jointSlots,
          table.get());
    ServeSolvers(B, table.get());
    ServeMatrices(std::move(placedSlots), D::WeightFrame, table.get());
    ServeMatrices(std::move(jointMatrixSlots), D::JointMatrix, table.get());
    ServeMatrices(std::move(xformMatrixSlots), D::ProviderTransform,
                  table.get());
    ServeMatrices(std::move(xformSeeds), D::ProviderBaseTransform, table.get());
    Place(table.get());
    return table;
}

std::shared_ptr<const RigExecBakedKeyTable>
RigExecBakedMoveKeys(const RigExecBakedProgramImpl &B,
                     const RigExecBakedKeyTable &standing)
{
    auto table = std::make_shared<RigExecBakedKeyTable>(standing);
    auto &moved = table->domains[size_t(D::MovedProperty)];
    moved.clear();
    MovedKeys(B, &moved);
    Settle(&moved);
    return table;
}

bool
RigExecServedFrames::Serves(RigExecFrameDomain domain) const
{
    return _table && _table->served[size_t(domain)];
}

const std::vector<uint32_t> *
RigExecServedFrames::_Omitted(RigExecFrameDomain domain) const
{
    if (domain == D::JointMatrix)
        return &_omittedJoints;
    if (domain == D::ProviderTransform)
        return &_omittedXforms;
    if (domain == D::ProviderBaseTransform)
        return &_omittedXformBases;
    return nullptr;
}

size_t
RigExecServedFrames::Count(RigExecFrameDomain domain) const
{
    if (domain == D::SolverFrames && _solversOff)
        return 0;
    const std::vector<uint32_t> *omitted = _Omitted(domain);
    return _table->Keys(domain).size() - (omitted ? omitted->size() : 0);
}

size_t
RigExecServedFrames::_KeyIndex(RigExecFrameDomain domain, size_t index) const
{
    if (const std::vector<uint32_t> *omitted = _Omitted(domain))
        for (const uint32_t skipped : *omitted)
            if (skipped <= index)
                ++index;
    return index;
}

const SdfPath &
RigExecServedFrames::Path(RigExecFrameDomain domain, size_t index) const
{
    return _table->Keys(domain)[_KeyIndex(domain, index)].path;
}

bool
RigExecServedFrames::Find(RigExecFrameDomain domain, const SdfPath &path,
                          size_t *index) const
{
    if (domain == D::SolverFrames && _solversOff)
        return false;
    const RigExecBakedPublishedKey *key = _table->Find(domain, path);
    if (!key)
        return false;
    *index = size_t(key - _table->Keys(domain).data());
    if (const std::vector<uint32_t> *omitted = _Omitted(domain)) {
        const auto after = std::lower_bound(omitted->begin(), omitted->end(),
                                            uint32_t(*index));
        if (after != omitted->end() && *after == *index)
            return false;
        *index -= size_t(after - omitted->begin());
    }
    return true;
}

RigExecPointFrame
RigExecServedFrames::PointFrame(RigExecFrameDomain domain, size_t index) const
{
    return RigExecToGf(_FrameAt(domain, index));
}

RrPointFrame
RigExecServedFrames::_FrameAt(RigExecFrameDomain domain, size_t index) const
{
    if (_detached)
        return _held[_table->heldStart[size_t(domain)] + index];
    const RigExecBakedPublishedKey &key = _table->Keys(domain)[index];
    const uint32_t at = _table->at[size_t(domain)][index];
    if (key.HostValue())
        return _host[at];
    const void *value = _view.DataAt(at);
    const rigExecRig::PointFrame &frame =
        key.element == kRigExecInvalidIndex
            ? *static_cast<const rigExecRig::PointFrame *>(value)
            : (*static_cast<
                  const rigExecStd::RigExecArray<rigExecRig::PointFrame> *>(
                  value))[key.element];
    RrPointFrame out;
    out.points = frame.points;
    out.flags = frame.flags;
    return out;
}

size_t
RigExecServedFrames::SolverFrameCount(size_t index) const
{
    if (_detached)
        return _heldSolverStart[index + 1] - _heldSolverStart[index];
    const RigExecBakedPublishedKey &key = _table->Keys(D::SolverFrames)[index];
    const uint32_t at = _table->at[size_t(D::SolverFrames)][index];
    if (key.HostValue())
        return _hostSolvers[at].size();
    const auto &value =
        *static_cast<const rigExecRig::PointFrameArray *>(_view.DataAt(at));
    const size_t frames = value.frames.Size();
    return frames > key.element ? frames - key.element : 0;
}

RigExecPointFrame
RigExecServedFrames::SolverFrame(size_t index, size_t frame) const
{
    return RigExecToGf(_SolverFrameAt(index, frame));
}

RrPointFrame
RigExecServedFrames::_SolverFrameAt(size_t index, size_t frame) const
{
    if (_detached)
        return _heldSolverFrames[_heldSolverStart[index] + frame];
    const RigExecBakedPublishedKey &key = _table->Keys(D::SolverFrames)[index];
    const uint32_t at = _table->at[size_t(D::SolverFrames)][index];
    if (key.HostValue())
        return _hostSolvers[at][frame];
    const auto &value =
        *static_cast<const rigExecRig::PointFrameArray *>(_view.DataAt(at));
    const rigExecRig::PointFrame &op = value.frames[key.element + frame];
    RrPointFrame out;
    out.points = op.points;
    out.flags = op.flags;
    return out;
}

GfMatrix4d
RigExecServedFrames::Matrix(RigExecFrameDomain domain, size_t index) const
{
    return RigExecToGf(_MatrixAt(domain, _KeyIndex(domain, index)));
}

RrMat4r
RigExecServedFrames::_MatrixAt(RigExecFrameDomain domain, size_t index) const
{
    if (_detached)
        return _heldMatrices[_table->heldStart[size_t(domain)] + index];
    const RigExecBakedPublishedKey &key = _table->Keys(domain)[index];
    const uint32_t at = _table->at[size_t(domain)][index];
    if (key.HostValue())
        return _hostMatrices[at];
    RrMat4r matrix;
    std::memcpy(matrix.data(), _view.DataAt(at), sizeof(RrMat4r));
    return matrix;
}

bool
RigExecServedFrames::HoldsView() const
{
    return bool(_view);
}

RigExecServedFrames
RigExecServedFrames::Held() const
{
    RigExecServedFrames held;
    held._table = _table;
    if (!_table)
        return held;
    held._detached = true;
    held._held.reserve(_table->heldCount);
    held._heldMatrices.reserve(_table->heldMatrixCount);
    for (size_t d = 0; d < RigExecFrameDomainCount; ++d) {
        if (!_table->served[d] || D(d) == D::SolverFrames)
            continue;
        const RigExecFrameDomain domain = RigExecFrameDomain(d);
        for (size_t i = 0, n = _table->Keys(domain).size(); i < n; ++i) {
            if (MatrixDomain(domain))
                held._heldMatrices.push_back(_MatrixAt(domain, i));
            else
                held._held.push_back(_FrameAt(domain, i));
        }
    }
    held._solversOff = _solversOff;
    held._omittedJoints = _omittedJoints;
    held._omittedXforms = _omittedXforms;
    held._omittedXformBases = _omittedXformBases;
    if (_table->served[size_t(D::SolverFrames)] && !_solversOff) {
        const size_t solvers = _table->Keys(D::SolverFrames).size();
        held._heldSolverStart.reserve(solvers + 1);
        held._heldSolverStart.push_back(0);
        for (size_t i = 0; i < solvers; ++i) {
            for (size_t k = 0, n = SolverFrameCount(i); k < n; ++k)
                held._heldSolverFrames.push_back(_SolverFrameAt(i, k));
            held._heldSolverStart.push_back(
                uint32_t(held._heldSolverFrames.size()));
        }
    }
    return held;
}

bool
RigExecServedAccess::Serve(const RigExecBakedProgramImpl &B,
                           RigExecServedFrames *served, std::string *error)
{
    served->_table = B.epilogue.keys;
    served->_view.Reset();
    served->_host.clear();
    served->_held.clear();
    served->_hostSolvers.clear();
    served->_heldSolverFrames.clear();
    served->_heldSolverStart.clear();
    served->_hostMatrices.clear();
    served->_heldMatrices.clear();
    served->_detached = false;
    served->_omittedJoints.clear();
    served->_omittedXforms.clear();
    served->_omittedXformBases.clear();
    served->_solversOff = !B.solverGuidesEnabled || !*B.solverGuidesEnabled;
    if (!served->_table)
        return true;
    const RigExecBakedKeyTable &table = *served->_table;
    served->_host.reserve(table.hostReads.size());
    for (const RigExecBakedHostRead &read : table.hostReads)
        served->_host.push_back(read.base ? B.base[read.version]
                                          : B.fin[read.version]);
    served->_hostMatrices.reserve(table.hostMatrices.size());
    for (const RigExecBakedHostMatrix &host : table.hostMatrices) {
        if (host.domain != D::ProviderBaseTransform) {
            served->_hostMatrices.push_back(host.domain == D::WeightFrame
                                                ? B.volumePlacement[host.slot]
                                                : B.finalMatrix[host.slot]);
            continue;
        }
        RrPointFrame seed;
        RrMat4r matrix;
        if (!RigExecBakedXformSeed(B, host.slot, &seed, &matrix)) {
            if (error)
                *error = "xform slot " + std::to_string(host.slot) +
                         " is no input of the op nodes";
            return false;
        }
        served->_hostMatrices.push_back(matrix);
    }
    const auto omit = [&table](D domain, const SdfPath &path,
                               std::vector<uint32_t> *omitted) {
        if (const RigExecBakedPublishedKey *key = table.Find(domain, path))
            omitted->push_back(uint32_t(key - table.Keys(domain).data()));
    };
    for (size_t k = 0;
         k < B.jointMatrixPublished.size() && k < B.jointPaths.size(); ++k)
        if (!B.jointMatrixPublished[k])
            omit(D::JointMatrix, B.jointPaths[k], &served->_omittedJoints);
    for (size_t k = 0;
         k < B.xformMatrixPublished.size() && k < B.xformSlots.size(); ++k)
        if (!B.xformMatrixPublished[k] && B.xformSlots[k] >= 0) {
            omit(D::ProviderTransform, B.paths[size_t(B.xformSlots[k])],
                 &served->_omittedXforms);
            omit(D::ProviderBaseTransform, B.paths[size_t(B.xformSlots[k])],
                 &served->_omittedXformBases);
        }
    for (std::vector<uint32_t> *omitted :
         {&served->_omittedJoints, &served->_omittedXforms,
          &served->_omittedXformBases}) {
        std::sort(omitted->begin(), omitted->end());
        omitted->erase(std::unique(omitted->begin(), omitted->end()),
                       omitted->end());
    }
    if (!served->_solversOff)
        for (const uint32_t solver : table.hostSolvers)
            served->_hostSolvers.push_back(B.aggregates[solver].frames);
    if (table.servedOutputs.empty())
        return true;
    if (!B.opState || !B.opState->run) {
        if (error)
            *error = "no op run to view published frames from";
        return false;
    }
    served->_view = B.opState->run->ViewOutputs(
        table.servedOutputs.data(), table.servedOutputs.size(), error);
    return bool(served->_view);
}

} // namespace rigExec
