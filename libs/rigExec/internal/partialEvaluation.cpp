// Part of a program, run on the program itself. See partialEvaluation.h for
// the contract.
//
// The graph runs under a mask closed under predecessors, as a history tick's
// does, on the values the last generation left. An operation outside it is
// never told that an input moved, so before anything else runs the masked part
// is run again at the overrides the last generation had: its inputs then hold
// the bytes they were last evaluated from.
#include "rigExec/api/partialEvaluation.h"

#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/frozenContextInternal.h"

#include "pxr/base/tf/pyLock.h"

#include <algorithm>

namespace rigExec {

namespace {

/// Whether \p step reads or writes what only a whole generation prepares: the
/// points of a mesh.
bool
_Deforms(const RigExecBakedStep &step)
{
    using Kind = RigExecBakedStepKind;
    if (step.kind == Kind::OpChainHead || step.kind == Kind::OpChainRange ||
        step.kind == Kind::OpChainTail) {
        return true;
    }
    using Domain = RigExecBakedSlotDomain;
    const auto of = [](const std::vector<RigExecBakedSlotRange> &ranges) {
        return std::any_of(ranges.begin(), ranges.end(), [](const auto &range) {
            return range.domain == Domain::ChainBase ||
                   range.domain == Domain::ChainInput ||
                   range.domain == Domain::ChainPoints ||
                   range.domain == Domain::WeightPacket ||
                   range.domain == Domain::DerivedBase ||
                   range.domain == Domain::DerivedOut;
        });
    };
    return of(step.reads) || of(step.writes);
}

/// Whether \p step resolves a weight object, from leaves of its own.
bool
_Weighs(const RigExecBakedStep &step)
{
    using Domain = RigExecBakedSlotDomain;
    return std::any_of(step.writes.begin(), step.writes.end(),
                       [](const RigExecBakedSlotRange &range) {
                           return range.domain == Domain::WeightField ||
                                  range.domain == Domain::WeightFrames ||
                                  range.domain == Domain::WeightFramesBase;
                       });
}

} // namespace

RigExecPartialEvaluation::RigExecPartialEvaluation(
    RigExecRigEvaluator &evaluator, UsdTimeCode time,
    const std::vector<SdfPath> &frames, const std::vector<SdfPath> &weights)
    : _evaluator(evaluator), _time(RigExecTimeCodeOf(RigExecTicksOf(time)))
{
    evaluator._AssertOwnerThread();
    if (evaluator.cpuReference) {
        _reason = "the evaluator checks itself";
        return;
    }
    if (!_Stands()) {
        evaluator.Evaluate(time);
    }
    if (!_Stands()) {
        _reason = "the rig does not evaluate";
        return;
    }
    RigExecBakedProgramImpl &B = *evaluator._bakedProgram->_impl;
    if (B.inputReplayCapture || B.execCheckRows ||
        !B.requiredStageFramesAdmission.admitted) {
        _reason = "the evaluator checks itself";
        return;
    }
    // The values to end at.
    using Domain = RigExecBakedSlotDomain;
    std::vector<std::pair<uint32_t, uint32_t>> wanted;
    const auto slotOf = [&](const SdfPath &path) {
        for (const auto &[paths, slots] :
             {std::make_pair(&B.jointPaths, &B.jointSlots),
              std::make_pair(&B.controlPaths, &B.controlSlots)}) {
            const auto found = std::find(paths->begin(), paths->end(), path);
            if (found != paths->end()) {
                return (*slots)[size_t(found - paths->begin())];
            }
        }
        return -1;
    };
    for (const SdfPath &path : frames) {
        const int slot = slotOf(path);
        if (slot < 0) {
            _reason = path.GetString() + " is no joint or control of the rig";
            return;
        }
        for (const auto &presentation : B.presentations) {
            const auto &slots = presentation.slots;
            if (std::find(slots.begin(), slots.end(), slot) != slots.end()) {
                _reason = path.GetString() +
                          " is shown where its IK and FK match has it";
                return;
            }
        }
        _frames.push_back(B.finLast[size_t(slot)]);
        wanted.emplace_back(uint32_t(Domain::PoseFin), _frames.back());
    }
    for (const SdfPath &path : weights) {
        const auto found =
            std::find(B.poseWeightPaths.begin(), B.poseWeightPaths.end(), path);
        if (found == B.poseWeightPaths.end()) {
            _reason = path.GetString() + " is no pose's weight in the rig";
            return;
        }
        _weights.push_back(uint32_t(found - B.poseWeightPaths.begin()));
        wanted.emplace_back(uint32_t(Domain::PoseWeight), _weights.back());
    }
    // Their writers, and what those depend on. A value no operation writes is
    // the same at any override.
    const auto &ops = B.opGraph->ops;
    _part = std::make_unique<RigExecBakedPart>();
    _part->ops.assign(ops.size(), 0);
    std::vector<uint32_t> pending;
    const auto take = [&](uint32_t op) {
        if (!_part->ops[op]) {
            _part->ops[op] = 1;
            pending.push_back(op);
        }
    };
    const auto &values = B.opAdapter.values;
    if (B.valueWriters.empty()) {
        B.valueWriters.assign(values.size(), -1);
        for (uint32_t op = 0; op < ops.size(); ++op) {
            for (const RigExecValueId id : ops[op].descriptor.writes) {
                B.valueWriters[size_t(id)] = int32_t(op);
            }
        }
    }
    // The values are in order of their domain and slot.
    for (const auto &key : wanted) {
        const auto found = std::lower_bound(
            values.begin(), values.end(), key,
            [](const auto &value, const auto &key) {
                return std::make_pair(value.domain, value.slot) < key;
            });
        if (found == values.end() ||
            std::make_pair(found->domain, found->slot) != key) {
            continue;
        }
        const int32_t op = B.valueWriters[size_t(found - values.begin())];
        if (op >= 0) {
            take(uint32_t(op));
        }
    }
    for (size_t at = 0; at < pending.size(); ++at) {
        const uint32_t op = pending[at];
        const RigExecBakedStep &step = B.steps[ops[op].originalIndex];
        if (_Deforms(step) ||
            (op < B.windowOfOp.size() && B.windowOfOp[op] >= 0)) {
            _reason = "it depends on a deformed mesh or on earlier frames";
            return;
        }
        _part->weights = _part->weights || _Weighs(step);
        for (const uint32_t predecessor : ops[op].predecessors) {
            take(predecessor);
        }
    }
    const RigExecBakedSourceLeafIndex *const sources =
        B.sourceWatch.index.get();
    if (!B.spaceLeafIndex || !sources) {
        _reason = "its program is not indexed";
        return;
    }
    const auto taken = [&](uint32_t op) { return _part->ops[op] != 0; };
    // A head leaf holds what the stage says, which no override changes; what
    // a path leaf holds, one can be placed on.
    for (const uint32_t entry : sources->alwaysEntries) {
        const auto begin = sources->ops.begin();
        if (sources->entries[entry].kind !=
                RigExecBakedSourceLeafIndex::Kind::Head &&
            std::any_of(begin + sources->begin[entry],
                        begin + sources->begin[entry + 1], taken)) {
            _part->sourceEntries.push_back(entry);
        }
    }
    _operations = pending.size();
    _stageSerial = evaluator._stageEditSerial;
    _programBuild = evaluator._bakedProgramBuilds;
    _program = evaluator._bakedProgram.get();
}

RigExecPartialEvaluation::~RigExecPartialEvaluation()
{
    // A program built since holds none of this.
    if (!_moved || _evaluator._bakedProgram.get() != _program ||
        _evaluator._bakedProgramBuilds != _programBuild) {
        return;
    }
    if (_evaluator._stageEditSerial != _stageSerial ||
        !_Run(_evaluator._interactiveOverrides)) {
        _program->BumpProgramStamp();
        return;
    }
    // What the last generation published into the resolved inputs.
    RigExecBakedProgramImpl &B = *_program->_impl;
    RigExecBakedPublishPropertyChains(&B);
    for (size_t k = 0; k < B.poseWeightPaths.size(); ++k) {
        B.resolvedInputs->SetProperty(B.poseWeightPaths[k],
                                      VtValue(B.poseWeights[k]));
    }
}

bool
RigExecPartialEvaluation::_Stands() const
{
    const RigExecBakedProgram *const program = _evaluator._bakedProgram.get();
    if (!program || !_evaluator._generationStands ||
        _evaluator._generationSerial != _evaluator._stageEditSerial ||
        !_evaluator._programState.Published() ||
        _evaluator._programState.Stale()) {
        return false;
    }
    const RigExecBakedProgramImpl &B = *program->_impl;
    return B.runState == RigExecBakedRunState::Ran &&
           B.programStamp == B.lastProgramStamp && B.lastTime == _time;
}

bool
RigExecPartialEvaluation::Evaluate(
    const std::vector<RigExecValueOverride> &overrides)
{
    _evaluator._AssertOwnerThread();
    if (!_program || _evaluator._bakedProgram.get() != _program ||
        _evaluator._bakedProgramBuilds != _programBuild ||
        _evaluator._stageEditSerial != _stageSerial) {
        return false;
    }
    // An operation that failed left the program without a last generation.
    if (!_Stands()) {
        _evaluator.Evaluate(_time);
        if (!_Stands() || _evaluator._bakedProgram.get() != _program ||
            _evaluator._bakedProgramBuilds != _programBuild) {
            return false;
        }
    }
    _moved = true;
    std::vector<RigExecValueOverride> held = overrides;
    _evaluator._interactiveOverrides.swap(held);
    _evaluator._RebuildValueInputs();
    const bool ran = _Run(_evaluator._interactiveOverrides);
    _evaluator._interactiveOverrides.swap(held);
    _evaluator._RebuildValueInputs();
    return ran;
}

// RigExecBakedProgram::Run for the masked operations: the samples that an
// override can move, the graph, and no publication. What only the time or the
// stage moves is as the last generation sampled it, and so are the points.
bool
RigExecPartialEvaluation::_Run(
    const std::vector<RigExecValueOverride> &overrides)
{
    TF_PY_ALLOW_THREADS_IN_SCOPE();
    RIGEXEC_PROFILE_SCOPE_CAT(_evaluator._profiler, "EvaluatePart", "evaluate");
    RigExecBakedProgramImpl &B = *_program->_impl;
    if (B.runState != RigExecBakedRunState::Ran ||
        B.programStamp != B.lastProgramStamp ||
        !_program->SetOverrides(overrides)) {
        return false;
    }
    RigExecBakedClearRunStamps(&B);
    B.propertyResults.clear();
    B.resolvedInputs->Clear();
    RigExecBakedPlaceUpstream(&B);
    if (!overrides.empty()) {
        _evaluator._ApplyInteractiveOverridesToResolved(B.resolvedInputs);
    }
    RigExecBakedSampleLeaves(&B, _time, false,
                             RigExecBakedLeafPass::BeforeHead);
    if (_part->weights) {
        for (auto &object : B.weightObjects) {
            RigExecBakedSamplePathLeaves(&B, &object.fieldLeaves, _time, false);
        }
    }
    RigExecBakedSampleLeaves(&B, _time, false,
                             RigExecBakedLeafPass::ChainRouted);
    B.part = _part.get();
    const bool ran = RigExecBakedRunSteps(&B, _time, false);
    B.part = nullptr;
    return ran;
}

bool
RigExecPartialEvaluation::OnlyPlaces(const SdfPath &avar) const
{
    if (!_evaluator._bakedProgram) {
        return false;
    }
    const RigExecBakedProgramImpl &B = *_evaluator._bakedProgram->_impl;
    const SdfPath prim = avar.GetPrimPath();
    const auto has = [&](const std::vector<SdfPath> &paths) {
        return std::find(paths.begin(), paths.end(), prim) != paths.end();
    };
    // Each reads its own avars once. Another reader, over any connections, has
    // a number of its own, or reads through the heads or the resolved inputs.
    const auto readers = B.overridableInputs.find(avar);
    return (has(B.controlPaths) || has(B.jointPaths)) &&
           readers != B.overridableInputs.end() &&
           readers->second.size() == 1 && !B.headOverrideSlots.count(avar) &&
           !RigExecBakedConnectionReaches(B, avar);
}

RigExecPointFrame
RigExecPartialEvaluation::GetFrame(size_t index) const
{
    return RigExecToGf(_program->_impl->fin[_frames[index]]);
}

float
RigExecPartialEvaluation::GetWeight(size_t index) const
{
    return float(_program->_impl->poseWeights[_weights[index]]);
}

} // namespace rigExec
