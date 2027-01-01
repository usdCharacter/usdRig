// The room a program keeps for edits: how much is left, and a program with
// all of it taken over from another evaluator. See roomRefill.h.
#include "rigExec/api/roomRefill.h"

#include "rigExec/api/evaluationObserver.h"
#include "rigExec/api/stageReading.h"
#include "rigExec/internal/bakedProgramImpl.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"

#include <algorithm>
#include <condition_variable>
#include <iterator>
#include <memory>
#include <mutex>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace rigExec {

namespace {

const bool _verifySplice = TfGetenvBool("RIGEXEC_VERIFY_COMPILE_SPLICE", false);

/// Whether so little of \p built is \p left that it is worth refilling: half.
bool
_IsLow(size_t left, size_t built)
{
    return left * 2 <= built;
}

} // namespace

bool
RigExecRigEvaluator::IsEditRoomLow() const
{
    if (!_editRoom || !_bakedProgram || !_rigState.Compiled() ||
        _rigState.StructureDirty() || _programState.Stale())
        return false;
    const RigExecBakedProgramImpl &B = *_bakedProgram->_impl;
    if (!B.editRoom || B.gpuDeformMode != RigExecGpuDeformMode::Off)
        return false;
    size_t interpolators = 0;
    for (const auto &drive : B.poseInterpolators) {
        if (drive.spare) {
            ++interpolators;
            continue;
        }
        size_t poses = 0;
        for (int slot = drive.weightBegin; slot < drive.weightEnd; ++slot)
            poses += B.poseWeightPaths[size_t(slot)].IsEmpty();
        if (_IsLow(poses, kRigExecBakedPoseRoom))
            return true;
    }
    if (_IsLow(interpolators, kRigExecBakedInterpolatorRoom))
        return true;
    for (const int size : kRigExecBakedChainRoom) {
        const auto built = std::count(std::begin(kRigExecBakedChainRoom),
                                      std::end(kRigExecBakedChainRoom), size);
        const auto left = std::count_if(
            B.propertyChains.begin(), B.propertyChains.end(),
            [size](const auto &chain) {
                return chain.spare && chain.revisions.size() == size_t(size);
            });
        if (_IsLow(size_t(left), size_t(built)))
            return true;
    }
    return false;
}

bool
RigExecRigEvaluator::TakeProgramOf(RigExecRigEvaluator *fresh)
{
    _AssertOwnerThread();
    const auto settled = [](const RigExecRigEvaluator &evaluator) {
        return evaluator._bakedProgram && evaluator._rigState.Compiled() &&
               !evaluator._rigState.StructureDirty() &&
               !evaluator._programState.Stale() &&
               !evaluator._pendingSplice.any &&
               !evaluator._rigState.restFramesStale &&
               evaluator._restEditedProviders.empty();
    };
    if (!fresh || fresh == this || !settled(*this) || !settled(*fresh) ||
        fresh->_stage != _stage || fresh->_rigPath != _rigPath ||
        fresh->_structureDigest != _structureDigest ||
        fresh->_skippedOperations != _skippedOperations ||
        fresh->_editRoom != _editRoom ||
        fresh->_bakedRoleMode != _bakedRoleMode ||
        fresh->_bakedExportKeep != _bakedExportKeep ||
        fresh->_acceptsGpuDeformPublications != _acceptsGpuDeformPublications ||
        fresh->cpuReference != cpuReference)
        return false;
    std::unique_ptr<RigExecBakedProgram> outgoing = std::move(_bakedProgram);
    _bakedProgram = std::move(fresh->_bakedProgram);
    RigExecBakedProgramImpl &B = *_bakedProgram->_impl;
    // What Build has a program read of the evaluator that runs it.
    B.evaluator = this;
    B.resolvedInputs = &_resolvedInputs;
    B.profiler = &_profiler;
    B.interactiveOverrides = &_interactiveOverrides;
    B.solverGuidesEnabled = &_solverGuidesEnabled;
    // A snapshot or an index made of the outgoing program is older than any
    // of this one.
    const RigExecBakedProgramImpl &P = *outgoing->_impl;
    B.valueEditSerial = std::max(B.valueEditSerial, P.valueEditSerial) + 1;
    B.spliceSerial = std::max(B.spliceSerial, P.spliceSerial) + 1;
    std::fill(B.editSerial.begin(), B.editSerial.end(), B.valueEditSerial);
    // What it read of the stage is filed under the other evaluator's count of
    // the edits.
    const auto refile = [&](uint64_t *serial) {
        const bool current = *serial == fresh->_stageEditSerial;
        *serial = _stageEditSerial;
        return current;
    };
    B.interveningSample.written =
        refile(&B.interveningSample.serial) && B.interveningSample.written;
    for (auto &arrays : B.constraintArrays)
        arrays.sampled = refile(&arrays.serial) && arrays.sampled;
    // Its scene is let go here for the memo to have alone; one only it holds
    // is left to whoever destroys it.
    if (P.sceneDescriptors.use_count() > 1)
        outgoing->ReleaseSceneDescriptors();
    outgoing->ReleaseStageReferences();
    _generationStands = false;
    // Those held now, over the stage as this evaluator counts its edits.
    _PlaceHeldEdits();
    ++_takenPrograms;
    _spliceUnverified = _verifySplice;
    // The evaluator it came from takes the outgoing one with it.
    fresh->_bakedProgram = std::move(outgoing);
    _Notify([&](RigExecEvaluationObserver &observer) {
        observer.ProgramReplaced(*this);
    });
    return true;
}

void
RigExecRigEvaluator::_HearNoMore()
{
    TfNotice::Revoke(_noticeKey);
}

/// One compile and what became of it. The worker makes the evaluator's
/// program, waits to hear that it was taken or dropped, and destroys what is
/// left: no one waits for that.
struct RigExecRoomRefill::_Impl {
    explicit _Impl(RigExecRigEvaluator &evaluator) : evaluator(evaluator)
    {
    }

    enum class State {
        /// Nothing made, being made or waiting.
        None,
        Making,
        Ready,
        /// Taken, dropped or failed: what is left is the worker's to destroy.
        Ending,
    };

    void Work(UsdTimeCode time);
    /// Ends the refill that runs or waits, with no worker on the stage.
    void End();

    RigExecRigEvaluator &evaluator;
    std::thread worker;
    std::shared_ptr<RigExecStageReading> reading;
    std::unique_ptr<RigExecRigEvaluator> fresh;
    /// Guards what is below, and \a fresh hearing of the stage no more.
    mutable std::mutex mutex;
    std::condition_variable ended;
    State state = State::None;
    /// Whether the worker has nothing left to do.
    bool idle = true;
    /// Whether \a fresh holds the stage. Only the worker lets go of it: once
    /// stopped it reads no more, but still clears away what it was making.
    bool holding = false;
    /// The evaluator's stage edit serial at Begin, and the one at which the
    /// last compile that was not stopped made nothing.
    uint64_t serial = 0, failed = uint64_t(-1);
};

void
RigExecRoomRefill::_Impl::Work(UsdTimeCode time)
{
    bool made = false, stopped = false;
    try {
        const RigExecStageReadingScope scope(reading);
        made = fresh->Compile(nullptr) && fresh->GetBakedProgram() &&
               fresh->Evaluate(time).valid;
        RigExecPollStageReading();
    } catch (const RigExecStageReadingStopped &) {
        made = false;
        stopped = true;
    } catch (const std::exception &error) {
        // Room is only ever missed, never needed.
        TF_WARN("RigExec: no new edit room: %s", error.what());
        made = false;
    }
    {
        std::unique_lock<std::mutex> lock(mutex);
        if (state == State::Making) {
            state = made ? State::Ready : State::Ending;
            if (!made && !stopped)
                failed = serial;
        }
        ended.wait(lock, [this] { return state == State::Ending; });
        fresh->ReleaseStage();
        holding = false;
        ended.notify_all();
    }
    fresh.reset();
    const std::lock_guard<std::mutex> lock(mutex);
    idle = true;
}

void
RigExecRoomRefill::_Impl::End()
{
    {
        const std::lock_guard<std::mutex> lock(mutex);
        if (state != State::Making && state != State::Ready)
            return;
    }
    reading->Stop();
    reading->WaitUntilLeft();
    const std::lock_guard<std::mutex> lock(mutex);
    if (state == State::Ending)
        return;
    fresh->_HearNoMore();
    state = State::Ending;
    ended.notify_all();
}

RigExecRoomRefill::RigExecRoomRefill(RigExecRigEvaluator &evaluator)
    : _impl(std::make_unique<_Impl>(evaluator))
{
}

RigExecRoomRefill::~RigExecRoomRefill()
{
    _impl->End();
    if (_impl->worker.joinable())
        _impl->worker.join();
}

bool
RigExecRoomRefill::Begin(UsdTimeCode time)
{
    _Impl &I = *_impl;
    RigExecRigEvaluator &E = I.evaluator;
    E._AssertOwnerThread();
    {
        const std::lock_guard<std::mutex> lock(I.mutex);
        if (!I.idle || I.failed == E._StageNotices())
            return false;
    }
    if (E.cpuReference || E._acceptsGpuDeformPublications || !E.IsEditRoomLow())
        return false;
    if (I.worker.joinable())
        I.worker.join();
    I.fresh = std::make_unique<RigExecRigEvaluator>(E._stage, E._rigPath);
    RigExecRigEvaluator &F = *I.fresh;
    F.UseFromAnyThread();
    F.SetEditRoom(true);
    F.SetBakedRoleMode(E._bakedRoleMode, E._bakedExportKeep);
    F.SetPublishWeightFields(E._publishWeightFields);
    F.SetSolverGuidesEnabled(E._solverGuidesEnabled);
    F.SetUpstreamInputs(E._upstreamRequested);
    F.SetInteractiveOverrides(E._interactiveOverrides);
    F.SetHeldEdits(E._heldEdits);
    {
        // Cancel may come from another thread.
        const std::lock_guard<std::mutex> lock(I.mutex);
        I.reading = std::make_shared<RigExecStageReading>();
        I.serial = E._StageNotices();
        I.state = _Impl::State::Making;
        I.idle = false;
        I.holding = true;
    }
    try {
        I.worker = std::thread([&I, time] { I.Work(time); });
    } catch (const std::system_error &) {
        I.fresh.reset();
        const std::lock_guard<std::mutex> lock(I.mutex);
        I.state = _Impl::State::None;
        I.idle = true;
        I.holding = false;
        return false;
    }
    return true;
}

bool
RigExecRoomRefill::IsRunning() const
{
    const std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->state == _Impl::State::Making ||
           _impl->state == _Impl::State::Ready;
}

bool
RigExecRoomRefill::IsReady() const
{
    const std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->state == _Impl::State::Ready;
}

void
RigExecRoomRefill::Cancel()
{
    const std::lock_guard<std::mutex> lock(_impl->mutex);
    if (_impl->state == _Impl::State::Making)
        _impl->reading->Stop();
}

void
RigExecRoomRefill::Stop()
{
    _impl->End();
}

void
RigExecRoomRefill::ReleaseStage()
{
    _impl->End();
    std::unique_lock<std::mutex> lock(_impl->mutex);
    _impl->ended.wait(lock, [this] { return !_impl->holding; });
}

bool
RigExecRoomRefill::Take()
{
    _Impl &I = *_impl;
    if (!IsReady())
        return false;
    const bool taken = I.serial == I.evaluator._StageNotices() &&
                       I.fresh->_StageNotices() == 0 &&
                       I.evaluator.TakeProgramOf(I.fresh.get());
    if (!taken && I.serial == I.evaluator._StageNotices()) {
        const std::lock_guard<std::mutex> lock(I.mutex);
        I.failed = I.serial;
    }
    I.End();
    return taken;
}

} // namespace rigExec
