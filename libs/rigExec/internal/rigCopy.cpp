// Copies a compiled rig for another stage: the evaluator's tables and its
// program are copied on the owner's thread, and whoever takes the copy points
// it at the other stage.
#include "rigExec/api/rigCopy.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/stageReading.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSplice.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/gpuDeformTranslation.h"
#include "rigExec/internal/programCopy.h"
#include "rigExec/internal/rigEvaluatorInternal.h"

#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/base/work/detachedTask.h"
#include "pxr/base/work/loops.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <iterator>
#include <utility>
#include <vector>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;

const bool _verifyCopy = TfGetenvBool("RIGEXEC_VERIFY_COMPILE_SPLICE", false);

// What a frozen clone does without and a program that takes edits needs. Not
// the memos, which it makes anew, and not what a caller holds on the source.
// When a field is added to RigExecBakedProgramImpl, it is added here or to
// _ListClone; RIGEXEC_VERIFY_COMPILE_SPLICE compares a copy with a compile.
void
_ListLive(const Baked &src, Baked *dst, frozenDetail::_ProgramCopy *list)
{
    Baked &D = *dst;
    frozenDetail::_ProgramCopy &copy = *list;
    copy.Fixed(D.requiredStageFramesAdmission,
               src.requiredStageFramesAdmission);
    copy.Fixed(D.sceneDescriptors, src.sceneDescriptors);
    copy.Fixed(D.providerOpOrigin, src.providerOpOrigin);
    copy.Fixed(D.providerAnswerOrigin, src.providerAnswerOrigin);
    copy.Fixed(D.providerRefreshTemplates, src.providerRefreshTemplates);
    copy.Fixed(D.providerRefreshTemplateOps, src.providerRefreshTemplateOps);
    copy(D.providerRefreshError, src.providerRefreshError);
    copy.Fixed(D.pointBindingCount, src.pointBindingCount);
    copy.Fixed(D.presentations, src.presentations);
    copy.Fixed(D.windowDeviceMinPoints, src.windowDeviceMinPoints);
    copy.Fixed(D.composeCycle, src.composeCycle);
    copy.Fixed(D.inputReplayCapture, src.inputReplayCapture);
    copy.Fixed(D.editRoom, src.editRoom);
    copy.Fixed(D.pinnedValues, src.pinnedValues);
    copy.Fixed(D.roundedSkins, src.roundedSkins);
    copy.Fixed(D.shapeFolded, src.shapeFolded);
    copy.Fixed(D.liveInputPaths, src.liveInputPaths);
    copy.Fixed(D.pinnedQueryPaths, src.pinnedQueryPaths);
    copy.Fixed(D.channelPaths.rebuild, src.channelPaths.rebuild);
    copy.Fixed(D.channelPaths.named, src.channelPaths.named);
    copy.Fixed(D.channelPaths.prims, src.channelPaths.prims);
    copy.Fixed(D.channelPaths.routed, src.channelPaths.routed);
    copy.Fixed(D.queriedOverrides, src.queriedOverrides);
    copy.Fixed(D.chainTargets, src.chainTargets);
    copy.Fixed(D.verifyFrozenStatic, src.verifyFrozenStatic);
}

// Every USD handle a program holds.
struct _Handles {
    std::vector<UsdPrim *> prims;
    std::vector<UsdAttribute *> attributes;
    std::vector<UsdAttributeQuery *> queries;

    void Add(UsdPrim &prim)
    {
        prims.push_back(&prim);
    }
    void Add(UsdAttribute &attribute)
    {
        attributes.push_back(&attribute);
    }
    void Add(UsdAttributeQuery &query)
    {
        queries.push_back(&query);
    }
    template <class T> void Add(std::vector<T> &all)
    {
        for (T &one : all)
            Add(one);
    }
    void Add(RigExecBakedPathLeaves &leaves)
    {
        Add(leaves.attributes);
    }
    void Add(Baked::GeomRevision &revision)
    {
        Add(revision.moverPrim);
        Add(revision.leaves);
        for (Baked::GeomBlendChannel &channel : revision.blendChannels) {
            Add(channel.weight);
            for (auto &sample : channel.samples) {
                Add(sample.activation);
                Add(sample.points);
            }
        }
    }
    explicit _Handles(Baked *program)
    {
        Baked &B = *program;
        frozenDetail::_ForEachPatchableInput(B, [this](auto &input) {
            Add(input.query);
            Add(input.resolvedAttr);
            Add(input.head);
        });
        Add(B.xformPrimsBySlot);
        Add(B.assetRoot);
        for (Baked::ConstraintArrays &arrays : B.constraintArrays) {
            Add(arrays.prim);
            for (UsdAttribute &attribute : arrays.attributes)
                Add(attribute);
        }
        for (Baked::Solver &solver : B.solvers)
            Add(solver.ribbonPointsQuery);
        for (Baked::GeomChain &chain : B.chains) {
            Add(chain.baseQuery);
            Add(chain.revisions);
            for (Baked::GeomChain::Derived &derived : chain.derived) {
                Add(derived.baseQuery);
                Add(derived.revision);
            }
        }
        for (Baked::WeightObject &object : B.weightObjects) {
            Add(object.combineTargetPoints);
            Add(object.targetPoints);
            Add(object.samplePoints);
            Add(object.curvePoints);
            Add(object.fieldLeaves);
            Add(object.pointLeaves);
        }
        Add(B.providerLeaves);
        for (RigExecBakedHeadLeaf &leaf : B.headLeaves)
            Add(leaf.attribute);
    }
};

UsdPrim
_On(const UsdStageRefPtr &stage, const UsdPrim &prim)
{
    return prim ? stage->GetPrimAtPath(prim.GetPath()) : UsdPrim();
}

// One that names no attribute yet still names its prim, which may get it.
UsdAttribute
_On(const UsdStageRefPtr &stage, const UsdAttribute &attribute)
{
    const UsdPrim prim = _On(stage, attribute.GetPrim());
    return prim ? prim.GetAttribute(attribute.GetName()) : UsdAttribute();
}

UsdAttributeQuery
_On(const UsdStageRefPtr &stage, const UsdAttributeQuery &query)
{
    return query ? UsdAttributeQuery(_On(stage, query.GetAttribute()))
                 : UsdAttributeQuery();
}

template <class Handle>
void
_Move(const UsdStageRefPtr &stage, const std::vector<Handle *> &handles)
{
    RigExecReadStageInLoop([&] {
        const RigExecStageReadingShare share = RigExecShareStageReading();
        WorkParallelForN(
            handles.size(),
            [&](size_t begin, size_t end) {
                const RigExecStageReadingScope scope(share);
                for (size_t k = begin; k < end; ++k) {
                    if (k % 256 == 0)
                        RigExecPollStageReading();
                    *handles[k] = _On(stage, *handles[k]);
                }
            },
            256);
    });
    RigExecPollStageReading();
}

// Whether each names on the other stage what it names on its own: a prototype
// is numbered by the stage that made it.
bool
_NameTheSame(const _Handles &handles)
{
    return std::none_of(handles.prims.begin(), handles.prims.end(),
                        [](const UsdPrim *prim) {
                            return *prim && prim->IsInPrototype();
                        }) &&
           std::none_of(handles.attributes.begin(), handles.attributes.end(),
                        [](const UsdAttribute *attribute) {
                            const UsdPrim prim = attribute->GetPrim();
                            return prim && prim.IsInPrototype();
                        });
}

struct _ProgramRetirement {
    mutable std::unique_ptr<Baked> program;
    void operator()() const
    {
        program.reset();
    }
};

void
_Retire(std::unique_ptr<Baked> program)
{
    if (RigExecParallelEvaluationEnabled() && !RigExecFrozenSerialActive())
        WorkRunDetachedTask(_ProgramRetirement{std::move(program)});
}

} // namespace

struct RigExecRigCopy::_Impl : TfWeakBase {
    explicit _Impl(const RigExecRigEvaluator &source)
        : evaluator(std::make_unique<RigExecRigEvaluator>(UsdStageRefPtr(),
                                                          source._rigPath))
    {
    }
    ~_Impl()
    {
        TfNotice::Revoke(key);
        if (evaluator)
            RigExecRetireEvaluator(std::move(evaluator));
    }
    void OnChanged(const UsdNotice::ObjectsChanged &, const UsdStageWeakPtr &)
    {
        edited = true;
    }

    /// Without a stage until it is taken.
    std::unique_ptr<RigExecRigEvaluator> evaluator;
    std::atomic<bool> edited{false};
    TfNotice::Key key;
};

RigExecRigCopy::RigExecRigCopy(_Key, std::unique_ptr<_Impl> impl)
    : _impl(std::move(impl))
{
}

RigExecRigCopy::~RigExecRigCopy() = default;

bool
RigExecRigCopy::Stands() const
{
    return !_impl->edited;
}

std::unique_ptr<RigExecRigEvaluator>
RigExecRigCopy::Take(const UsdStageRefPtr &stage, std::string *reason)
{
    const auto refuse = [&](const char *why) {
        if (reason)
            *reason = why;
        return nullptr;
    };
    if (!stage)
        return refuse("there is no stage to put the copy on");
    if (!Stands())
        return refuse("the stage was edited since the rig was copied");
    // Whatever happens to it from here on, it is no copy any more.
    std::unique_ptr<RigExecRigEvaluator> evaluator =
        std::move(_impl->evaluator);
    _impl->edited = true;
    TfNotice::Revoke(_impl->key);
    RigExecRigEvaluator &E = *evaluator;
    Baked &B = *E._bakedProgram->_impl;
    _Handles handles(&B);
    if (!_NameTheSame(handles))
        return refuse("the rig reads an instance's prototype");
    // As the constructor does with a stage.
    E._stage = stage;
    E.UseFromAnyThread();
    E._noticeKey = TfNotice::Register(TfCreateWeakPtr(&E),
                                      &RigExecRigEvaluator::_OnObjectsChanged,
                                      UsdStageWeakPtr(stage));
    try {
        _Move(stage, handles.prims);
        _Move(stage, handles.attributes);
        _Move(stage, handles.queries);
        // What Build has a program read of the evaluator that runs it.
        B.stage = stage;
        B.evaluator = &E;
        B.resolvedInputs = &E._resolvedInputs;
        B.profiler = &E._profiler;
        B.interactiveOverrides = &E._interactiveOverrides;
        B.jointSolverBinding = &B.ownedJointSolverBinding;
        B.solverGuidesEnabled = &E._solverGuidesEnabled;
        // The first run reads everything, as a new program's does.
        B.runState = RigExecBakedRunState::Cold;
        for (const auto &[target, revisions] : E._graphDerivedChains)
            for (const auto &derived : revisions)
                E._derivedCache[derived.target];
        std::string error;
        const bool runs = RigExecRunOffStage([&] {
            if (!RigExecBakedMakeOpState(&B, &error))
                return false;
            if (B.editRoom)
                RigExecBakedKeepSpareOps(&B);
            return true;
        });
        if (!runs) {
            if (reason)
                *reason = std::move(error);
            return nullptr;
        }
    } catch (const RigExecStageReadingStopped &) {
        // Whoever stopped it waits for the stage, not for this.
        RigExecRetireEvaluator(std::move(evaluator));
        throw;
    }
    E._ownerThread = std::this_thread::get_id();
    E._spliceUnverified = _verifyCopy;
    return evaluator;
}

struct RigExecRigCopier::_Impl {
    /// What the copy is of. An edit moves one of these, and so does a compile.
    using Source = std::array<uint64_t, 9>;

    static Source SourceOf(const RigExecRigEvaluator &evaluator)
    {
        const Baked &B = *evaluator._bakedProgram->_impl;
        return {B.instance,
                B.programStamp,
                B.valueEditSerial,
                B.avarConstantSerial,
                B.spliceSerial,
                uint64_t(evaluator._structureDigest),
                evaluator._stageEditSerial,
                evaluator._stageStructureSerial,
                uint64_t(evaluator._bakedProgramBuildAttempts)};
    }

    /// Why \p evaluator cannot be copied now, or null. \p passes when it can
    /// be once it has evaluated, or what is held on it is let go.
    static const char *Refuse(const RigExecRigEvaluator &evaluator,
                              bool *passes);
    using RigState = RigExecRigEvaluator::_CompiledRigState;
    static void ListRigState(const RigState &from, RigState *to,
                             frozenDetail::_ProgramCopy *list);
    /// What a compile and the edits since left in \p from.
    static void ListRig(const RigExecRigEvaluator &from,
                        RigExecRigEvaluator *to,
                        frozenDetail::_ProgramCopy *list);

    using Clock = frozenDetail::_ProgramCopy::Clock;

    /// A copy under way.
    struct Work {
        std::unique_ptr<RigExecRigCopy::_Impl> made;
        std::unique_ptr<Baked> program;
        frozenDetail::_ProgramCopy copy;
    };
    enum class Phase {
        Idle,
        Copying,
        Copied,    ///< every member once
        Assigning, ///< what a run writes, once more
        Assigned
    };

    void Begin(const RigExecRigEvaluator &evaluator)
    {
        const Baked &B = *evaluator._bakedProgram->_impl;
        work = std::make_unique<Work>();
        work->made = std::make_unique<RigExecRigCopy::_Impl>(evaluator);
        work->program = std::make_unique<Baked>();
        frozenDetail::_ListClone(B, work->program.get(), &work->copy);
        _ListLive(B, work->program.get(), &work->copy);
        ListRig(evaluator, work->made->evaluator.get(), &work->copy);
        ran = false;
        phase = Phase::Copying;
    }
    /// Destroys the copy under way, which takes long, on another thread.
    void Drop()
    {
        phase = Phase::Idle;
        if (work && work->program)
            _Retire(std::move(work->program));
        work.reset();
    }

    /// As the last step met them, and when they last differed from the step
    /// before.
    Source source{};
    uint64_t runSerial = 0;
    Clock::time_point changed{};
    /// The tries since Reset.
    int tries = 0;
    Phase phase = Phase::Idle;
    /// Whether the source ran since the pass under way began.
    bool ran = false;
    std::unique_ptr<Work> work;
};

const char *
RigExecRigCopier::_Impl::Refuse(const RigExecRigEvaluator &evaluator,
                                bool *passes)
{
    *passes = false;
    if (evaluator._released || !evaluator._stage || !evaluator._bakedProgram ||
        !evaluator._rigState.Compiled())
        return "the rig has no compiled program";
    if (evaluator._rigState.StructureDirty() ||
        evaluator._programState.Stale() || evaluator._pendingSplice.any ||
        evaluator._rigState.restFramesStale ||
        !evaluator._restEditedProviders.empty()) {
        *passes = true;
        return "an edit is not taken up yet";
    }
    if (!evaluator._heldEdits.empty() || evaluator._bakedProgram->_impl->held) {
        *passes = true;
        return "edits are held on the rig";
    }
    if (!evaluator._upstreamRequested.empty() ||
        !evaluator._upstreamAdmitted.empty() ||
        !evaluator._bakedProgram->_impl->upstream.empty())
        return "upstream values stand on the rig";
    if (evaluator.cpuReference || !evaluator._observers.empty())
        return "the rig is checked against the reference";
    if (evaluator._bakedRoleMode != RigExecBakedRoleMode::Live ||
        evaluator._acceptsGpuDeformPublications ||
        evaluator._bakedProgram->_impl->gpuDeformMode !=
            RigExecGpuDeformMode::Off)
        return "the rig deforms on a GPU or is baked for export";
    return nullptr;
}

void
RigExecRigCopier::_Impl::ListRigState(const RigState &from, RigState *to,
                                      frozenDetail::_ProgramCopy *list)
{
    // Only a compiled rig without edits is copied (Refuse).
    to->Transition(RigState::Edge::Committed);
    to->Transition(RigState::Edge::CommitJoined);
    RigState &D = *to;
    frozenDetail::_ProgramCopy &copy = *list;
    // The gate holds the digest's text, too much for one slice. The bindings
    // below do not compile when a member is added to either struct.
    auto &[valid, read, covered, certain, blends, movers, chainCertain,
           driveParts, connected, connectedAt, drivesAt, chainsCertain,
           drivesCertain, text, paths, pathRoot] = D.digestGate;
    const auto &[fromValid, fromRead, fromCovered, fromCertain, fromBlends,
                 fromMovers, fromChainCertain, fromDriveParts, fromConnected,
                 fromConnectedAt, fromDrivesAt, fromChainsCertain,
                 fromDrivesCertain, fromText, fromPaths, fromPathRoot] =
        from.digestGate;
    copy.Fixed(valid, fromValid);
    copy.Fixed(read, fromRead);
    copy.Fixed(covered, fromCovered);
    // Few, each of a good part of the rig.
    certain.resize(fromCertain.size());
    for (size_t k = 0; k < fromCertain.size(); ++k) {
        auto &[prims, targets, jointElements, closurePrims, closureConnections,
               closureAttributes, valueReads, sampleCountReads, pointCounts] =
            certain[k];
        const auto &[fromPrims, fromTargets, fromJointElements,
                     fromClosurePrims, fromClosureConnections,
                     fromClosureAttributes, fromValueReads,
                     fromSampleCountReads, fromPointCounts] = fromCertain[k];
        copy.Fixed(prims, fromPrims);
        copy.Fixed(targets, fromTargets);
        copy.Fixed(jointElements, fromJointElements);
        copy.Fixed(closurePrims, fromClosurePrims);
        copy.Fixed(closureConnections, fromClosureConnections);
        copy.Fixed(closureAttributes, fromClosureAttributes);
        copy.Fixed(valueReads, fromValueReads);
        copy.Fixed(sampleCountReads, fromSampleCountReads);
        copy.Fixed(pointCounts, fromPointCounts);
    }
    copy.Fixed(blends, fromBlends);
    copy.Fixed(movers, fromMovers);
    copy.Fixed(chainCertain, fromChainCertain);
    copy.Fixed(driveParts, fromDriveParts);
    copy.Fixed(connected, fromConnected);
    copy.Fixed(connectedAt, fromConnectedAt);
    copy.Fixed(drivesAt, fromDrivesAt);
    copy.Fixed(chainsCertain, fromChainsCertain);
    copy.Fixed(drivesCertain, fromDrivesCertain);
    for (size_t k = 0; k < std::size(fromText); ++k)
        copy.Fixed(text[k], fromText[k]);
    copy.Fixed(paths, fromPaths);
    copy.Fixed(pathRoot, fromPathRoot);
    copy.Fixed(D.certainCandidates, from.certainCandidates);
    copy.Fixed(D.certainCandidatesOverflowed, from.certainCandidatesOverflowed);
    copy.Fixed(D.failedCompile, from.failedCompile);
    copy.Fixed(D.restFramesStale, from.restFramesStale);
    copy.Fixed(D.lastNoticeDisposition, from.lastNoticeDisposition);
    copy.Fixed(D.lastNoticePatchedPaths, from.lastNoticePatchedPaths);
}

void
RigExecRigCopier::_Impl::ListRig(const RigExecRigEvaluator &from,
                                 RigExecRigEvaluator *to,
                                 frozenDetail::_ProgramCopy *list)
{
    RigExecRigEvaluator &D = *to;
    frozenDetail::_ProgramCopy &copy = *list;
    copy.Fixed(D._jointPaths, from._jointPaths);
    copy.Fixed(D._controlPaths, from._controlPaths);
    copy.Fixed(D._jointSolverBinding, from._jointSolverBinding);
    copy.Fixed(D._solverBatches, from._solverBatches);
    copy.Fixed(D._solverJoints, from._solverJoints);
    copy.Fixed(D._solverDependencies, from._solverDependencies);
    copy.Fixed(D._nativePoseDependencies, from._nativePoseDependencies);
    copy.Fixed(D._nativePoseOrdinals, from._nativePoseOrdinals);
    copy.Fixed(D._nativeProviderPaths, from._nativeProviderPaths);
    copy.Fixed(D._restCompiledRigProviderPaths,
               from._restCompiledRigProviderPaths);
    copy.Fixed(D._compiledRigRestsConstant, from._compiledRigRestsConstant);
    copy(D._compiledRigRestFrames, from._compiledRigRestFrames);
    copy(D._restTime, from._restTime);
    copy.Fixed(D._poseProviderAnchors, from._poseProviderAnchors);
    copy.Fixed(D._interveningXformProviders, from._interveningXformProviders);
    copy.Fixed(D._poseProviderInputs, from._poseProviderInputs);
    copy.Fixed(D._hierarchicalProviderSet, from._hierarchicalProviderSet);
    copy.Fixed(D._providerPaths, from._providerPaths);
    copy.Fixed(D._providerIndex, from._providerIndex);
    copy.Fixed(D._hierDescendants, from._hierDescendants);
    copy.Fixed(D._nativeGuideSolvers, from._nativeGuideSolvers);
    copy.Fixed(D._poseInterpolators, from._poseInterpolators);
    copy.Fixed(D._poseWeightProperties, from._poseWeightProperties);
    copy.Fixed(D._graphChains, from._graphChains);
    copy.Fixed(D._nativePhaseCheckpoints, from._nativePhaseCheckpoints);
    copy.Fixed(D._spaceSwitches, from._spaceSwitches);
    copy.Fixed(D._propertyChains, from._propertyChains);
    copy.Fixed(D._scalarPrimvarTargets, from._scalarPrimvarTargets);
    copy.Fixed(D._scalarPrimvarNames, from._scalarPrimvarNames);
    copy.Fixed(D._phasedConnections, from._phasedConnections);
    copy.Fixed(D._propertyChainInputs, from._propertyChainInputs);
    copy.Fixed(D._propertyChainMoverInputs, from._propertyChainMoverInputs);
    copy.Fixed(D._propertyChainOrder, from._propertyChainOrder);
    copy.Fixed(D._xformDerivedProviders, from._xformDerivedProviders);
    copy.Fixed(D._ribbonDriverPoints, from._ribbonDriverPoints);
    copy.Fixed(D._frameConstraints, from._frameConstraints);
    copy.Fixed(D._frameChains, from._frameChains);
    copy.Fixed(D._graphDerivedChains, from._graphDerivedChains);
    copy.Fixed(D._movers, from._movers);
    copy.Fixed(D._falloffLutOverrides, from._falloffLutOverrides);
    copy.Fixed(D._currentPhaseWeights, from._currentPhaseWeights);
    copy.Fixed(D._nativeVolumeProviders, from._nativeVolumeProviders);
    copy.Fixed(D._editRoom, from._editRoom);
    copy.Fixed(D._structureDigest, from._structureDigest);
    ListRigState(from._rigState, &D._rigState, list);
    copy(D._programState, from._programState);
    copy.Fixed(D._skippedOperations, from._skippedOperations);
    copy.Fixed(D._roundedSkinsNoted, from._roundedSkinsNoted);
    // The program files what it read of the stage under this count.
    copy.Fixed(D._stageEditSerial, from._stageEditSerial);
    copy.Fixed(D._stageStructureSerial, from._stageStructureSerial);
    copy.Fixed(D._heldEditChanges, from._heldEditChanges);
    // None of the edits before it are told.
    copy.Fixed(D._valueEditsFloor, from._stageEditSerial);
}

RigExecRigCopier::RigExecRigCopier() : _impl(std::make_unique<_Impl>())
{
}

RigExecRigCopier::~RigExecRigCopier()
{
    Reset();
}

void
RigExecRigCopier::Reset()
{
    _impl->Drop();
    _impl->tries = 0;
}

RigExecRigCopier::State
RigExecRigCopier::Step(const RigExecRigEvaluator &evaluator,
                       double milliseconds,
                       std::shared_ptr<RigExecRigCopy> *copy,
                       std::string *reason)
{
    using Clock = _Impl::Clock;
    evaluator._AssertOwnerThread();
    const Clock::time_point now = Clock::now();
    const bool whole = !(milliseconds > 0.0);
    const Clock::time_point stop =
        whole
            ? Clock::time_point::max()
            : now +
                  std::chrono::duration_cast<Clock::duration>(
                      std::chrono::duration<double, std::milli>(milliseconds));
    const auto answer = [&](State state, const char *why) {
        if (reason)
            *reason = why;
        return state;
    };
    bool passes = false;
    if (const char *why = _Impl::Refuse(evaluator, &passes)) {
        _impl->Drop();
        _impl->changed = now;
        return answer(passes && !whole ? State::Resting : State::Refused, why);
    }
    const Baked &B = *evaluator._bakedProgram->_impl;
    const _Impl::Source source = _Impl::SourceOf(evaluator);
    if (_impl->source != source) {
        _impl->Drop();
        _impl->source = source;
        _impl->changed = now;
    }
    const bool ran = _impl->runSerial != B.runSerial;
    if (ran) {
        _impl->runSerial = B.runSerial;
        _impl->changed = now;
    }
    // Every try but the first waits until the rig has rested, and they end.
    const auto mayTry = [&](State *state) {
        if (whole)
            return true;
        if (_impl->tries == kTries) {
            _impl->Drop();
            *state = answer(State::Refused, "the rig kept changing");
            return false;
        }
        if (_impl->tries &&
            now - _impl->changed < std::chrono::milliseconds(kRest)) {
            *state = answer(State::Resting, "the rig changed just now");
            return false;
        }
        ++_impl->tries;
        return true;
    };
    using Phase = _Impl::Phase;
    State state = State::Working;
    if (_impl->phase == Phase::Idle) {
        if (!mayTry(&state))
            return state;
        _impl->Begin(evaluator);
        if (!whole)
            return state;
    } else if (ran) {
        _impl->ran = true;
    }
    frozenDetail::_ProgramCopy &list = _impl->work->copy;
    if (_impl->phase == Phase::Copying) {
        if (list.Run(stop, /* parallel = */ true))
            _impl->phase = Phase::Copied;
        if (!whole)
            return state;
    }
    // Where nothing ran in between, the slices are of one run as they are.
    if (_impl->ran) {
        // The first pass over what a run writes is the try's own.
        if (_impl->phase != Phase::Copied && !mayTry(&state))
            return state;
        list.Rewind();
        _impl->ran = false;
        _impl->phase = Phase::Assigning;
    }
    if (_impl->phase == Phase::Assigning) {
        if (list.Assign(stop))
            _impl->phase = Phase::Assigned;
        if (!whole)
            return state;
    }
    _Impl::Work &work = *_impl->work;
    if (B.verifyFrozenStatic)
        TF_VERIFY(work.copy.Stand(),
                  "a copy of the rig has a member that was written since");
    frozenDetail::_ResetClone(B, work.program.get(), /* parallel = */ true);
    RigExecRigCopy::_Impl &made = *work.made;
    made.evaluator->_bakedProgram = std::make_unique<RigExecBakedProgram>(
        RigExecBakedProgram::_FactoryTag(0), std::move(work.program));
    // Every edit from here on goes to the listener; those before moved a
    // serial above.
    made.key = TfNotice::Register(TfCreateWeakPtr(&made),
                                  &RigExecRigCopy::_Impl::OnChanged,
                                  UsdStageWeakPtr(evaluator._stage));
    *copy = std::make_shared<RigExecRigCopy>(RigExecRigCopy::_Key(0),
                                             std::move(work.made));
    _impl->Drop();
    return State::Done;
}

} // namespace rigExec
