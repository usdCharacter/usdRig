// Stage-side program snapshot construction and constant patching.

#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/inputReplay.h"
#include "rigExec/internal/oracleDispatch.h"
#include "rigExec/internal/bakedOpValues.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/work/loops.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace rigExec {

using namespace frozenDetail;

namespace {

TF_DEFINE_PRIVATE_TOKENS(
    _tokens,
    ((inputsEnabled, SchemaAttrText::inputsEnabled))
    ((inputsDefaultWeight, SchemaAttrText::inputsDefaultWeight))
    ((rigExecSkinningMethod, SchemaAttrText::rigExecSkinningMethod))
);

} // namespace

namespace frozenDetail {

namespace {

// Lets go of a scratch buffer whose contents are not state.
template <class T>
void
_DropScratch(std::vector<T> *scratch)
{
    std::vector<T>().swap(*scratch);
}

// A revision's idle scratch: every step that reads one of these buffers
// fills it first in the same step.
void
_DropRevisionScratch(RigExecBakedProgramImpl::GeomRevision *revision)
{
    _DropScratch(&revision->resolveScratch);
    _DropScratch(&revision->wholeEntering);
    for (RigExecBakedPointsBinding &binding : revision->pointBindings) {
        _DropScratch(&binding.gather);
    }
    for (auto &channel : revision->blendChannels) {
        for (auto &sample : channel.samples) {
            _DropScratch(&sample.pointBinding.gather);
        }
    }
}

} // namespace

namespace {

/// A copy of many members that whoever holds their source makes a slice at a
/// time, letting go of the source in between.
///
/// What a run of the source writes may differ from slice to slice, and members
/// that name one another's versions must be of one run. So the last slice
/// (Finish) assigns every such member again, all at once, over the copy the
/// slices left, whose allocations it keeps. Only a member added as Fixed is
/// copied once: nothing but an edit writes it, and an edit starts the copy
/// again.
class _ProgramCopy {
public:
    using Clock = std::chrono::steady_clock;

    /// Adds a member.
    template <class T> void operator()(T &to, const T &from)
    {
        _Add(to, from);
        _again.push_back({&to, &from, &_Again<T>});
        if constexpr (_Compares<T>::value)
            _run.push_back({&to, &from, &_Same<T>});
    }

    /// Adds a member that only a compile or an edit writes.
    template <class T> void Fixed(T &to, const T &from)
    {
        _Add(to, from);
        if constexpr (_Compares<T>::value)
            _fixed.push_back({&to, &from, &_Same<T>});
    }

    /// Adds the members two ties name, one by one.
    template <class... T, class... U>
    void Each(std::tuple<T &...> to, std::tuple<U &...> from)
    {
        _Each(to, from, std::index_sequence_for<T...>());
    }

    /// Adds a member the clone fills itself: only its size is copied.
    template <class T>
    void Sized(std::vector<T> &to, const std::vector<T> &from)
    {
        _pieces.push_back(
            {&to, &from,
             [](void *sized, const void *source, Clock::time_point stop) {
                 return Grow(
                     static_cast<std::vector<T> *>(sized),
                     static_cast<const std::vector<T> *>(source)->size(), stop,
                     [](T *, size_t) {});
             }});
    }

    /// Grows \p to to \p size elements, each made and handed to \p fill, until
    /// \p stop: whether it has them all.
    template <class T, class Fill>
    static bool Grow(std::vector<T> *to, size_t size, Clock::time_point stop,
                     const Fill &fill)
    {
        to->reserve(size);
        for (size_t k = to->size(); k < size; ++k) {
            to->emplace_back();
            fill(&to->back(), k);
            if ((k + 1) % _kStrideOf<T> == 0 && Clock::now() >= stop)
                return k + 1 == size;
        }
        return true;
    }

    /// Runs \p copy as a member's: once, or again until it answers true.
    void Also(RigExecBakedProgramImpl &to, const RigExecBakedProgramImpl &from,
              bool (*copy)(void *to, const void *from, Clock::time_point stop))
    {
        _pieces.push_back({&to, &from, copy});
    }

    /// Copies until \p stop, on the work pool when \p parallel: true once
    /// every member has been copied.
    bool Run(Clock::time_point stop, bool parallel)
    {
        std::atomic<size_t> next{0};
        const auto work = [&](size_t, size_t) {
            // The first piece whatever the time, so that every call goes on.
            for (size_t k; (next == 0 || Clock::now() < stop) &&
                           (k = next++) < _pieces.size();)
                if (_pieces[k].copy(_pieces[k].to, _pieces[k].from, stop))
                    _pieces[k].copy = nullptr;
        };
        if (parallel)
            WorkParallelForN(_pieces.size(), work, 1);
        else
            work(0, 0);
        _pieces.erase(
            std::remove_if(_pieces.begin(), _pieces.end(),
                           [](const Piece &piece) { return !piece.copy; }),
            _pieces.end());
        return _pieces.empty();
    }

    /// Whether Run has copied every member.
    bool Done() const
    {
        return _pieces.empty();
    }

    /// Whether every member that can be compared is still the source's.
    bool Stand() const
    {
        return FixedStand() &&
               std::all_of(_run.begin(), _run.end(), [](const Fact &fact) {
                   return fact.same(fact.to, fact.from);
               });
    }

    /// Assigns every member a run writes again.
    void Finish(bool parallel)
    {
        const auto work = [&](size_t begin, size_t end) {
            for (size_t k = begin; k < end; ++k)
                _again[k].assign(_again[k].to, _again[k].from, parallel);
        };
        if (parallel)
            WorkParallelForN(_again.size(), work, 1);
        else
            work(0, _again.size());
    }

    /// Whether the Fixed members that can be compared are still the source's.
    bool FixedStand() const
    {
        return std::all_of(_fixed.begin(), _fixed.end(), [](const Fact &fact) {
            return fact.same(fact.to, fact.from);
        });
    }

private:
    /// Copies its member on until \p stop; true when whole.
    struct Piece {
        void *to;
        const void *from;
        bool (*copy)(void *to, const void *from, Clock::time_point stop);
    };
    struct Assigned {
        void *to;
        const void *from;
        void (*assign)(void *to, const void *from, bool parallel);
    };

    struct Fact {
        const void *to;
        const void *from;
        bool (*same)(const void *to, const void *from);
    };

    /// Whether T compares, by its element where it is a container: those
    /// claim to whatever they hold.
    template <class T, class = void> struct _Compares : std::false_type {};
    template <class T>
    struct _Compares<T, std::void_t<decltype(std::declval<const T &>() ==
                                             std::declval<const T &>())>>
        : std::true_type {};
    template <class T> struct _Compares<std::vector<T>, void> : _Compares<T> {};
    template <class T>
    struct _Compares<std::optional<T>, void> : _Compares<T> {};
    template <class K, class V, class L>
    struct _Compares<std::map<K, V, L>, void> : _Compares<V> {};
    template <class K, class V>
    struct _Compares<std::pair<K, V>, void>
        : std::conjunction<_Compares<K>, _Compares<V>> {};

    /// The elements copied between two looks at the clock: fewer of a big
    /// kind, which holds more besides.
    static constexpr size_t _kStride = 64;
    template <class T>
    static constexpr size_t _kStrideOf = sizeof(T) >= 1024  ? 1
                                         : sizeof(T) >= 256 ? 8
                                                            : _kStride;
    /// The bytes of elements, less what they point to, that one task assigns.
    static constexpr size_t _kGrain = 16384;

    template <class To, class From, size_t... I>
    void _Each(To &to, From &from, std::index_sequence<I...>)
    {
        ((*this)(std::get<I>(to), std::get<I>(from)), ...);
    }

    template <class T> void _Add(T &to, const T &from)
    {
        _pieces.push_back({&to, &from, &_Some<T>});
    }

    template <class T> static bool _Same(const void *to, const void *from)
    {
        return *static_cast<const T *>(to) == *static_cast<const T *>(from);
    }

    template <class T>
    static bool _Some(void *to, const void *from, Clock::time_point stop)
    {
        return _Copy(*static_cast<T *>(to), *static_cast<const T *>(from),
                     stop);
    }

    template <class T>
    static void _Again(void *to, const void *from, bool parallel)
    {
        _Assign(*static_cast<T *>(to), *static_cast<const T *>(from), parallel);
    }

    template <class T>
    static bool _Copy(T &to, const T &from, Clock::time_point)
    {
        to = from;
        return true;
    }

    template <class T>
    static bool _Copy(std::vector<T> &to, const std::vector<T> &from,
                      Clock::time_point stop)
    {
        if constexpr (std::is_trivially_copyable_v<T>) {
            to = from;
            return true;
        } else {
            // A run may have resized it since the last slice; Finish makes
            // the copy the source's again.
            to.reserve(from.size());
            for (size_t k = to.size(); k < from.size(); ++k) {
                to.push_back(from[k]);
                if ((k + 1) % _kStrideOf<T> == 0 && Clock::now() >= stop)
                    return k + 1 == from.size();
            }
            return true;
        }
    }

    using _Chain = RigExecBakedProgramImpl::GeomChain;

    /// A chain at a time, then its revisions and derived targets one by one: a
    /// body's chain holds most of the rig.
    static bool _Copy(std::vector<_Chain> &to, const std::vector<_Chain> &from,
                      Clock::time_point stop)
    {
        to.reserve(from.size());
        size_t c = to.size();
        if (c && (to[c - 1].revisions.size() < from[c - 1].revisions.size() ||
                  to[c - 1].derived.size() < from[c - 1].derived.size()))
            --c;
        for (; c < from.size(); ++c) {
            if (c == to.size()) {
                to.emplace_back();
                static_cast<RigExecBakedGeomChainFacts &>(to[c]) = from[c];
            }
            if (!_Copy(to[c].revisions, from[c].revisions, stop) ||
                !_Copy(to[c].derived, from[c].derived, stop))
                return false;
            if (Clock::now() >= stop)
                return c + 1 == from.size();
        }
        return true;
    }

    template <class C>
    static bool _CopyOrdered(C &to, const C &from, Clock::time_point stop)
    {
        auto at = from.begin();
        if (!to.empty()) {
            if constexpr (std::is_same_v<typename C::key_type,
                                         typename C::value_type>)
                at = from.upper_bound(*to.rbegin());
            else
                at = from.upper_bound(to.rbegin()->first);
        }
        for (size_t n = 1; at != from.end(); ++at, ++n) {
            to.emplace_hint(to.end(), *at);
            if (n % _kStrideOf<typename C::value_type> == 0 &&
                Clock::now() >= stop)
                return std::next(at) == from.end();
        }
        return true;
    }

    template <class K, class V, class L>
    static bool _Copy(std::map<K, V, L> &to, const std::map<K, V, L> &from,
                      Clock::time_point stop)
    {
        return _CopyOrdered(to, from, stop);
    }

    template <class K, class L>
    static bool _Copy(std::set<K, L> &to, const std::set<K, L> &from,
                      Clock::time_point stop)
    {
        return _CopyOrdered(to, from, stop);
    }

    template <class T> static void _Assign(T &to, const T &from, bool)
    {
        to = from;
    }

    template <class T>
    static void _Assign(std::vector<T> &to, const std::vector<T> &from,
                        bool parallel)
    {
        const size_t grain = std::max(size_t(1), _kGrain / sizeof(T));
        if (!parallel || std::is_trivially_copyable_v<T> ||
            to.size() != from.size() || from.size() <= grain) {
            to = from;
            return;
        }
        WorkParallelForN(
            from.size(),
            [&to, &from](size_t begin, size_t end) {
                for (size_t k = begin; k < end; ++k)
                    to[k] = from[k];
            },
            grain);
    }

    static void _Assign(std::vector<_Chain> &to,
                        const std::vector<_Chain> &from, bool parallel)
    {
        if (!parallel || to.size() != from.size()) {
            to = from;
            return;
        }
        WorkParallelForN(
            from.size(),
            [&to, &from](size_t begin, size_t end) {
                for (size_t c = begin; c < end; ++c) {
                    static_cast<RigExecBakedGeomChainFacts &>(to[c]) = from[c];
                    _Assign(to[c].revisions, from[c].revisions, true);
                    _Assign(to[c].derived, from[c].derived, true);
                }
            },
            1);
    }

    std::vector<Piece> _pieces;
    std::vector<Assigned> _again;
    std::vector<Fact> _fixed, _run;
};

// The members of a RigExecBakedPathLeaves, to copy one by one. The binding names
// all of them, so a member added there does not compile until it is added here;
// the same for the source watch.
template <class Leaves>
auto
_LeafParts(Leaves &all)
{
    auto &[decl, attributes, hops, varying, compiledRig, overrideReached, walks,
           exactVersions, exactRecordIndices, exactValueTypes, values,
           consumedValues, changed, versions, observed, observedVersions,
           observedRuns, mustSample, refs, spare, sampled, time, stamp,
           overrides, chainSerial] = all;
    return std::tie(decl, attributes, hops, varying, compiledRig,
                    overrideReached, walks, exactVersions, exactRecordIndices,
                    exactValueTypes, values, consumedValues, changed, versions,
                    observed, observedVersions, observedRuns, mustSample, refs,
                    spare, sampled, time, stamp, overrides, chainSerial);
}

template <class Leaves>
auto
_WatchParts(Leaves &all)
{
    auto &[index, serial, typed, values, words, publishWeightFields, exact,
           dirty, flagCompiledRig, avarSerial, overrideSlotsHeld, dirtyList,
           standing, standingStale, sparseVisit] = all;
    return std::tie(index, serial, typed, values, words, publishWeightFields,
                    exact, dirty, flagCompiledRig, avarSerial,
                    overrideSlotsHeld, dirtyList, standing, standingStale,
                    sparseVisit);
}

void _ListSized(const RigExecBakedProgramImpl &src,
                RigExecBakedProgramImpl *dst, _ProgramCopy *list);

// Memberwise program clone. The copy is explicit, field by field, in struct
// order. Live pointers are nulled -- the worker repoints
// the ones it uses at worker-owned state -- and every other field is
// copied, including the per-frame working state (the history the frozen
// run branches from) and the USD handles (copied but dead; see the audit).
// When a field is added to RigExecBakedProgramImpl, it must be added here:
// a missing compiled rig field silently changes the frozen run's answers, and a
// missing per-frame field silently changes its history. The bit-identity
// test is the backstop, not the discipline. Add a field as copy.Fixed only
// when nothing but Build and the edits that move an edit serial write it.
void
_ListClone(const RigExecBakedProgramImpl &src, RigExecBakedProgramImpl *dst,
           _ProgramCopy *list)
{
    RigExecBakedProgramImpl &D = *dst;
    _ProgramCopy &copy = *list;
    copy(D.assetRootPath, src.assetRootPath);
    copy(D.ownedJointSolverBinding, src.ownedJointSolverBinding);
    copy(D.cycleExclusionProof, src.cycleExclusionProof);
    copy(D.cycleSkipReasons, src.cycleSkipReasons);
    copy(D.hasPropertyChains, src.hasPropertyChains);
    copy.Fixed(D.paths, src.paths);
    copy(D.pathTexts, src.pathTexts);
    copy.Fixed(D.index, src.index);
    copy(D.slotKind, src.slotKind);
    copy(D.providerActive, src.providerActive);
    copy(D.parent, src.parent);
    copy(D.propParent, src.propParent);
    copy(D.xformSlots, src.xformSlots);
    copy(D.xformPrimsBySlot, src.xformPrimsBySlot);
    copy(D.assetRoot, src.assetRoot);
    copy(D.constraintArrays, src.constraintArrays);
    copy(D.nativeSources, src.nativeSources);
    copy.Fixed(D.ladders, src.ladders);
    copy(D.interveningSlots, src.interveningSlots);
    copy(D.interveningAnchors, src.interveningAnchors);
    copy(D.interveningOf, src.interveningOf);
    copy(D.ladderVarying, src.ladderVarying);
    copy(D.ladderOverrides, src.ladderOverrides);
    copy(D.restChainVaries, src.restChainVaries);
    copy(D.posedAuthored, src.posedAuthored);
    copy(D.posedAuthoredM, src.posedAuthoredM);
    copy(D.restM, src.restM);
    copy(D.restPts, src.restPts);
    copy(D.restFrames, src.restFrames);
    copy(D.selfD, src.selfD);
    copy(D.posedD, src.posedD);
    copy(D.parentSpaceM, src.parentSpaceM);
    copy(D.parentSpaceAuthored, src.parentSpaceAuthored);
    copy(D.lastPosedD, src.lastPosedD);
    copy(D.lastParentSpaceM, src.lastParentSpaceM);
    copy(D.lastParentSpaceAuthored, src.lastParentSpaceAuthored);
    copy(D.lastRotationSign, src.lastRotationSign);
    copy(D.parentDinv, src.parentDinv);
    copy(D.rotOrder, src.rotOrder);
    copy(D.restRoundTrip, src.restRoundTrip);
    copy(D.defaultRoundTrip, src.defaultRoundTrip);
    copy(D.lastRestM, src.lastRestM);
    copy(D.lastSelfD, src.lastSelfD);
    copy(D.lastParentDinv, src.lastParentDinv);
    copy(D.lastPosedAuthoredM, src.lastPosedAuthoredM);
    copy(D.lastPosedAuthored, src.lastPosedAuthored);
    copy(D.lastRotOrder, src.lastRotOrder);
    copy(D.restChanged, src.restChanged);
    copy(D.ladderChanged, src.ladderChanged);
    copy(D.restMoved, src.restMoved);
    copy(D.ladderMoved, src.ladderMoved);
    copy(D.xyzToken, src.xyzToken);
    copy(D.noScaleAvars, src.noScaleAvars);
    copy(D.rotationSign, src.rotationSign);
    copy(D.poseInterpolators, src.poseInterpolators);
    copy(D.poseWeightPaths, src.poseWeightPaths);
    copy(D.poseWeights, src.poseWeights);
    copy(D.poseWeightIndex, src.poseWeightIndex);
    copy(D.avarConstants, src.avarConstants);
    copy(D.avarBindings, src.avarBindings);
    copy.Fixed(D.avarConstantBindings, src.avarConstantBindings);
    copy(D.avarBindingBegin, src.avarBindingBegin);
    copy(D.avarConstantBindingBegin, src.avarConstantBindingBegin);
    copy.Fixed(D.patchableAvars, src.patchableAvars);
    copy(D.promotedAvars, src.promotedAvars);
    copy(D.boundInputs, src.boundInputs);
    copy(D.varyingInputs, src.varyingInputs);
    copy(D.avars, src.avars);
    copy(D.posedM, src.posedM);
    copy(D.base, src.base);
    copy(D.fin, src.fin);
    copy(D.finLast, src.finLast);
    copy(D.baseLast, src.baseLast);
    copy(D.propertyResults, src.propertyResults);
    copy(D.frameRecords, src.frameRecords);
    copy(D.frameMatrix, src.frameMatrix);
    copy(D.frameMatrixValid, src.frameMatrixValid);
    copy(D.finalMatrix, src.finalMatrix);
    copy(D.baseMatrix, src.baseMatrix);
    copy(D.needFinal, src.needFinal);
    copy(D.needBase, src.needBase);
    copy(D.solvers, src.solvers);
    copy(D.guideSolvers, src.guideSolvers);
    copy(D.solverIndex, src.solverIndex);
    copy(D.aggregates, src.aggregates);
    copy(D.constraints, src.constraints);
    // The windowed ops, their mask and the history the source last held:
    // a clone's first run reads the rings it was handed, so the rings and
    // captures travel as per-frame state.
    copy(D.windowedOps, src.windowedOps);
    copy(D.historyMask, src.historyMask);
    copy(D.windowCaptures, src.windowCaptures);
    copy(D.windowRings, src.windowRings);
    copy(D.windowRingChanged, src.windowRingChanged);
    copy(D.windowRingSerial, src.windowRingSerial);
    copy(D.windowOfOp, src.windowOfOp);
    copy(D.replacedValues, src.replacedValues);
    copy(D.repinSeeds, src.repinSeeds);
    copy(D.held, src.held);
    // Not D.patchedSkins: the buffers an edit writes again are the source's
    // alone.
    copy(D.walkSteps, src.walkSteps);
    copy(D.steps, src.steps);
    // The steps' output travels with them, so the set of the steps holding
    // any does too; the clone counts its own verification mismatches.
    copy(D.epilogue, src.epilogue);
    copy(D.excludedSteps, src.excludedSteps);
    copy(D.opGraph, src.opGraph);
    copy(D.opProgram, src.opProgram);
    _ListSized(src, dst, &copy);
    // What a compile laid down; _ResetClone sizes the rest, whose contents the
    // clone's first run makes.
    copy.Fixed(D.opAdapter.leaves, src.opAdapter.leaves);
    copy.Fixed(D.opAdapter.excludedValues, src.opAdapter.excludedValues);
    copy.Fixed(D.opAdapter.skipEffects, src.opAdapter.skipEffects);
    copy.Fixed(D.opAdapter.coveredPropertyInputs,
               src.opAdapter.coveredPropertyInputs);
    copy.Fixed(D.opAdapter.coveredTypedInputs,
               src.opAdapter.coveredTypedInputs);
    copy.Fixed(D.opAdapter.constantSource, src.opAdapter.constantSource);
    copy.Fixed(D.opAdapter.sourceVisits, src.opAdapter.sourceVisits);
    // The reset judge only: the clone's first execution resets whole.
    copy(D.opWorkspace.verifyReset, src.opWorkspace.verifyReset);
    copy(D.verifyChainVersions, src.verifyChainVersions);
    copy(D.chainContentKeys, src.chainContentKeys);
    copy(D.verifyPacketVersions, src.verifyPacketVersions);
    copy(D.packetContentKeys, src.packetContentKeys);
    // The values the copied source keys were built from, with their shared
    // index: the clone's runs compare its own leaves with them.
    copy.Each(_WatchParts(D.sourceWatch), _WatchParts(src.sourceWatch));
    copy(D.verifySourceKeys, src.verifySourceKeys);
    copy(D.composeGroups, src.composeGroups);
    // The space switches, and the per-slot index the compose step
    // asks before it takes the switched branch. Left out, the
    // frozen compose falls straight through to the namespace
    // parent -- which moves every switched control and everything
    // under it, and reads as a parity mismatch on 1509 control
    // frames of a rig that is standing in the same place.
    copy(D.spaceSwitches, src.spaceSwitches);
    copy(D.autoClavicles, src.autoClavicles);
    copy(D.autoClavicleBySlot, src.autoClavicleBySlot);
    copy(D.switchFrameContexts, src.switchFrameContexts);
    copy(D.switchFrames, src.switchFrames);
    copy(D.spaceSwitchBySlot, src.spaceSwitchBySlot);
    copy(D.commits, src.commits);
    copy(D.revisionIndex, src.revisionIndex);
    copy(D.derivedIndex, src.derivedIndex);
    copy(D.chainRevisionBegin, src.chainRevisionBegin);
    copy(D.chainRevisionEnd, src.chainRevisionEnd);
    copy(D.revisionChunkBase, src.revisionChunkBase);
    copy(D.revisionChunkCount, src.revisionChunkCount);
    copy(D.chainChunkBegin, src.chainChunkBegin);
    copy(D.chainChunkEnd, src.chainChunkEnd);
    copy(D.revisionFuseStep, src.revisionFuseStep);
    copy(D.chunkRevision, src.chunkRevision);
    copy.Fixed(D.clustering.clusters, src.clustering.clusters);
    copy.Fixed(D.clustering.clusterOf, src.clustering.clusterOf);
    copy.Fixed(D.clustering.grainUs, src.clustering.grainUs);
    copy.Fixed(D.clustering.serialCost, src.clustering.serialCost);
    copy.Fixed(D.clustering.criticalPathCost, src.clustering.criticalPathCost);
    copy.Fixed(D.clustering.opCosts, src.clustering.opCosts);
    copy.Fixed(D.clustering.inlineUs, src.clustering.inlineUs);
    copy.Fixed(D.clustering.topologicalOrder, src.clustering.topologicalOrder);
    copy.Fixed(D.clustering.lastRunTimed, src.clustering.lastRunTimed);
    // Build's settings: the clone's partition settings and the worker's
    // kernels are the live program's choices, and its bodies count into
    // their own audit counter.
    copy(D.gpuDeformStats, src.gpuDeformStats);
    copy(D.scheduleParallel, src.scheduleParallel);
    copy(D.scheduleReport, src.scheduleReport);
    copy(D.scheduleCalibrate, src.scheduleCalibrate);
    copy(D.scheduleStepTiming, src.scheduleStepTiming);
    copy(D.traceAllSteps, src.traceAllSteps);
    copy(D.calibrationFrames, src.calibrationFrames);
    copy(D.stepTimingFrames, src.stepTimingFrames);
    copy(D.groupVertexTarget, src.groupVertexTarget);
    copy(D.groupCap, src.groupCap);
    copy(D.groupGates, src.groupGates);
    copy(D.roleMode, src.roleMode);
    copy(D.exportKeep, src.exportKeep);
    copy(D.exportPinnedPaths, src.exportPinnedPaths);
    copy(D.useSimd, src.useSimd);
    copy(D.purityAudit, src.purityAudit);
    copy(D.cones, src.cones);
    copy(D.closedSteps, src.closedSteps);
    copy(D.closed, src.closed);
    copy(D.lastAvars, src.lastAvars);
    copy(D.lastOverridden, src.lastOverridden);
    copy(D.lastHaveBase, src.lastHaveBase);
    copy(D.lastTime, src.lastTime);
    copy(D.runState, src.runState);
    copy(D.programStamp, src.programStamp);
    copy(D.lastProgramStamp, src.lastProgramStamp);
    // Pending value edits travel with the stamps: a clone first run at the
    // source's lastTime -- a rewarm after a generation the live program did
    // not answer -- is the run that owes them, and time alone would not
    // dirty the steps they reached.
    copy(D.edited, src.edited);
    copy(D.anyEdited, src.anyEdited);
    copy(D.valueEditSerial, src.valueEditSerial);
    copy(D.spliceSerial, src.spliceSerial);
    copy(D.editSerial, src.editSerial);
    copy(D.lastClosedClusters, src.lastClosedClusters);
    copy(D.lastClosedSteps, src.lastClosedSteps);
    copy(D.jointSlots, src.jointSlots);
    copy.Fixed(D.jointPaths, src.jointPaths);
    copy(D.controlSlots, src.controlSlots);
    copy.Fixed(D.controlPaths, src.controlPaths);
    copy(D.solverArrays, src.solverArrays);
    copy(D.jointPublishOrder, src.jointPublishOrder);
    copy(D.controlPublishOrder, src.controlPublishOrder);
    copy(D.solverPublishOrder, src.solverPublishOrder);
    copy(D.jointPathsAscending, src.jointPathsAscending);
    copy(D.controlPathsAscending, src.controlPathsAscending);
    copy(D.solverArraysAscending, src.solverArraysAscending);
    copy(D.measureColdRuns, src.measureColdRuns);
    // The steps above carry the source's stamps; the clone clears them too.
    copy(D.stampedSteps, src.stampedSteps);
    copy(D.timedClusters, src.timedClusters);
    copy(D.jointMatrixPublished, src.jointMatrixPublished);
    copy(D.xformMatrixPublished, src.xformMatrixPublished);
    copy(D.chains, src.chains);
    // The chains' GPU ownership travels with them, so the mode does too;
    // the clone indexes its own derived steps at its first boundary.
    copy(D.gpuDeformMode, src.gpuDeformMode);
    copy(D.deltaValues, src.deltaValues);
    copy(D.deltaPresent, src.deltaPresent);
    copy(D.deltaBasePaths, src.deltaBasePaths);
    copy(D.weightObjects, src.weightObjects);
    copy(D.weightProgram, src.weightProgram);
    copy(D.weightCycleBlocked, src.weightCycleBlocked);
    copy(D.weightFields, src.weightFields);
    copy(D.volumePlacementBase, src.volumePlacementBase);
    copy(D.weightIndex, src.weightIndex);
    copy(D.volumePlacement, src.volumePlacement);
    copy(D.placedVolumes, src.placedVolumes);
    copy(D.currentPhaseWeights, src.currentPhaseWeights);
    copy(D.falloffLuts, src.falloffLuts);
    // Sized but empty: every packet is rebuilt by its step during the run
    // (reads always follow writes in program order, as live), so copying
    // the previous run's dense fields per job would be pure waste.
    // Completed signatures require their owned packet payloads.
    copy(D.weightPackets, src.weightPackets);
    copy.Fixed(D.rebuild, src.rebuild);
    copy.Fixed(D.sourceBackedPaths, src.sourceBackedPaths);
    copy.Fixed(D.named, src.named);
    copy.Fixed(D.prims, src.prims);
    copy.Fixed(D.xformPrims, src.xformPrims);
    copy(D.overridden, src.overridden);
    copy.Fixed(D.overridableInputs, src.overridableInputs);
    // The leaves, which the worker re-samples whole on every job.
    copy(D.leaves, src.leaves);
    copy.Fixed(D.leafRefs, src.leafRefs);
    copy(D.leafOfOverride, src.leafOfOverride);
    copy.Fixed(D.leafByPath, src.leafByPath);
    copy(D.routedOverrides, src.routedOverrides);
    copy(D.lastRoutedOverrides, src.lastRoutedOverrides);
    // The upstream layer as the source's last run placed it: its avar
    // slots, leaves and outputs hold those values, so a job diffs its own
    // table against `lastUpstream` (rule 8) before it runs.
    copy(D.upstreamAdmissible, src.upstreamAdmissible);
    copy(D.upstreamWeightFieldReads, src.upstreamWeightFieldReads);
    copy(D.upstreamSetsBuilt, src.upstreamSetsBuilt);
    copy(D.upstream, src.upstream);
    copy(D.lastUpstream, src.lastUpstream);
    copy(D.upstreamOn, src.upstreamOn);
    copy(D.upstreamChanged, src.upstreamChanged);
    copy(D.upstreamMovedThisRun, src.upstreamMovedThisRun);
    copy(D.leafSamples, src.leafSamples);
    // The path leaves' bookkeeping. Their values ride the chains and weight
    // objects above; a frozen job takes its revisions' and derived targets'
    // leaves from the job's vector (RigExecFrameInputs::revisionLeaves,
    // derivedLeaves) and samples none itself.
    copy(D.pathLeafRefs, src.pathLeafRefs);
    copy(D.sparePathLeaves, src.sparePathLeaves);
    copy(D.pathLeafChainResults, src.pathLeafChainResults);
    copy(D.pathLeafChainSerial, src.pathLeafChainSerial);
    copy(D.pathLeafSamples, src.pathLeafSamples);
    // The run the copied leaves' observed values and versions refer to.
    copy(D.pathLeafRun, src.pathLeafRun);
    // The prologue's Build knobs and the stamps its flags answer to; a stamp
    // that disagrees only makes the clone's next pass whole. The sparse
    // index and the override paths are rebuilt by their owners.
    copy(D.pathLeafGating, src.pathLeafGating);
    copy(D.verifyPathLeafGating, src.verifyPathLeafGating);
    copy(D.leafFlagCompiledRig, src.leafFlagCompiledRig);
    copy(D.avarConstantSerial, src.avarConstantSerial);
    copy(D.sparseSampling, src.sparseSampling);
    copy(D.verifySparseSampling, src.verifySparseSampling);
    copy.Fixed(D.resolvedRoutedPrims, src.resolvedRoutedPrims);
    copy(D.avarsDisturbed, src.avarsDisturbed);
    copy(D.folded, src.folded);
    copy(D.anyOverridden, src.anyOverridden);
    copy(D.publishWeightFields, src.publishWeightFields);
    // Retained property values and bindings. Frozen jobs sample source facts
    // and execute the same compiled graph with no attribute reads in workers.
    copy(D.propertyChains, src.propertyChains);
    copy(D.oraclePublications, src.oraclePublications);
    copy(D.oracleWeightInputs, src.oracleWeightInputs);
    copy(D.propertyRecords, src.propertyRecords);
    copy(D.propertyRecordById, src.propertyRecordById);
    copy.Fixed(D.poseDependencyPaths, src.poseDependencyPaths);
    copy(D.compiledProviderProgram, src.compiledProviderProgram);
    copy(D.providerValues.values, src.providerValues.values);
    copy(D.providerOpPending, src.providerOpPending);
    copy(D.providerAnswerPending, src.providerAnswerPending);
    copy.Each(_LeafParts(D.providerLeaves), _LeafParts(src.providerLeaves));
    copy(D.providerLeafBlocked, src.providerLeafBlocked);
    copy(D.providerLeafEditSerial, src.providerLeafEditSerial);
    // The leaf keys in opAdapter answer for these samples only together
    // with the reasons publication has not yet consumed.
    copy(D.spaceLeafIndex, src.spaceLeafIndex);
    copy(D.spaceLeafRekey, src.spaceLeafRekey);
    copy(D.spaceLeafKeys, src.spaceLeafKeys);
    copy(D.providerLeafValues, src.providerLeafValues);
    copy(D.providerLeafChains, src.providerLeafChains);
    copy(D.providerRoutedReads, src.providerRoutedReads);
    copy.Fixed(D.providerFrozenKeys, src.providerFrozenKeys);
    copy(D.providerExternalSlots, src.providerExternalSlots);
    copy(D.providerFrameInputs, src.providerFrameInputs);
    copy.Fixed(D.poseProviderInputs, src.poseProviderInputs);
    copy(D.connectedPoseProviders, src.connectedPoseProviders);
    copy(D.providerParentRawLeaves, src.providerParentRawLeaves);
    copy(D.providerPruneViolations, src.providerPruneViolations);
    copy(D.providerStepsPruned, src.providerStepsPruned);
    copy(D.providerPruneRoots, src.providerPruneRoots);
    copy(D.providerRefreshes, src.providerRefreshes);
    copy(D.providerRefreshBefore, src.providerRefreshBefore);
    copy(D.propertyVersionCount, src.propertyVersionCount);
    copy.Fixed(D.opNodeOrigins, src.opNodeOrigins);
    copy(D.headLeaves, src.headLeaves);
    copy.Fixed(D.headOverrideSlots, src.headOverrideSlots);
    copy.Fixed(D.headOverrideSlotsByName, src.headOverrideSlotsByName);
    copy(D.propertyValues, src.propertyValues);
    copy(D.propertyVersionValid, src.propertyVersionValid);
    copy(D.propertyChanged, src.propertyChanged);
    copy(D.chainValid, src.chainValid);
    copy(D.chainFinal, src.chainFinal);
    copy(D.recordValues, src.recordValues);
    copy(D.recordStoodAside, src.recordStoodAside);
    copy(D.headOverrides, src.headOverrides);
    copy(D.lastHeadOverrides, src.lastHeadOverrides);
    copy(D.headOverrideMoved, src.headOverrideMoved);
    copy(D.headLeavesSampled, src.headLeavesSampled);
    copy(D.headLeafTime, src.headLeafTime);
    copy(D.headLeafStamp, src.headLeafStamp);
    copy(D.headEverRan, src.headEverRan);
    copy(D.headStamp, src.headStamp);
    copy(D.headLeafSamples, src.headLeafSamples);
    copy(D.headOpsRun, src.headOpsRun);
    // Reader bindings resolve captured source facts and current typed outputs.
    copy(D.readerWalks, src.readerWalks);
    copy(D.crossDomainReads, src.crossDomainReads);
    copy(D.crossDomainErrors, src.crossDomainErrors);
    copy.Fixed(D.crossDomainOrdinals, src.crossDomainOrdinals);
    copy(D.readerWalkMoved, src.readerWalkMoved);
    copy(D.readerWalkChanged, src.readerWalkChanged);
    copy(D.avarHeadReads, src.avarHeadReads);
}

// What a clone holds as its source does and fills itself: sized, no more.
void
_ListSized(const RigExecBakedProgramImpl &src, RigExecBakedProgramImpl *dst,
           _ProgramCopy *list)
{
    RigExecBakedProgramImpl &D = *dst;
    _ProgramCopy &copy = *list;
    copy.Sized(D.propertyKeyHold, src.propertyKeyHold);
    copy.Sized(D.propertyPointHold, src.propertyPointHold);
    copy.Sized(D.revisionLeafHold, src.revisionLeafHold);
    copy.Sized(D.chainVersionGather, src.chainVersionGather);
    const RigExecOpAdapterState &from = src.opAdapter;
    RigExecOpAdapterState &to = D.opAdapter;
    copy.Also(
        D, src,
        [](void *clone, const void *source,
           _ProgramCopy::Clock::time_point stop) {
            const auto &from =
                static_cast<const RigExecBakedProgramImpl *>(source)->opAdapter;
            auto &to = static_cast<RigExecBakedProgramImpl *>(clone)->opAdapter;
            to.inputExact.assign(from.inputExact.size(), 1);
            return _ProgramCopy::Grow(&to.values, from.values.size(), stop,
                                      [&from](auto *value, size_t k) {
                                          value->domain = from.values[k].domain;
                                          value->slot = from.values[k].slot;
                                      });
        });
    copy.Sized(to.inputRevisions, from.inputRevisions);
    copy.Sized(to.inputKeys, from.inputKeys);
    copy.Sized(to.inputScratch, from.inputScratch);
    copy.Sized(to.sourceKeys, from.sourceKeys);
    copy.Sized(to.sourceScratch, from.sourceScratch);
}

// What a clone holds of its own once _ListClone's copies are made: no live
// pointer, no counts, no scratch, and no output of an op. Its first run
// therefore runs every op, whatever the source had run.
void
_ResetClone(const RigExecBakedProgramImpl &src, RigExecBakedProgramImpl *dst,
            bool parallel)
{
    RigExecBakedProgramImpl &D = *dst;
    D.evaluator = nullptr;
    D.stage = UsdStageRefPtr();
    D.resolvedInputs = nullptr;
    D.profiler = nullptr;
    D.recordOpTimings = false;
    D.interactiveOverrides = nullptr;
    D.jointSolverBinding = nullptr;
    D.solverGuidesEnabled = nullptr;
    for (auto &solver : D.solvers) {
        _DropScratch(&solver.ribbonPointsBinding.gather);
    }
    D.historyTick = false;
    D.epilogue.mismatches = 0;
    D.chainVersionMismatches = 0;
    D.packetVersionMismatches = 0;
    D.sourceKeyMismatches = 0;
    D.sourceKeysBuilt = 0;
    D.sourceWatchVisits = 0;
    D.purityViolations.count.store(0, std::memory_order_relaxed);
    D.timedPrologueUs = 0;
    D.timedRegionUs = 0;
    D.timedEpilogueUs = 0;
    D.timedFrames = 0;
    D.calibrationFramesSeen = 0;
    D.stepTimingFramesSeen = 0;
    D.coldPrologueUs = D.coldRegionUs = D.coldEpilogueUs = 0;
    D.coldFrames = 0;
    D.coldRunExcluded = false;
    D.measurementSuspended = false;
    D.gpuDerivedIndexed = false;
    // Per-consumer overlays borrow the live source layer only during a body.
    // A frozen clone rebases them on its own source layer when consumed.
    // Published and computed vertex groups stay shared with the source; the
    // clone lets go of the spare buffers, so the source's writers still find
    // their scratch unique and the clone allocates on its first write. The
    // same for the revisions' idle scratch, whose contents are not state.
    const auto resetChain = [](RigExecBakedProgramImpl::GeomChain &chain) {
        // A clone solves every window on the CPU, inside its own graph.
        chain.windowDeviceDerivedSteps.clear();
        for (auto &revision : chain.revisions) {
            revision.windowDevice = false;
            revision.devicePending = false;
            revision.deviceTicks.clear();
            for (auto &group : revision.groups)
                RigExecDropGroupSpare(&group);
            _DropRevisionScratch(&revision);
        }
        for (auto &group : chain.baseGroups)
            RigExecDropGroupSpare(&group);
        for (auto &derived : chain.derived) {
            _DropRevisionScratch(&derived.revision);
        }
    };
    if (parallel) {
        WorkParallelForN(D.chains.size(), [&](size_t begin, size_t end) {
            for (size_t c = begin; c < end; ++c)
                resetChain(D.chains[c]);
        });
    } else {
        std::for_each(D.chains.begin(), D.chains.end(), resetChain);
    }
    for (auto &field : D.weightFields) {
        for (auto &input : field.pointReads)
            _DropScratch(&input.binding.gather);
    }
    D.pathLeafGateMismatches = 0;
    D.sparseSamplingMismatches = 0;
    D.leafVisits = 0;
    if (!D.compiledProviderProgram)
        D.providerProgram = src.providerProgram;
    const RigExecOpAdapterState &from = src.opAdapter;
    RigExecOpAdapterState &to = D.opAdapter;
    // What a body read last is told by this number.
    for (size_t k = 0; k < from.values.size(); ++k)
        to.values[k].revision = from.values[k].revision;
    to.compiled = from.compiled;
    to.everRan = false;
    to.parallel = from.parallel;
    to.measuring = from.measuring;
    to.verifyConstantSources = from.verifyConstantSources;
    to.verifyLeafVersions = from.verifyLeafVersions;
    to.sourceWatchSerial = 0;
    D.opState.reset();
    D.ownOpStates.assign(D.poseInterpolators.size(), nullptr);
}

} // namespace

void
_CloneForLane(const RigExecBakedProgramImpl &src, RigExecBakedProgramImpl *dst)
{
    _ProgramCopy copy;
    _ListClone(src, dst, &copy);
    copy.Run(_ProgramCopy::Clock::time_point::max(), /* parallel = */ false);
    _ResetClone(src, dst, /* parallel = */ false);
    std::string error;
    TF_VERIFY(RigExecBakedMakeOpState(dst, &error), "%s", error.c_str());
}

} // namespace frozenDetail

bool
RigExecCanFreezeProgram(const RigExecRigEvaluator &evaluator,
                        std::string *error)
{
    if (evaluator.cpuReference && !RigExecOracleAvailable(error))
        return false;
    const auto fail = [&error](const std::string &why) {
        if (error) {
            *error = why;
        }
        return false;
    };
    const RigExecBakedProgram *program = evaluator.GetBakedProgram();
    if (!program) {
        return fail("no compiled program is available to freeze");
    }
    const RigExecBakedProgramImpl &B =
        rigExec::RigExecBakedProgramAccess::StepGraph(*program);
    // Property chains and weight envelopes run as declared graph operations.
    // Source discovery must match the compiled rig and every envelope
    // must name its compiled field producer.
    {
        std::vector<_ChainMoverDesc> movers;
        std::string whyNot;
        if (!_DiscoverChainMovers(evaluator, &movers, &whyNot)) {
            return fail("cannot name the property chains: " + whyNot);
        }
        if (movers.empty() == B.hasPropertyChains) {
            return fail(
                "chain discovery disagrees with the program about whether "
                "chains exist");
        }
        for (const RigExecBakedPropertyChain &chain : B.propertyChains) {
            for (const RigExecBakedPropertyChain::Revision &revision :
                 chain.revisions) {
                if (!revision.weightObject.IsEmpty() &&
                    revision.weightField < 0) {
                    return fail("diag " + revision.mover.GetString() +
                                " has no compiled weight field for its "
                                "property envelope");
                }
            }
        }
    }
    // No gate on xform slots, native sources, delta bases, or
    // geometry-domain constraints: the seeds sample per frame through the
    // program's hook, and the constraint steps are the shared bodies, so a
    // frozen run reproduces them from the transported seeds.
    // Pose constraint envelopes require compiled field bindings. Geometry
    // constraints consume the revision's per-point packet instead.
    for (const RigExecBakedProgramImpl::Constraint &constraint :
         B.constraints) {
        if (!constraint.weightObject.IsEmpty() &&
            constraint.pointsTarget.IsEmpty() && constraint.weightField < 0) {
            return fail("constraint " + constraint.path.GetString() +
                        " has no compiled weight field for its envelope");
        }
    }
    for (const RigExecBakedProgramImpl::GeomChain &chain : B.chains) {
        for (const RigExecBakedProgramImpl::GeomRevision &revision :
             chain.revisions) {
            if (revision.op == RigExecRevisionOp::External &&
                (!revision.binding.handler || !revision.leaves.decl.assembles))
                return fail("external revision " +
                            revision.moverPath.GetString() +
                            " has no compiled stage-free handler declaration");
            if (revision.weightCurrentPhase && revision.weightField < 0) {
                return fail(
                    "revision " + revision.moverPath.GetString() +
                    " has no compiled field for its current-phase weight");
            }
        }
    }

    return true;
}

struct RigExecProgramFreezer::Impl {
    /// What the copy is of. An edit moves one of these, and so does another
    /// program.
    using Source = std::array<uint64_t, 6>;

    static Source SourceOf(const RigExecRigEvaluator &evaluator,
                           const RigExecBakedProgramImpl &B)
    {
        return {B.instance,           evaluator.GetCompiledRigSignature(),
                B.programStamp,       B.valueEditSerial,
                B.avarConstantSerial, B.spliceSerial};
    }

    Source source{};
    /// RigExecBakedProgramImpl::runSerial when the copy began.
    uint64_t runSerial = 0;
    std::shared_ptr<RigExecFrozenProgram> snapshot;
    std::shared_ptr<RigExecBakedProgramImpl> program;
    std::shared_ptr<RigExecFrozenBindings> bindings;
    _ProgramCopy copy;
};

RigExecProgramFreezer::RigExecProgramFreezer() = default;
RigExecProgramFreezer::~RigExecProgramFreezer() = default;

void
RigExecProgramFreezer::Reset()
{
    _impl.reset();
}

namespace {

// What a snapshot tells of the live program's handles, which an edit moves
// and a run does not.
void
_FillBindings(const RigExecBakedProgramImpl &B, RigExecFrozenBindings *bindings)
{
    // Handle identities, captured as plain data: the
    // worker must not even ask a handle whether it is valid.
    _ForEachPatchableInput(B, [&bindings](const auto &input) {
        bindings->inputHeadPaths.push_back(input.head ? input.head.GetPath()
                                                      : SdfPath());
        bindings->inputConstants.push_back(VtValue(
            input.sourceBacked ? input.sourceFallback : input.constant));
    });
    // The samplers' own keys, empty where they read nothing: one source of
    // keys for the sampler, the worker and the snapshot.
    for (const RigExecBakedProgramImpl::ConstraintArrays &arrays :
         B.constraintArrays) {
        const bool valid = arrays.prim.IsValid();
        for (size_t k = 0; k < arrays.keys.size(); ++k) {
            bindings->arrayKeys.push_back(
                valid && arrays.Sampled(k) ? arrays.keys[k] : SdfPath());
        }
    }
    for (const RigExecBakedProgramImpl::GeomChain &chain : B.chains) {
        bindings->chainBaseQueryValid.push_back(chain.baseQuery.IsValid() ? 1
                                                                          : 0);
    }
    for (const auto &[chainIndex, derivedIndex] : B.derivedIndex) {
        const RigExecBakedProgramImpl::GeomChain::Derived &derived =
            B.chains[size_t(chainIndex)].derived[size_t(derivedIndex)];
        bindings->derivedBaseQueryValid.push_back(
            derived.baseQuery.IsValid() ? 1 : 0);
    }
    for (const RigExecBakedProgramImpl::Solver &solver : B.solvers) {
        bindings->ribbonQueryValid.push_back(
            solver.ribbonPointsQuery.IsValid() ? 1 : 0);
    }
    const auto &T = *_tokens;
    for (const auto &[chainIndex, revisionIndex] : B.revisionIndex) {
        const RigExecBakedProgramImpl::GeomRevision &revision =
            B.chains[size_t(chainIndex)].revisions[size_t(revisionIndex)];
        const UsdPrim &moverPrim = revision.moverPrim;
        bindings->moverHasEnabled.push_back(
            moverPrim && moverPrim.GetAttribute(T.inputsEnabled) ? 1 : 0);
        bindings->moverHasDefaultWeight.push_back(
            moverPrim && moverPrim.GetAttribute(T.inputsDefaultWeight) ? 1 : 0);
        bindings->moverHasMethod.push_back(
            moverPrim && moverPrim.GetAttribute(T.rigExecSkinningMethod) ? 1
                                                                         : 0);
        // The sampler's key for the mover's defaultWeight sample.
        bindings->moverDefaultWeightKeys.push_back(
            revision.moverPath.AppendProperty(T.inputsDefaultWeight));
    }
}

// The facts a snapshot keeps beside its program, read from the live one.
bool
_FillSnapshot(const RigExecRigEvaluator &evaluator,
              const RigExecBakedProgramImpl &B,
              const std::shared_ptr<RigExecBakedProgramImpl> &program,
              const std::shared_ptr<RigExecFrozenBindings> &bindings,
              RigExecFrozenProgram *snapshot, std::string *error)
{
    snapshot->program = program;
    snapshot->source = B.instance;
    snapshot->inputReplayCapture = RigExecInputReplayCaptureRequested();
    snapshot->inputReplayOwner = std::this_thread::get_id();
    // Workers clone this snapshot and index its spelled slot paths unchecked.
    if (!TF_VERIFY(program->pathTexts &&
                   program->pathTexts->size() == program->paths.size())) {
        if (error) {
            *error = "slot path texts do not match the slot table";
        }
        return false;
    }
    if (evaluator.cpuReference) {
        // Freeze is an owning-thread source boundary. Enabling the judge
        // after Evaluate must capture its independent inputs here, rather
        // than require another production generation or retain old facts.
        auto &reference = *program;
        struct SourceCaptureScope {
            RigExecBakedProgramImpl &program;
            ~SourceCaptureScope()
            {
                program.stage = UsdStageRefPtr();
                program.resolvedInputs = nullptr;
            }
        } sourceScope{reference};
        reference.stage = B.stage;
        reference.resolvedInputs = B.resolvedInputs;
        reference.oraclePublications.emplace();
        RigExecBakedBeginOracleReference(&reference, 0, B.lastTime);
    }
    if (B.jointSolverBinding)
        bindings->jointSolverBinding = *B.jointSolverBinding;
    snapshot->bindings = bindings;
    return true;
}

} // namespace

RigExecProgramFreezer::State
RigExecProgramFreezer::Step(const RigExecRigEvaluator &evaluator,
                            double milliseconds,
                            std::shared_ptr<const RigExecFrozenProgram> *frozen,
                            std::string *error)
{
    RigExecInputReplayComparisonScope replayComparison("RigExecFreezeProgram");
    using Clock = _ProgramCopy::Clock;
    const Clock::time_point stop =
        milliseconds > 0.0
            ? Clock::now() +
                  std::chrono::duration_cast<Clock::duration>(
                      std::chrono::duration<double, std::milli>(milliseconds))
            : Clock::time_point::max();
    if (!frozen) {
        if (error)
            *error = "no snapshot to freeze into";
        return State::Refused;
    }
    const RigExecBakedProgram *live = evaluator.GetBakedProgram();
    const RigExecBakedProgramImpl *B =
        live ? &rigExec::RigExecBakedProgramAccess::StepGraph(*live) : nullptr;
    const bool whole = stop == Clock::time_point::max();
    if (_impl && (!B || _impl->source != Impl::SourceOf(evaluator, *B)))
        _impl.reset();
    if (!_impl) {
        if (!RigExecCanFreezeProgram(evaluator, error))
            return State::Refused;
        _impl = std::make_unique<Impl>();
        _impl->source = Impl::SourceOf(evaluator, *B);
        _impl->runSerial = B->runSerial;
        _impl->snapshot = std::make_shared<RigExecFrozenProgram>();
        _impl->program = std::make_shared<RigExecBakedProgramImpl>();
        _ListClone(*B, _impl->program.get(), &_impl->copy);
        if (!whole)
            return State::Working;
    }
    // Neither the bindings nor the end divides, so each is a step.
    if (!_impl->copy.Done() && (!_impl->copy.Run(stop, true) || !whole))
        return State::Working;
    if (!_impl->bindings) {
        _impl->bindings = std::make_shared<RigExecFrozenBindings>();
        _FillBindings(*B, _impl->bindings.get());
        if (!whole)
            return State::Working;
    }
    // Where nothing ran in between, the slices are of one run as they are.
    if (B->runSerial != _impl->runSerial)
        _impl->copy.Finish(/* parallel = */ true);
    if (B->verifyFrozenStatic)
        TF_VERIFY(_impl->copy.Stand(),
                  "a freeze copied a member that was written since");
    _ResetClone(*B, _impl->program.get(), /* parallel = */ true);
    const bool filled =
        _FillSnapshot(evaluator, *B, _impl->program, _impl->bindings,
                      _impl->snapshot.get(), error);
    const std::unique_ptr<Impl> done = std::move(_impl);
    if (!filled)
        return State::Refused;
    *frozen = std::move(done->snapshot);
    return State::Done;
}

bool
RigExecFreezeProgram(const RigExecRigEvaluator &evaluator,
                     std::shared_ptr<const RigExecFrozenProgram> *frozen,
                     std::string *error)
{
    return RigExecProgramFreezer().Step(evaluator, 0.0, frozen, error) ==
           RigExecProgramFreezer::State::Done;
}

bool
RigExecFrozenSnapshotOwesLiveEdits(const RigExecFrozenProgram &base,
                                   const RigExecBakedProgram &live)
{
    if (!base.program)
        return true;
    const RigExecBakedProgramImpl &L =
        rigExec::RigExecBakedProgramAccess::StepGraph(live);
    const auto *patch = base.avarPatch.get();
    const uint64_t serial =
        patch ? patch->valueEditSerial : base.program->valueEditSerial;
    const uint64_t stamp =
        patch ? patch->programStamp : base.program->programStamp;
    // Another program counts its edits from nothing.
    return L.instance != base.source || L.valueEditSerial != serial ||
           L.programStamp != stamp;
}

uint64_t
RigExecFrozenAvarRegionDigest(const RigExecBakedProgram &program)
{
    return program.GetCompiledProgram().GetConstantDigest();
}

} // namespace rigExec
