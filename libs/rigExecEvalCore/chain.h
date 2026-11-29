// The revision-chain step bodies the baked program and .rigexec playback
// share: ChainInputs, InfluenceFold, RevisionStatic, RevisionChunk,
// RevisionFuse, ChainStatus and OpChainTail (an all-op chain's joins and
// status in one step), plus the paired skip switch and
// the chain helpers both front ends used to carry twice -- base-group
// publication, group resolution, point-version resolution, partition
// adoption, point-bit equality and the moved-points copy. One definition
// per body, so a
// second front end cannot drift into a different answer. Adapter binding
// stays with each front end: the core classifies roles and reads Build
// facts from its leaves, playback binds the partition and roles the file
// recorded; neither front end keeps a second decision. ClassifyRevision,
// GateDefault and GateRevision stay core-adapter Build functions and are
// never ported here; the gate predicate itself is gate.h's, not this
// header's. The weight-field overlay publication and the revisionsBuilt
// counting stay adapter-local, as host.h records. Discardable probes stay
// native.
//
// Each host borrows compiled partitions and packet views for one scheduled
// step; state publishes only through the graph-owned output slots.
#ifndef RIGEXEC_EVAL_CORE_CHAIN_H
#define RIGEXEC_EVAL_CORE_CHAIN_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "rigExecEvalCore/envelope.h"
#include "rigExecEvalCore/host.h"
#include "rigExecEvalCore/kinds.h"
#include "rigExecEvalCore/skin.h"
#include "rigExecEvalCore/step.h"
#include "rigExecMath/envelope.h"
#include "rigExecMath/pointBlocks.h"
#include "rigExecMath/pointRanges.h"
#include "rigExecMath/rangeRunner.h"

namespace rigExec {
namespace eval {

/// StepResult details for the chain steps: which binding an Invalid
/// names. Adapters map these to their own error or diagnostic text.
enum ChainStepDetail : int32_t {
    kChainDetailNone = kNoStepDetail,
    kChainDetailNoChain = 1,
    kChainDetailNoRevision = 2,
    kChainDetailPointCount = 7
};

/// A range chain's base whose point count is not the compiled rig's: the
/// error both front ends report, after the chain target's path.
inline std::string
ChainPointCountText(size_t count, size_t compiled)
{
    return "the base has " + std::to_string(count) +
           " point(s), but the compiled rig cut its vertex groups from " +
           std::to_string(compiled);
}

/// Acceptance ordinals both front ends already spell
/// (RigExecRevisionAcceptance and its playback twin).
inline constexpr int kChainAcceptanceApplies = 1;

/// A chain's base binding as ChainInputs reads it: the sampled base and
/// its availability, the held base, and the publication state the step
/// moves. Borrowed pointers into the adapter's chain; valid for the call.
template <class Point, class BaseContainer, class ResultContainer>
struct ChainInputsAccessT {
    bool sampledHave = false;
    const BaseContainer *sampled = nullptr;
    BaseContainer *last = nullptr;
    bool *haveBase = nullptr;
    bool *haveResult = nullptr;
    ResultContainer *result = nullptr;
    uint64_t *resultVersion = nullptr;
    uint64_t *baseVersion = nullptr;
    bool *scheduleDirty = nullptr;
    size_t revisionCount = 0;
    /// A range chain's Build point count; SIZE_MAX for a Legacy chain.
    size_t compiledPointCount = SIZE_MAX;
};

/// The fields one fuse reads and writes, as the adapter's revision holds
/// them. Borrowed; valid for the call.
template <class Point> struct FuseRevisionAccessT {
    bool *ran = nullptr;
    uint64_t *doneVersion = nullptr;
    std::vector<RigExecGroupState<Point>> *groups = nullptr;
    std::vector<RigExecGroupSource> *groupIds = nullptr;
    std::vector<char> *groupWritten = nullptr;
    uint32_t *rangeRefusals = nullptr;
};

/// The publication state ChainStatus reads and writes. Borrowed; valid
/// for the call.
template <class Point> struct ChainStatusAccessT {
    bool *haveResult = nullptr;
    uint64_t *resultVersion = nullptr;
    std::vector<RigExecGroupSource> *resultIds = nullptr;
};

/// Point-bit equality, one definition: same count and same bytes, the
/// rule every content version in the chain follows.
template <class Point>
inline bool
PointsBitsEqualBody(const Point *a, size_t na, const Point *b, size_t nb)
{
    return RigExecPointsBitsEqual(a, na, b, nb);
}

/// Base-group publication, one definition: the chain base as groups,
/// one immutable owner sharing the array's buffer and each base group a
/// ref into it, so publishing the base copies no point. Each group's
/// version moves exactly when its bytes differ from the ones it last
/// published, or on its first publication since a reset. While the
/// bytes stand (\p moved false and an owner already held) nothing is
/// rebuilt. \p makeOwner copies the base into a fresh shared owner;
/// \p ownerData and \p ownerCount read the copy back.
template <class Point, class Owner, class MakeOwner, class OwnerData,
          class OwnerCount>
void
PublishBaseGroupsBody(const std::vector<int> &bounds, bool moved,
                      std::vector<RigExecGroupState<Point>> &baseGroups,
                      std::shared_ptr<Owner> &baseOwner, MakeOwner &&makeOwner,
                      OwnerData &&ownerData, OwnerCount &&ownerCount)
{
    if (bounds.size() < 2) {
        return;
    }
    const size_t groups = bounds.size() - 1;
    if (!moved && baseOwner && baseGroups.size() == groups) {
        return;
    }
    baseGroups.resize(groups);
    std::shared_ptr<Owner> owner = makeOwner();
    const Point *const data = ownerData(owner);
    const size_t count = ownerCount(owner);
    for (size_t g = 0; g < groups; ++g) {
        size_t begin = 0, end = 0;
        RigExecPointRangeAt(bounds[g], bounds[g + 1], g + 1 == groups, count,
                            &begin, &end);
        RigExecPointsRef<Point> ref;
        ref.owner = owner;
        ref.data = data + begin;
        ref.count = end - begin;
        RigExecGroupState<Point> &state = baseGroups[g];
        if (!state.ran ||
            !RigExecPointsBitsEqual(ref.data, ref.count, state.published.data,
                                    state.published.count)) {
            ++state.version;
        }
        state.published = std::move(ref);
        state.ran = true;
        state.ok = true;
    }
    baseOwner = std::move(owner);
}

/// The revision index whose slot holds group \p g of point version
/// \p version, or -1 for the base: the last revision before the version
/// that writes g, unless a revision a cycle set aside (which passes the
/// base through) comes first. \p writes(revision, g) and
/// \p setAside(revision) read the adapter's compiled facts.
template <class Writes, class SetAside>
int
ChainGroupWriter(size_t revisionCount, size_t version, size_t g,
                 Writes &&writes, SetAside &&setAside)
{
    for (size_t q = std::min(version, revisionCount); q > 0; --q) {
        const size_t revision = q - 1;
        if (setAside(revision)) {
            return -1;
        }
        if (writes(revision, g)) {
            return int(revision);
        }
    }
    return -1;
}

/// Group \p g of version \p version, resolved through ChainGroupWriter:
/// the writer's published ref and content id, or the base group's.
/// \p baseRef, \p revisionRef, \p baseSource and \p revisionSource read
/// the adapter's groups; the resolution itself is shared.
template <class Point, class Writes, class SetAside, class BaseRef,
          class RevisionRef, class BaseSource, class RevisionSource>
const RigExecPointsRef<Point> &
ChainGroupAt(size_t revisionCount, size_t version, size_t g, Writes &&writes,
             SetAside &&setAside, BaseRef &&baseRef, RevisionRef &&revisionRef,
             BaseSource &&baseSource, RevisionSource &&revisionSource,
             RigExecGroupSource *source, const RigExecPointsRef<Point> &none)
{
    const int writer =
        ChainGroupWriter(revisionCount, version, g, writes, setAside);
    if (writer < 0) {
        if (source) {
            *source = baseSource(g);
        }
        return baseRef(g, none);
    }
    if (source) {
        *source = revisionSource(size_t(writer), g);
    }
    return revisionRef(size_t(writer), g, none);
}

/// Whether a revision applies this run, from what its static step and
/// fold published: a valid packet (for a skin, with a valid fold), an
/// allowing status, and an Applies acceptance. One definition for the
/// group steps and the join on both front ends.
inline bool
RevisionAppliesBody(bool packetValid, bool statusAllows, int acceptance)
{
    return packetValid && statusAllows && acceptance == kChainAcceptanceApplies;
}

/// The candidate walk a declared point binding resolves by: the first
/// candidate whose chain read a base -- the chain's published points
/// for a final read, else that version. \p chainUsable, \p finalAnswer
/// and \p versionAnswer read the adapter's chains; the walk, the
/// have-base gate and the first-answer rule are shared. Answers through
/// \p points and \p count; false answers nothing.
template <class Candidate, class ChainOf, class VersionOf, class ChainUsable,
          class FinalAnswer, class VersionAnswer>
bool
ResolvePointsBody(const std::vector<Candidate> &candidates, bool finalRead,
                  ChainOf &&chainOf, VersionOf &&versionOf,
                  ChainUsable &&chainUsable, FinalAnswer &&finalAnswer,
                  VersionAnswer &&versionAnswer, const void **points,
                  size_t *count)
{
    for (const Candidate &candidate : candidates) {
        const int64_t chain = chainOf(candidate);
        if (chain < 0 || !chainUsable(size_t(chain), finalRead)) {
            continue;
        }
        if (finalRead) {
            if (finalAnswer(size_t(chain), points, count)) {
                return true;
            }
            continue;
        }
        const int64_t version = versionOf(candidate);
        if (version < 0) {
            *points = nullptr;
            *count = 0;
            return true;
        }
        if (versionAnswer(size_t(chain), size_t(version), points, count)) {
            return true;
        }
    }
    return false;
}

/// ChainInputs: bind the chain's sampled base. A chain with no base
/// leaves every revision step to answer Held, and publishes nothing.
/// The size-change reset, the created/schedule accounting, the
/// content-version rules and the base-group publication are shared;
/// the reset and counters themselves stay in the adapter's types.
template <class Host>
StepResult
RunChainInputsStep(Host &host, const StepRef &step)
{
    static_assert(IsBoundHost<Host>::value, "chain Host is not bound");
    size_t chain = 0;
    if (!host.inputs().chainIndexForObject(step.object, &chain)) {
        return {Outcome::Invalid, kChainDetailNoChain};
    }
    auto access = host.state().chainInputs(chain);
    *access.haveBase = access.sampledHave;
    host.state().noteChainBaseDirty(chain, false);
    if (!access.sampledHave) {
        return {Outcome::Held, kNoStepDetail};
    }
    const typename Host::ChainPoints &sampled = *access.sampled;
    if (access.compiledPointCount != SIZE_MAX &&
        sampled.size() != access.compiledPointCount) {
        *access.haveBase = false;
        return {Outcome::Invalid, kChainDetailPointCount};
    }
    if (*access.haveResult && sampled.size() != access.last->size()) {
        if (!access.result->empty()) {
            ++*access.resultVersion;
        }
        *access.haveResult = false;
        access.result->clear();
        *access.scheduleDirty = true;
        for (size_t r = 0; r < access.revisionCount; ++r) {
            host.state().resetChainRevision(chain, r);
            if (host.state().revisionRangeNotAside(chain, r)) {
                host.state().setRevisionSource(chain, r, int(r));
            }
        }
        host.state().resetBaseGroups(chain);
        host.state().clearChainResultIds(chain);
    }
    host.state().countChainCreated(chain);
    if (*access.scheduleDirty && access.revisionCount > 0) {
        host.state().noteChainSchedules(chain);
    }
    *access.scheduleDirty = false;
    const bool moved =
        !host.state().chainPointsEqual(chain, sampled, *access.last);
    const bool baseDirty =
        !*access.haveResult ||
        !host.state().chainBaseValueEqual(chain, sampled, *access.last);
    host.state().noteChainBaseDirty(chain, baseDirty);
    if (moved) {
        ++*access.baseVersion;
    }
    *access.last = sampled;
    host.state().publishChainBaseGroups(chain, moved);
    return {Outcome::Applied, kNoStepDetail};
}

/// A revision's join: the apply-or-pass-through decision and the
/// publication of its groups' ids; a revision a cycle set aside passes the
/// base through. Content versions move exactly when the group ids do.
template <class Host>
StepResult
RunRevisionFuseStep(Host &host, const StepRef &step)
{
    static_assert(IsBoundHost<Host>::value, "chain Host is not bound");
    size_t chain = 0, revision = 0;
    if (!host.inputs().revisionIndexForObject(step.object, &chain, &revision)) {
        return {Outcome::Invalid, kChainDetailNoRevision};
    }
    if (!host.inputs().chainHasBase(chain)) {
        return {Outcome::Held, kNoStepDetail};
    }
    if (host.state().revisionRangeSetAside(chain, revision)) {
        host.state().passSetAsideFuse(chain, revision);
        return {Outcome::Applied, kNoStepDetail};
    }
    const bool packetValid = host.state().fusePacketValid(chain, revision);
    host.state().emitFuseDiagnostic(chain, revision, packetValid);
    auto access = host.state().fuseRevision(chain, revision);
    host.state().setRevisionExecuted(chain, revision, true);
    host.state().noteFuseExecuted(chain, revision);
    const bool applied = RevisionAppliesBody(
        packetValid, host.state().revisionStatusAllows(chain, revision),
        host.state().revisionAcceptanceValue(chain, revision));
    host.state().setFuseResultFromStatus(chain, revision);
    if (!applied && host.state().revisionStatusAllows(chain, revision)) {
        host.state().setFuseResultFailed(chain, revision);
    }
    bool moved = false;
    if (access.groupIds && access.groups &&
        access.groupIds->size() != access.groups->size()) {
        access.groupIds->assign(access.groups->size(), RigExecGroupSource());
        moved = true;
    }
    uint32_t refusals = 0;
    if (access.groupIds) {
        for (size_t g = 0; g < access.groupIds->size(); ++g) {
            if (access.groupWritten && g < access.groupWritten->size() &&
                (*access.groupWritten)[g] && access.groups &&
                g < access.groups->size() && applied &&
                !(*access.groups)[g].ok) {
                ++refusals;
            }
            const RigExecGroupSource source =
                host.state().fuseVersionSource(chain, revision + 1, g);
            if ((*access.groupIds)[g] != source) {
                (*access.groupIds)[g] = source;
                moved = true;
            }
        }
    }
    if (access.rangeRefusals) {
        *access.rangeRefusals = refusals;
    }
    if (moved && access.doneVersion) {
        ++*access.doneVersion;
    }
    host.state().saveFuseLastStatus(chain, revision);
    if (access.ran) {
        *access.ran = true;
    }
    host.state().publishFuseState(chain, revision, step.object);
    return {Outcome::Applied, kNoStepDetail};
}

/// ChainStatus: sweep the per-revision statuses and publish ChainPoints.
/// A chain cut into groups is re-gathered only when its group content
/// ids moved; ids that still stand leave the published array in place,
/// identity and all. Content version moves exactly when the bytes do.
template <class Host>
StepResult
RunChainStatusStep(Host &host, const StepRef &step)
{
    static_assert(IsBoundHost<Host>::value, "chain Host is not bound");
    using Point = typename Host::Math::Vec3f;
    size_t chain = 0;
    if (!host.inputs().chainIndexForObject(step.object, &chain)) {
        return {Outcome::Invalid, kChainDetailNoChain};
    }
    auto access = host.state().chainStatus(chain);
    if (!host.inputs().chainHasBase(chain)) {
        if (access.haveResult) {
            *access.haveResult = false;
        }
        host.state().clearChainStatusPublish(chain);
        return {Outcome::Held, kNoStepDetail};
    }
    host.state().emitChainStatusDiagnostics(chain);
    host.state().noteChainBuilt(chain);
    if (host.state().chainIsGpu(chain)) {
        host.state().noteChainGpuPending(chain);
        return {Outcome::Applied, kNoStepDetail};
    }
    const size_t last = host.state().chainRevisionCount(chain);
    if (host.state().chainHasGroups(chain) && last > 0) {
        const size_t groups = host.state().chainGroupCount(chain);
        std::vector<RigExecGroupSource> ids(groups);
        for (size_t g = 0; g < groups; ++g) {
            ids[g] = host.state().chainStatusSource(chain, last, g);
        }
        const bool same =
            access.haveResult && *access.haveResult && access.resultIds &&
            access.resultIds->size() == groups && *access.resultIds == ids;
        if (same) {
            return {Outcome::Applied, kNoStepDetail};
        }
        std::vector<Point> gathered;
        for (size_t g = 0; g < groups; ++g) {
            const RigExecPointsRef<Point> &ref =
                host.state().chainStatusGroup(chain, last, g);
            if (ref.count > 0 && ref.data) {
                gathered.insert(gathered.end(), ref.data, ref.data + ref.count);
            }
        }
        host.state().publishChainGroups(chain, gathered, ids);
        return {Outcome::Applied, kNoStepDetail};
    }
    const Point *points = nullptr;
    size_t count = 0;
    host.state().chainFinalPoints(chain, last, &points, &count);
    std::vector<Point> gathered;
    if (count > 0 && points) {
        gathered.assign(points, points + count);
    }
    host.state().publishChainFinal(chain, gathered);
    return {Outcome::Applied, kNoStepDetail};
}

/// OpChainTail: the epilogue of a chain whose every revision runs as op
/// chain members: each revision's join, in chain order, then the status
/// sweep. It is the one writer of the chain's RevisionDone, ChainDirty and
/// ChainPoints slots, as the joins and ChainStatus were.
template <class Host>
StepResult
RunOpChainTailStep(Host &host, const StepRef &step)
{
    static_assert(IsBoundHost<Host>::value, "chain Host is not bound");
    size_t chain = 0;
    if (!host.inputs().chainIndexForObject(step.object, &chain)) {
        return {Outcome::Invalid, kChainDetailNoChain};
    }
    const size_t count = host.state().chainRevisionCount(chain);
    for (size_t r = 0; r < count; ++r) {
        const StepResult joined = RunRevisionFuseStep<Host>(
            host, StepRef{uint32_t(StepKind::RevisionFuse),
                          host.inputs().revisionObject(chain, r), kNoStepPart,
                          step.slot});
        if (joined.outcome == Outcome::Invalid) {
            return joined;
        }
    }
    return RunChainStatusStep<Host>(host, step);
}

/// The paired skip switch: the same per-kind flag clears on both front
/// ends, publishing nothing fabricated.
template <class Host>
void
RunSkipGeometryStep(Host &host, const StepRef &step)
{
    static_assert(IsBoundHost<Host>::value, "chain Host is not bound");
    switch (StepKind(step.kind)) {
    case StepKind::ChainInputs: {
        size_t chain = 0;
        if (host.inputs().chainIndexForObject(step.object, &chain)) {
            host.state().skipChainInputs(chain);
        }
        return;
    }
    case StepKind::ChainStatus:
        return;
    case StepKind::OpChainTail: {
        size_t chain = 0;
        if (host.inputs().chainIndexForObject(step.object, &chain)) {
            const size_t count = host.state().chainRevisionCount(chain);
            for (size_t r = 0; r < count; ++r) {
                host.state().skipRevisionFuse(chain, r);
            }
        }
        return;
    }
    default:
        return;
    }
}

} // namespace eval
} // namespace rigExec

#endif // RIGEXEC_EVAL_CORE_CHAIN_H
