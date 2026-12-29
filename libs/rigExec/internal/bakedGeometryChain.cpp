#include "rigExecSchema/schemaNames.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecMath/blendRangeKernel.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/gpuCloth.h"
#include "rigExec/internal/bakedOpValues.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/api/sceneDispatch.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedGeometryShared.h"

#include "rigExec/internal/frameExtraction.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/types.h"
#include "rigExecRigTypes/rigTypes.h"
#include "frameExtraction.h"
#include "moverGraph.h"
#include "parallel.h"
#include "pathText.h"
#include "rigExecEvalCore/chain.h"
#include "rigExecEvalCore/envelope.h"
#include "rigExecEvalCore/gate.h"
#include "rigExecEvalCore/skin.h"

#include "rigExec/api/gfDualQuat.h"
#include "rigExecMath/skinAcceptance.h"
#include "rigExecMath/envelope.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecMath/latticeKernel.h"
#include "rigExecMath/pointRanges.h"
#include "rigExecMath/simdKernels.h"
#include "rigExecRigTypes/rigTypes.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/work/loops.h"
#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/attributeQuery.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace rigExec {

// The vertex groups of a range chain (bakedProgramImpl.h).

namespace {
// What RigExecBakedGroupAt answers for a group the chain does not have.
// Constant-initialized, so no reader meets an initialization guard.
const RigExecPointsRef<GfVec3f> kNoGroup{};

/// The chain index of the revision whose slot holds group \p g of point
/// version \p version of \p chain, or -1 for the base: the last revision
/// before the version that writes g, unless a revision a cycle set aside
/// (which passes the base through) comes first.
int
GroupWriter(const RigExecBakedProgramImpl::GeomChain &chain, size_t version,
            size_t g)
{
    for (size_t q = std::min(version, chain.revisions.size()); q > 0; --q) {
        const RigExecBakedProgramImpl::GeomRevision &revision =
            chain.revisions[q - 1];
        if (revision.rangeSetAside) {
            return -1;
        }
        if (g < revision.groupWritten.size() && revision.groupWritten[g]) {
            return int(q - 1);
        }
    }
    return -1;
}
} // namespace

const RigExecPointsRef<GfVec3f> &
RigExecBakedGroupAt(const RigExecBakedProgramImpl::GeomChain &chain,
                    size_t version, size_t g)
{
    // EvalCore's one writer resolution (rigExecEvalCore/chain.h); the
    // group refs themselves stay in this adapter's chain.
    return eval::ChainGroupAt<GfVec3f>(
        chain.revisions.size(), version, g,
        [&chain](size_t revision, size_t group) {
            return revision < chain.revisions.size() &&
                   group < chain.revisions[revision].groupWritten.size() &&
                   chain.revisions[revision].groupWritten[group] != 0;
        },
        [&chain](size_t revision) {
            return chain.revisions[revision].rangeSetAside;
        },
        [&chain](size_t group, const RigExecPointsRef<GfVec3f> &none)
            -> const RigExecPointsRef<GfVec3f> & {
            return group < chain.baseGroups.size()
                       ? chain.baseGroups[group].published
                       : none;
        },
        [&chain](size_t writer, size_t group,
                 const RigExecPointsRef<GfVec3f> &none)
            -> const RigExecPointsRef<GfVec3f> & {
            const auto &groups = chain.revisions[writer].groups;
            return group < groups.size() ? groups[group].published : none;
        },
        [&chain](size_t group) {
            RigExecGroupSource source;
            source.slot = -1 - int64_t(group);
            source.version = group < chain.baseGroups.size()
                                 ? chain.baseGroups[group].version
                                 : 0;
            return source;
        },
        [&chain](size_t writer, size_t group) {
            RigExecGroupSource source;
            source.version = group < chain.revisions[writer].groups.size()
                                 ? chain.revisions[writer].groups[group].version
                                 : 0;
            return source;
        },
        nullptr, kNoGroup);
}

RigExecGroupSource
RigExecBakedGroupSourceAt(const RigExecBakedProgramImpl &B, int chain,
                          size_t version, size_t g)
{
    RigExecGroupSource source;
    if (chain < 0 || size_t(chain) >= B.chains.size()) {
        return source;
    }
    const RigExecBakedProgramImpl::GeomChain &geom = B.chains[size_t(chain)];
    const int writer = GroupWriter(geom, version, g);
    if (writer < 0) {
        source.slot = -1 - int64_t(g);
        source.version =
            g < geom.baseGroups.size() ? geom.baseGroups[g].version : 0;
        return source;
    }
    const RigExecBakedProgramImpl::GeomRevision &revision =
        geom.revisions[size_t(writer)];
    source.slot = RigExecBakedGroupSlot(
        B, B.chainRevisionBegin[size_t(chain)] + writer, g);
    source.version =
        g < revision.groups.size() ? revision.groups[g].version : 0;
    return source;
}

void
RigExecBakedDeclareGroupRead(const RigExecBakedProgramImpl &B, int chain,
                             size_t version, size_t g,
                             std::vector<RigExecBakedSlotRange> *reads)
{
    if (chain < 0 || size_t(chain) >= B.chains.size()) {
        return;
    }
    const int writer = GroupWriter(B.chains[size_t(chain)], version, g);
    const int slot =
        writer < 0 ? -1
                   : RigExecBakedGroupSlot(
                         B, B.chainRevisionBegin[size_t(chain)] + writer, g);
    reads->push_back(
        slot < 0 ? RigExecBakedOne(RigExecBakedSlotDomain::ChainBase, chain)
                 : RigExecBakedOne(RigExecBakedSlotDomain::RevisionOut, slot));
}

bool
RigExecBakedStoreChainGroup(RigExecBakedProgramImpl &B,
                            const eval::OpHostOutput &output, uint32_t g,
                            const void *elements, size_t count,
                            std::string *error)
{
    const auto fail = [&](const std::string &why) {
        if (error)
            *error = "revision " + std::to_string(output.object) + why;
        return false;
    };
    if (output.object >= B.revisionIndex.size())
        return fail(" is not in the program");
    const auto &[chain, r] = B.revisionIndex[output.object];
    RigExecBakedProgramImpl::GeomChain &geom = B.chains[size_t(chain)];
    RigExecBakedProgramImpl::GeomRevision &revision = geom.revisions[size_t(r)];
    if (g >= revision.groups.size() || g >= revision.groupWritten.size() ||
        !revision.groupWritten[g] || g + 1 >= geom.groupBounds.size())
        return fail(" writes no group " + std::to_string(g));
    if (count != size_t(geom.groupBounds[g + 1] - geom.groupBounds[g]))
        return fail(" is given " + std::to_string(count) +
                    " points for group " + std::to_string(g));
    const auto *points = static_cast<const GfVec3f *>(elements);
    RigExecGroupState<GfVec3f> &state = revision.groups[g];
    state.ok = true;
    const RigExecPointsRef<GfVec3f> &entering =
        RigExecBakedGroupAt(geom, size_t(r), g);
    if (RigExecPointsBitsEqual(entering.data, entering.count, points, count)) {
        RigExecPublishPassedGroup(
            &state, entering,
            RigExecBakedGroupSourceAt(B, chain, size_t(r), g));
        return true;
    }
    const int k = RigExecGroupScratch(&state, count);
    std::copy(points, points + count, state.own[size_t(k)]->begin());
    RigExecPublishOwnGroup(&state, k);
    return true;
}

int
RigExecBakedGroupSlot(const RigExecBakedProgramImpl &B, int id, size_t g)
{
    if (id < 0 || size_t(id) >= B.revisionIndex.size()) {
        return -1;
    }
    const auto &[chain, r] = B.revisionIndex[size_t(id)];
    const RigExecBakedProgramImpl::GeomRevision &revision =
        B.chains[size_t(chain)].revisions[size_t(r)];
    if (g >= revision.groupWritten.size()) {
        return -1;
    }
    return revision.groupWritten[g] ? revision.chunkBase + int(g) : -1;
}

bool
RigExecBakedRolesStand(const RigExecBakedProgramImpl &B,
                       std::string *pointCountError)
{
    // Worker-safe (the frozen worker calls it on its clone): reads sampled
    // leaves and the clone's own tables, compares tokens and paths by
    // identity, builds no token or path and posts no diagnostic.
    const auto reached = [&B](const std::vector<SdfPath> &hops) {
        for (const SdfPath &hop : hops) {
            if (B.interactiveOverrides) {
                for (const RigExecValueOverride &o : *B.interactiveOverrides) {
                    const TfToken &name =
                        o.attribute.IsEmpty() ? o.computation : o.attribute;
                    if (name == hop.GetNameToken() &&
                        o.prim == hop.GetPrimPath()) {
                        return true;
                    }
                }
            }
            for (const auto &entry : B.upstream) {
                if (entry.first == hop) {
                    return true;
                }
            }
        }
        return false;
    };
    for (const RigExecBakedProgramImpl::GeomChain &chain : B.chains) {
        // Only this run's sample counts (the prologue just took it):
        // `haveBase` is the previous run's, false on a program's first run.
        if (!chain.groupBounds.empty() && chain.sampledHaveBase &&
            chain.sampledBase.size() != chain.groupPointCount) {
            if (pointCountError) {
                *pointCountError =
                    chain.target.GetString() + ": " +
                    eval::ChainPointCountText(chain.sampledBase.size(),
                                              chain.groupPointCount);
            }
            return false;
        }
        for (const RigExecBakedProgramImpl::GeomRevision &revision :
             chain.revisions) {
            const RigExecBakedPathLeaves &leaves = revision.leaves;
            for (const RigExecBakedRolePin &pin : revision.pins) {
                switch (pin.kind) {
                case RigExecBakedRolePin::Kind::LeafToken:
                    if (leaves.sampled &&
                        leaves.Value<TfToken>(pin.leaf, TfToken()) !=
                            pin.token) {
                        return false;
                    }
                    break;
                case RigExecBakedRolePin::Kind::WeightDefaultZero:
                    if (pin.weightObject < 0 ||
                        size_t(pin.weightObject) >= B.weightObjects.size() ||
                        RigExecBakedLeaf(
                            B, B.weightObjects[size_t(pin.weightObject)]
                                   .defaultWeight) != 0.0f) {
                        return false;
                    }
                    break;
                case RigExecBakedRolePin::Kind::NoLayoutOverride:
                    if (pin.leaf >= 0 &&
                        size_t(pin.leaf) < leaves.hops.size() &&
                        reached(leaves.hops[size_t(pin.leaf)])) {
                        return false;
                    }
                    break;
                }
            }
        }
    }
    return RigExecBakedSolverCountsStand(B);
}

// One frame, geometry half. A revision runs when its inputs changed and not
// otherwise, through the four steps a revision is made of.

bool
SamePoints(const VtVec3fArray &a, const VtVec3fArray &b)
{
    return eval::PointsBitsEqualBody(a.cdata(), a.size(), b.cdata(), b.size());
}

namespace {

/// The points of version \p version of \p chain (RigExecBakedPointVersion):
/// 0 is the authored base, v > 0 what revision v - 1's fuse left.
///
/// Not a buffer of its own: revision v - 1's `currentSource` names the
/// revision whose output buffer holds the value, so a pass-through version
/// names an earlier revision's buffer, or the base when it is -1.
void
PointsAt(const RigExecBakedProgramImpl::GeomChain &chain, size_t version,
         const GfVec3f **points, size_t *count)
{
    const int source =
        version == 0 ? -1 : chain.revisions[version - 1].currentSource;
    if (source < 0) {
        *points = chain.lastBase.cdata();
        *count = chain.lastBase.size();
        return;
    }
    *points = chain.revisions[size_t(source)].output.data();
    *count = chain.revisions[size_t(source)].output.size();
}

/// The chain bodies' point type (rigExecEvalCore/chain.h).
struct BakedSkinMath {
    using Vec3f = GfVec3f;
};

} // namespace

void
RigExecBakedVersionPoints(const RigExecBakedProgramImpl::GeomChain &chain,
                          size_t version, std::vector<GfVec3f> *scratch,
                          const GfVec3f **points, size_t *count)
{
    // The base, and every version of a chain without groups: one buffer.
    if (version == 0 || chain.groupBounds.size() < 2) {
        PointsAt(chain, version, points, count);
        return;
    }
    // Group g of the version is the ref its writer published. Consecutive
    // slices of one owner are one buffer, read in place; anything else is
    // gathered into the reader's own scratch.
    const size_t groups = chain.groupBounds.size() - 1;
    size_t total = 0;
    bool contiguous = true;
    const void *owner = nullptr;
    const GfVec3f *start = nullptr;
    const GfVec3f *next = nullptr;
    for (size_t g = 0; g < groups; ++g) {
        const RigExecPointsRef<GfVec3f> &ref =
            RigExecBakedGroupAt(chain, version, g);
        total += ref.count;
        if (!contiguous || ref.count == 0) {
            continue;
        }
        if (!start) {
            start = ref.data;
            owner = ref.owner.get();
        } else if (ref.owner.get() != owner || ref.data != next) {
            contiguous = false;
            continue;
        }
        next = ref.data + ref.count;
    }
    if (contiguous) {
        *points = start;
        *count = total;
        return;
    }
    scratch->resize(total);
    GfVec3f *out = scratch->data();
    for (size_t g = 0; g < groups; ++g) {
        const RigExecPointsRef<GfVec3f> &ref =
            RigExecBakedGroupAt(chain, version, g);
        if (ref.count) {
            std::memcpy(out, ref.data, ref.count * sizeof(GfVec3f));
        }
        out += ref.count;
    }
    *points = scratch->data();
    *count = total;
}

bool
RigExecBakedResolvePoints(const RigExecBakedProgramImpl &B,
                          const RigExecBakedPointsBinding &binding,
                          const GfVec3f **points, size_t *count)
{
    // EvalCore's one candidate walk (rigExecEvalCore/chain.h); the
    // version gather into the binding's own buffer stays adapter-local.
    const void *raw = nullptr;
    const bool answered = eval::ResolvePointsBody(
        binding.candidates, binding.finalRead,
        [](const RigExecBakedPointVersion &candidate) {
            return int64_t(candidate.chain);
        },
        [](const RigExecBakedPointVersion &candidate) {
            return int64_t(candidate.version);
        },
        [&B](size_t chain, bool finalRead) {
            return chain < B.chains.size() &&
                   (finalRead ? B.chains[chain].haveResult
                              : B.chains[chain].haveBase);
        },
        [&B](size_t chain, const void **out, size_t *outCount) {
            *out = B.chains[chain].result.cdata();
            *outCount = B.chains[chain].result.size();
            return true;
        },
        [&B, &binding](size_t chain, size_t version, const void **out,
                       size_t *outCount) {
            const GfVec3f *versionPoints = nullptr;
            size_t versionCount = 0;
            RigExecBakedVersionPoints(B.chains[chain], version, &binding.gather,
                                      &versionPoints, &versionCount);
            *out = versionPoints;
            *outCount = versionCount;
            return true;
        },
        &raw, count);
    *points = static_cast<const GfVec3f *>(raw);
    return answered;
}

namespace {

/// The fuse's one diagnostic, about an enabled revision whose packet is
/// invalid: the out-of-range scalar weight, or the invalid common envelope
/// of a bound weight object. A whole revision's fuse and a range-pipelined
/// revision's join emit it in the same place.
void
EmitInvalidPacketLine(const RigExecBakedProgramImpl &B,
                      const RigExecBakedProgramImpl::GeomRevision &revision,
                      bool packetValid, std::vector<std::string> *diagnostics)
{
    if (revision.parameters.enabled && !packetValid &&
        revision.weightObject < 0) {
        // Read by RevisionStatic, which always runs: a step body that
        // went to the stage for a value would be a step outside its own
        // declarations, and the cone could not tell when it moved.
        const float scalar = revision.defaultWeight;
        if (!std::isfinite(scalar) || scalar < 0.0f || scalar > 1.0f) {
            diagnostics->push_back(
                "MoverFailed " + revision.moverPathText +
                ": inputs:defaultWeight must be finite and in "
                "[0, 1]; revision passed through");
        }
    } else if (revision.parameters.enabled && !packetValid &&
               revision.weightObject >= 0 &&
               !(revision.weightCurrentPhase
                     ? revision.currentPhasePacket
                     : B.weightPackets[size_t(revision.weightObject)])
                    .valid) {
        // The other half of the same sentence, and the reason the arms
        // are exclusive: with a weight object bound, the assembler never
        // reads inputs:defaultWeight, so a rig whose scalar is out of
        // range and whose object is fine must stay silent.
        diagnostics->push_back(
            "MoverFailed " + revision.moverPathText +
            ": rigExec:weightObject produced an invalid common "
            "envelope; revision passed through");
    }
}

/// Group \p g of the chain base as a content id (pointBlocks.h).
RigExecGroupSource
BaseGroupSource(const RigExecBakedProgramImpl::GeomChain &chain, size_t g)
{
    RigExecGroupSource source;
    source.slot = -1 - int64_t(g);
    source.version =
        g < chain.baseGroups.size() ? chain.baseGroups[g].version : 0;
    return source;
}

/// Makes \p revision's `groupIds[g]` \p source and returns whether it moved.
bool
NoteGroupId(RigExecBakedProgramImpl::GeomRevision *revision, size_t g,
            const RigExecGroupSource &source)
{
    if (revision->groupIds[g] == source) {
        return false;
    }
    revision->groupIds[g] = source;
    return true;
}

/// Sizes \p revision's `groupIds` to its groups (Build sizes them; a size
/// change is a publication that moved).
bool
SizeGroupIds(RigExecBakedProgramImpl::GeomRevision *revision)
{
    if (revision->groupIds.size() == revision->groups.size()) {
        return false;
    }
    revision->groupIds.assign(revision->groups.size(), RigExecGroupSource());
    return true;
}

/// The version a join or Whole fuse of a revision a cycle set aside
/// publishes: the base groups passed through, by their content ids;
/// `doneVersion` moves only when those ids do.
void
PassBaseGroups(const RigExecBakedProgramImpl::GeomChain &chain,
               RigExecBakedProgramImpl::GeomRevision *revision)
{
    revision->ran = false;
    revision->executed = false;
    revision->resultStatus = RigExecBakedGeometryTokens->operationCycle;
    bool moved = SizeGroupIds(revision);
    for (size_t g = 0; g < revision->groupIds.size(); ++g) {
        moved = NoteGroupId(revision, g, BaseGroupSource(chain, g)) || moved;
    }
    if (moved) {
        ++revision->doneVersion;
    }
}

} // namespace

namespace {
void
ResetGeometryRevision(RigExecBakedProgramImpl::GeomRevision *revision)
{
    revision->created = true;
    revision->ran = false;
    revision->output.clear();
    revision->currentSource = -1;
    revision->lastParameters = RigExecMoverParameters();
    revision->lastAuxPoints = VtVec3fArray();
    revision->lastStatus = RigExecMoverStatus();
    // No published group survives: each group and the join publish a new
    // version, above the one they last published (versions never go down).
    for (auto &group : revision->groups) {
        RigExecResetGroup(&group);
        group.ok = false;
    }
    std::fill(revision->groupIds.begin(), revision->groupIds.end(),
              RigExecGroupSource());
}
/// ChainInputs, a chain cut into groups: `lastBase` as groups. One immutable
/// owner shares the array's buffer and each base group is a ref into it, so
/// publishing the base copies no point. Each group's version moves exactly
/// when its bytes differ from the ones it last published, or on its first
/// publication since a reset. While the bytes stand (\p moved false) the
/// held refs already hold them and nothing is rebuilt.
void
PublishBaseGroups(RigExecBakedProgramImpl::GeomChain *chain, bool moved)
{
    // EvalCore's one publication body (rigExecEvalCore/chain.h); the
    // owner copy and its reads stay in this adapter's types.
    eval::PublishBaseGroupsBody<GfVec3f>(
        chain->groupBounds, moved, chain->baseGroups, chain->baseOwner,
        [chain] {
            return std::make_shared<const VtVec3fArray>(chain->lastBase);
        },
        [](const std::shared_ptr<const VtVec3fArray> &owner) {
            return owner->cdata();
        },
        [](const std::shared_ptr<const VtVec3fArray> &owner) {
            return owner->size();
        });
}

/// Group \p g of the base as a set-aside writer passes it through: \p state
/// shares the base group's ref, its id the base group's.
void
PassSetAsideBaseGroup(const RigExecBakedProgramImpl::GeomChain &chain, size_t g,
                      RigExecGroupState<GfVec3f> *state)
{
    if (g >= chain.baseGroups.size()) {
        return;
    }
    const RigExecGroupState<GfVec3f> &base = chain.baseGroups[g];
    RigExecGroupSource from;
    from.slot = -1 - int64_t(g);
    from.version = base.version;
    RigExecPublishPassedGroup(state, base.published, from);
}

/// What a set-aside join or Whole fuse publishes without running (owner
/// thread, before the region): every group it writes passes the base group
/// through, and its ids are the base groups'. RevisionDone's version moves
/// only when those ids differ from the ones it last published.
void
PassSetAsideBaseGroups(const RigExecBakedProgramImpl::GeomChain &chain,
                       RigExecBakedProgramImpl::GeomRevision *revision)
{
    const size_t groups = chain.groupBounds.size() - 1;
    bool moved = revision->groupIds.size() != groups;
    revision->groupIds.resize(groups);
    for (size_t g = 0; g < groups; ++g) {
        if (g < revision->groupWritten.size() && revision->groupWritten[g] &&
            g < revision->groups.size()) {
            PassSetAsideBaseGroup(chain, g, &revision->groups[g]);
        }
        RigExecGroupSource id;
        id.slot = -1 - int64_t(g);
        id.version =
            g < chain.baseGroups.size() ? chain.baseGroups[g].version : 0;
        if (revision->groupIds[g] != id) {
            revision->groupIds[g] = id;
            moved = true;
        }
    }
    if (moved) {
        ++revision->doneVersion;
    }
}
} // namespace
// EvalCore chain host (rigExecEvalCore/chain.h) over the baked
// program's Gf storage: the chain bodies own the decisions, this
// adapter binds its chains, revisions and counters.
struct BakedChainInputs {
    RigExecBakedProgramImpl *B = nullptr;
    bool chainIndexForObject(int32_t object, size_t *chain) const
    {
        if (object < 0 || size_t(object) >= B->chains.size()) {
            return false;
        }
        *chain = size_t(object);
        return true;
    }
    bool revisionIndexForObject(int32_t object, size_t *chain,
                                size_t *revision) const
    {
        if (object < 0 || size_t(object) >= B->revisionIndex.size()) {
            return false;
        }
        const auto &index = B->revisionIndex[size_t(object)];
        *chain = size_t(index.first);
        *revision = size_t(index.second);
        return *chain < B->chains.size() &&
               *revision < B->chains[*chain].revisions.size();
    }
    int32_t revisionObject(size_t chain, size_t revision) const
    {
        return B->chainRevisionBegin[chain] + int32_t(revision);
    }
    bool chainHasBase(size_t chain) const
    {
        return B->chains[chain].haveBase;
    }
};

struct BakedChainState {
    RigExecBakedProgramImpl *B = nullptr;
    RigExecBakedStep *step = nullptr;
    std::vector<GfVec3f> versionScratch;
    using Chain = RigExecBakedProgramImpl::GeomChain;
    using Revision = RigExecBakedProgramImpl::GeomRevision;
    Chain &chainAt(size_t chain)
    {
        return B->chains[chain];
    }
    Revision &revisionAt(size_t chain, size_t revision)
    {
        return B->chains[chain].revisions[revision];
    }
    eval::ChainInputsAccessT<GfVec3f, VtVec3fArray, VtVec3fArray>
    chainInputs(size_t chain)
    {
        Chain &c = chainAt(chain);
        eval::ChainInputsAccessT<GfVec3f, VtVec3fArray, VtVec3fArray> access;
        access.sampledHave = c.sampledHaveBase;
        access.sampled = &c.sampledBase;
        access.last = &c.lastBase;
        access.haveBase = &c.haveBase;
        access.haveResult = &c.haveResult;
        access.result = &c.result;
        access.resultVersion = &c.resultVersion;
        access.baseVersion = &c.baseVersion;
        access.scheduleDirty = &c.scheduleDirty;
        if (!c.groupBounds.empty()) {
            access.compiledPointCount = c.groupPointCount;
        }
        access.revisionCount = c.revisions.size();
        return access;
    }
    void resetChainRevision(size_t chain, size_t revision)
    {
        ResetGeometryRevision(&revisionAt(chain, revision));
    }
    bool revisionRangeNotAside(size_t chain, size_t revision)
    {
        const Revision &rev = revisionAt(chain, revision);
        return !rev.rangeSetAside;
    }
    void setRevisionSource(size_t chain, size_t revision, int source)
    {
        revisionAt(chain, revision).currentSource = source;
    }
    void resetBaseGroups(size_t chain)
    {
        Chain &c = chainAt(chain);
        for (auto &group : c.baseGroups) {
            RigExecResetGroup(&group);
        }
        c.baseOwner.reset();
    }
    void clearChainResultIds(size_t chain)
    {
        chainAt(chain).resultIds.clear();
        chainAt(chain).spareIds.clear();
    }
    void countChainCreated(size_t chain)
    {
        for (auto &revision : chainAt(chain).revisions) {
            if (revision.created) {
                ++step->counters.revisionsCreated;
                revision.created = false;
            }
        }
    }
    void noteChainSchedules(size_t)
    {
        ++step->counters.schedulesBuilt;
    }
    void noteChainBaseDirty(size_t chain, bool dirty)
    {
        chainAt(chain).baseDirty = dirty;
    }
    void publishChainBaseGroups(size_t chain, bool moved)
    {
        PublishBaseGroups(&chainAt(chain), moved);
    }
    bool chainPointsEqual(size_t, const VtVec3fArray &a, const VtVec3fArray &b)
    {
        return SamePoints(a, b);
    }
    bool chainBaseValueEqual(size_t, const VtVec3fArray &a,
                             const VtVec3fArray &b)
    {
        return RigExecBakedHeadValueSame(VtValue(a), VtValue(b));
    }
    eval::FuseRevisionAccessT<GfVec3f> fuseRevision(size_t chain,
                                                    size_t revision)
    {
        Revision &rev = revisionAt(chain, revision);
        eval::FuseRevisionAccessT<GfVec3f> access;
        access.ran = &rev.ran;
        access.doneVersion = &rev.doneVersion;
        access.groups = &rev.groups;
        access.groupIds = &rev.groupIds;
        access.groupWritten = &rev.groupWritten;
        access.rangeRefusals = &rev.rangeRefusals;
        return access;
    }
    bool revisionRangeSetAside(size_t chain, size_t revision)
    {
        return revisionAt(chain, revision).rangeSetAside;
    }
    void passSetAsideFuse(size_t chain, size_t revision)
    {
        PassBaseGroups(chainAt(chain), &revisionAt(chain, revision));
    }
    bool fusePacketValid(size_t chain, size_t revision)
    {
        Revision &rev = revisionAt(chain, revision);
        return rev.parameters.valid &&
               (rev.op != RigExecRevisionOp::Skin || rev.influencesValid);
    }
    void emitFuseDiagnostic(size_t chain, size_t revision, bool packetValid)
    {
        EmitInvalidPacketLine(*B, revisionAt(chain, revision), packetValid,
                              &step->diagnostics);
    }
    bool revisionStatusAllows(size_t chain, size_t revision)
    {
        return revisionAt(chain, revision).status.AllowsApply();
    }
    eval::RevisionAcceptance revisionAcceptance(size_t chain, size_t revision)
    {
        return revisionAt(chain, revision).acceptance;
    }
    void setRevisionExecuted(size_t chain, size_t revision, bool value)
    {
        revisionAt(chain, revision).executed = value;
    }
    void noteFuseExecuted(size_t, size_t)
    {
        ++step->counters.revisionsExecuted;
    }
    void setFuseResultFromStatus(size_t chain, size_t revision)
    {
        Revision &rev = revisionAt(chain, revision);
        rev.resultStatus = rev.status.state;
    }
    void setFuseResultFailed(size_t chain, size_t revision)
    {
        revisionAt(chain, revision).resultStatus =
            RigExecBakedGeometryTokens->moverFailed;
    }
    void saveFuseLastStatus(size_t chain, size_t revision)
    {
        Revision &rev = revisionAt(chain, revision);
        rev.lastStatus = rev.status;
    }
    void publishFuseState(size_t, size_t, int32_t)
    {
    }
    RigExecGroupSource fuseVersionSource(size_t chain, size_t version, size_t g)
    {
        return RigExecBakedGroupSourceAt(*B, int(chain), version, g);
    }
    eval::ChainStatusAccessT<GfVec3f> chainStatus(size_t chain)
    {
        Chain &c = chainAt(chain);
        eval::ChainStatusAccessT<GfVec3f> access;
        access.haveResult = &c.haveResult;
        access.resultVersion = &c.resultVersion;
        access.resultIds = &c.resultIds;
        return access;
    }
    void clearChainStatusPublish(size_t)
    {
    }
    void emitChainStatusDiagnostics(size_t chain)
    {
        for (const Revision &rev : chainAt(chain).revisions) {
            if (rev.resultStatus == "moverFailed") {
                step->diagnostics.push_back(
                    "MoverFailed " + rev.moverPathText +
                    ": execution rejected its inputs; revision passed "
                    "through");
            }
        }
    }
    void noteChainBuilt(size_t)
    {
        step->counters.chainsBuilt = 1;
    }
    bool chainIsGpu(size_t chain)
    {
        return chainAt(chain).gpu && !B->gpuBoundary;
    }
    void noteChainGpuPending(size_t chain)
    {
        chainAt(chain).gpuPending = true;
    }
    bool chainHasGroups(size_t chain)
    {
        return chainAt(chain).groupBounds.size() >= 2;
    }
    size_t chainRevisionCount(size_t chain)
    {
        return chainAt(chain).revisions.size();
    }
    size_t chainGroupCount(size_t chain)
    {
        Chain &c = chainAt(chain);
        return c.groupBounds.size() >= 1 ? c.groupBounds.size() - 1 : 0;
    }
    RigExecGroupSource chainStatusSource(size_t chain, size_t version, size_t g)
    {
        return RigExecBakedGroupSourceAt(*B, int(chain), version, g);
    }
    const RigExecPointsRef<GfVec3f> &chainStatusGroup(size_t chain,
                                                      size_t version, size_t g)
    {
        return RigExecBakedGroupAt(chainAt(chain), version, g);
    }
    void publishChainGroups(size_t chain, const std::vector<GfVec3f> &gathered,
                            const std::vector<RigExecGroupSource> &ids)
    {
        Chain &c = chainAt(chain);
        c.spare.clear();
        c.spare.resize(gathered.size(), [&gathered](GfVec3f *out, GfVec3f *) {
            std::copy(gathered.begin(), gathered.end(), out);
        });
        if (!SamePoints(c.spare, c.result)) {
            ++c.resultVersion;
        }
        c.result.swap(c.spare);
        c.spareIds.swap(c.resultIds);
        c.resultIds = ids;
        c.haveResult = true;
    }
    void chainFinalPoints(size_t chain, size_t version, const GfVec3f **points,
                          size_t *count)
    {
        PointsAt(chainAt(chain), version, points, count);
    }
    void publishChainFinal(size_t chain, const std::vector<GfVec3f> &gathered)
    {
        Chain &c = chainAt(chain);
        if (!eval::PointsBitsEqualBody(gathered.data(), gathered.size(),
                                       c.result.cdata(), c.result.size())) {
            ++c.resultVersion;
        }
        c.spare.clear();
        c.spare.resize(gathered.size(), [&gathered](GfVec3f *out, GfVec3f *) {
            std::copy(gathered.begin(), gathered.end(), out);
        });
        c.result.swap(c.spare);
        c.haveResult = true;
    }
    void skipChainInputs(size_t chain)
    {
        chainAt(chain).baseDirty = false;
    }
    void skipRevisionFuse(size_t chain, size_t revision)
    {
        revisionAt(chain, revision).executed = false;
    }
};

struct BakedChainHost {
    using Math = BakedSkinMath;
    using Inputs = BakedChainInputs;
    using State = BakedChainState;
    using ChainPoints = VtVec3fArray;
    BakedChainHost(Inputs inputs, State state) : _inputs(inputs), _state(state)
    {
    }
    const Inputs &inputs() const
    {
        return _inputs;
    }
    State &state()
    {
        return _state;
    }
    const RigExecRangeRunner *ranges() const
    {
        return RigExecGeometryRanges();
    }
    Inputs _inputs;
    State _state;
};

void
RigExecBakedRunOpChainPrologue(RigExecBakedProgramImpl *program,
                               RigExecBakedStep *step, bool skip)
{
    // EvalCore's one chain-inputs body (rigExecEvalCore/chain.h) over this
    // adapter's host, for each base the step writes.
    RigExecBakedProgramImpl &B = *program;
    if (std::none_of(step->writes.begin(), step->writes.end(),
                     [](const RigExecBakedSlotRange &write) {
                         return write.domain ==
                                RigExecBakedSlotDomain::ChainBase;
                     }))
        return;
    BakedChainHost host(BakedChainInputs{&B}, BakedChainState{&B, step});
    for (const RigExecBakedSlotRange &write : step->writes) {
        if (write.domain != RigExecBakedSlotDomain::ChainBase)
            continue;
        for (uint32_t c = write.begin; c < write.end; ++c) {
            if (skip) {
                if (c < B.chains.size())
                    host.state().skipChainInputs(c);
                continue;
            }
            eval::RunChainInputsStep(
                host,
                eval::StepRef{uint32_t(step->kind), int32_t(c), -1, size_t(c)});
        }
    }
}
void
RigExecBakedPrepareDerivedBase(
    RigExecBakedProgramImpl::GeomChain::Derived *derived,
    RigExecBakedStep *step)
{
    if (derived->matrixTarget) {
        derived->haveBase = true;
        derived->baseDirty = true;
        derived->revision.created = false;
        return;
    }
    derived->haveBase = derived->sampledHaveBase;
    if (!derived->haveBase) {
        derived->baseDirty = false;
        return;
    }
    if (derived->haveResult &&
        derived->sampledBase.size() != derived->lastBase.size()) {
        derived->haveResult = false;
        derived->result = VtVec3fArray();
        ResetGeometryRevision(&derived->revision);
    }
    if (derived->revision.created) {
        ++step->counters.revisionsCreated;
        ++step->counters.schedulesBuilt;
        derived->revision.created = false;
    }
    derived->baseDirty =
        !derived->haveResult ||
        !RigExecBakedHeadValueSame(VtValue(derived->sampledBase),
                                   VtValue(derived->lastBase));
    derived->lastBase = derived->sampledBase;
}
void
RigExecBakedShareLatticeBinds(RigExecBakedProgramImpl *program)
{
    RigExecLatticeBindSharing<GfVec3f> binds;
    for (auto &chain : program->chains) {
        for (auto &revision : chain.revisions) {
            binds.Offer(&revision.surfaceCache);
        }
        for (auto &derived : chain.derived) {
            binds.Offer(&derived.revision.surfaceCache);
        }
    }
}
void
RigExecBakedRunGeometryPrologue(RigExecBakedProgramImpl *program,
                                UsdTimeCode time, RigExecRigPose *, bool all)
{
    auto &B = *program;
    // Source capture only. No head output, topology adoption, node reset or
    // generation accounting is consumed before the declared graph operations.
    for (auto &object : B.weightObjects) {
        RigExecPollStageReading();
        RigExecBakedSamplePathLeaves(&B, &object.pointLeaves, time, all);
        RigExecBakedSamplePathLeaves(&B, &object.fieldLeaves, time, all);
    }
    for (auto &chain : B.chains) {
        RigExecPollStageReading();
        chain.sampledBase = VtVec3fArray();
        const auto upstream = B.upstream.find(chain.target);
        if (upstream != B.upstream.end() &&
            upstream->second.IsHolding<VtVec3fArray>()) {
            chain.sampledBase = upstream->second.UncheckedGet<VtVec3fArray>();
            chain.sampledHaveBase = true;
        } else {
            chain.sampledHaveBase =
                chain.baseQuery.IsValid() &&
                chain.baseQuery.Get(&chain.sampledBase, time);
        }
        for (auto &revision : chain.revisions) {
            RigExecBakedSamplePathLeaves(&B, &revision.leaves, time, all);
        }
        for (auto &derived : chain.derived) {
            derived.sampledBase = VtVec3fArray();
            derived.sampledHaveBase =
                derived.matrixTarget ||
                (derived.baseQuery.IsValid() &&
                 derived.baseQuery.Get(&derived.sampledBase, time));
            RigExecBakedSamplePathLeaves(&B, &derived.revision.leaves, time,
                                         all);
        }
    }
}
void
RigExecBakedSkipOpChainTail(RigExecBakedProgramImpl *program,
                            RigExecBakedStep *step)
{
    RigExecBakedProgramImpl &B = *program;
    if (step->kind != RigExecBakedStepKind::OpChainTail || step->object < 0 ||
        size_t(step->object) >= B.chains.size())
        return;
    BakedChainHost host(BakedChainInputs{&B}, BakedChainState{&B, step});
    const size_t chain = size_t(step->object);
    for (size_t r = 0; r < B.chains[chain].revisions.size(); ++r)
        host.state().skipRevisionFuse(chain, r);
}

void
RigExecBakedRunOpChainTail(RigExecBakedProgramImpl *program,
                           RigExecBakedStep *step)
{
    RigExecBakedProgramImpl &B = *program;
    RigExecBakedRunOpChainPrologue(&B, step, false);
    BakedChainHost host(BakedChainInputs{&B}, BakedChainState{&B, step});
    eval::RunOpChainTailStep(host,
                             eval::StepRef{uint32_t(step->kind), step->object,
                                           step->part, size_t(step->object)});
}

void
RigExecBakedPublishGeometry(RigExecBakedProgramImpl *program,
                            RigExecRigPose *pose)
{
    RigExecBakedProgramImpl &B = *program;
    RigExecBakedEnsureEpilogueIndex(&B);
    // Chain by chain, in chain order, and inside a chain exactly where the
    // straight line put each line: every revision's assemble diagnostics
    // first, then the status sweep's, then each derived target's. Program
    // order is that order.
    RigExecBakedAppendStepLines(&B, RigExecBakedStepLines::Geometry,
                                &pose->diagnostics);
    // The chains' points, weight fields and derived targets, in the same
    // program order: the maps are keyed, so the order shows only where two
    // steps name one key, and the later step's value stands as it did.
    for (const uint32_t index : B.epilogue.geometrySteps) {
        const RigExecBakedStep &step = B.steps[index];
        if (step.kind == RigExecBakedStepKind::OpChainHead &&
            RigExecBakedRevisionOfOpStep(B, step) >= 0) {
            // An op chain's head publishes every member's weight field.
            const RigExecBakedOpProgram &op = *B.opProgram;
            const RigExecChainDesc &desc =
                op.layout.chainDescs[size_t(step.object)];
            for (size_t m = 0; m < desc.members.size(); ++m) {
                const int id = op.nodeRevision[desc.members[m]];
                if (id < 0)
                    continue;
                const auto &[chainIndex, revisionIndex] =
                    B.revisionIndex[size_t(id)];
                const RigExecBakedProgramImpl::GeomChain &chain =
                    B.chains[size_t(chainIndex)];
                const RigExecBakedProgramImpl::GeomRevision &revision =
                    chain.revisions[size_t(revisionIndex)];
                // `haveBase` for the same reason the two arms below test it: a
                // chain whose points stopped reading at this time drives nothing,
                // and the assemble that would have refreshed the field returned
                // before it ever looked at the packet. Its last answer is then last
                // FRAME's, and publishing that is the one shape of staleness a
                // value comparison cannot catch.
                if (B.publishWeightFields && chain.haveBase &&
                    revision.weightFieldPublished) {
                    RigExecResolvedWeightField &field =
                        pose->weightFields
                            [B.weightObjects[size_t(revision.weightObject)]
                                 .path];
                    field.target = revision.weightFieldTarget;
                    // Shared, never copied: RevisionStatic replaces the array
                    // rather than writing into it.
                    field.weights = revision.publishedWeightValues;
                }
            }
        } else if (step.kind == RigExecBakedStepKind::OpChainTail) {
            RigExecBakedProgramImpl::GeomChain &chain =
                B.chains[size_t(step.object)];
            if (chain.haveBase) {
                pose->movedProperties[chain.target] =
                    RigExecBakedChainPublication(chain);
            }
        } else if (const int d = RigExecBakedDerivedOf(B, step); d >= 0) {
            const auto &[chainIndex, derivedIndex] = B.derivedIndex[size_t(d)];
            const RigExecBakedProgramImpl::GeomChain &chain =
                B.chains[size_t(chainIndex)];
            const RigExecBakedProgramImpl::GeomChain::Derived &derived =
                chain.derived[size_t(derivedIndex)];
            if (chain.haveBase && derived.haveBase) {
                if (!derived.matrixTarget) {
                    pose->movedProperties[derived.target] =
                        VtValue(derived.result);
                } else if (derived.haveMatrix) {
                    pose->movedProperties[derived.target] =
                        VtValue(RigExecToGf(derived.matrix));
                }
            }
        }
    }
}

VtValue
RigExecBakedChainPublication(const RigExecBakedProgramImpl::GeomChain &chain)
{
    if (chain.gpu && chain.gpuPublication) {
        return VtValue(*chain.gpuPublication);
    }
    return VtValue(chain.result);
}

RigExecSurfaceProjectorFrames
RigExecBakedProjectorFrames(
    const RigExecBakedProgramImpl &B,
    const RigExecBakedProgramImpl::GeomRevision &revision)
{
    // Asset frames: each provider's rest times its base and final
    // computeMatrix, the tables every geometry revision reads.
    RigExecSurfaceProjectorFrames frames;
    const SdfPath providers[3] = {revision.binding.transform,
                                  revision.binding.transformSpace,
                                  revision.binding.carrySpace};
    const int slots[3] = {revision.transformSlot, revision.transformSpaceSlot,
                          revision.carrySpaceSlot};
    for (int k = 0; k < 3; ++k) {
        if (providers[k].IsEmpty())
            continue;
        frames.named[k] = true;
        const int slot = slots[k];
        if (slot < 0 || !B.restFrames[size_t(slot)].IsValid())
            continue;
        const auto &rest = B.restFrames[size_t(slot)].points;
        frames.base[k] =
            RigExecToGf(RigExecWorldFromRest(rest, B.baseMatrix[size_t(slot)]));
        frames.final[k] = RigExecToGf(
            RigExecWorldFromRest(rest, B.finalMatrix[size_t(slot)]));
        frames.resolved[k] = true;
    }
    return frames;
}

namespace {

void
ResetChainValue(RigExecBakedProgramImpl &B, uint32_t slot, bool base)
{
    if (slot >= B.chains.size())
        return;
    auto &chain = B.chains[slot];
    // An excluded writer never runs, so clearing is the only way the
    // points move: the content version moves with them.
    if (base) {
        chain.haveBase = false;
        if (!chain.lastBase.empty())
            ++chain.baseVersion;
        chain.lastBase.clear();
        // The base groups go with it; their versions never go down.
        for (auto &group : chain.baseGroups) {
            RigExecResetGroup(&group);
            group.published = RigExecPointsRef<GfVec3f>();
        }
        chain.baseOwner.reset();
    } else {
        chain.haveResult = false;
        if (!chain.result.empty())
            ++chain.resultVersion;
        chain.result.clear();
        chain.resultIds.clear();
    }
}

RigExecBakedGeomRevision *
SetAsideRevision(RigExecBakedProgramImpl &B, uint32_t slot)
{
    if (slot >= B.revisionIndex.size())
        return nullptr;
    const auto [chain, part] = B.revisionIndex[slot];
    return &B.chains[size_t(chain)].revisions[size_t(part)];
}

/// Appends the chain target, mover path and index that name revision
/// \p r of \p B.
void
AppendRevisionIdentity(const RigExecBakedProgramImpl &B, size_t r,
                       RigExecPathText &text, std::string *out)
{
    const auto &index = B.revisionIndex[r];
    const auto &chain = B.chains[size_t(index.first)];
    const auto &revision = chain.revisions[size_t(index.second)];
    *out += text(chain.target) + ":" + text(revision.moverPath) + ":" +
            std::to_string(index.second);
}

} // namespace

void
RigExecBakedResetChainBase(RigExecBakedProgramImpl &B, uint32_t slot)
{
    ResetChainValue(B, slot, true);
}

void
RigExecBakedResetChainPoints(RigExecBakedProgramImpl &B, uint32_t slot)
{
    ResetChainValue(B, slot, false);
}

void
RigExecBakedResetDerivedOut(RigExecBakedProgramImpl &B, uint32_t slot)
{
    if (slot >= B.derivedIndex.size())
        return;
    const auto [chain, part] = B.derivedIndex[slot];
    auto &derived = B.chains[size_t(chain)].derived[size_t(part)];
    derived.haveResult = false;
    derived.haveMatrix = false;
    if (!derived.result.empty())
        ++derived.resultVersion;
    derived.result.clear();
    derived.revision.output.clear();
    derived.revision.ran = false;
}

void
RigExecBakedResetRevisionOut(RigExecBakedProgramImpl &B, uint32_t slot)
{
    for (size_t revisionIndex = 0; revisionIndex < B.revisionIndex.size();
         ++revisionIndex) {
        const int first = B.revisionChunkBase[revisionIndex];
        const int count = B.revisionChunkCount[revisionIndex];
        if (slot < uint32_t(first) || slot >= uint32_t(first + count))
            continue;
        const auto [chain, part] = B.revisionIndex[revisionIndex];
        const auto &owner = B.chains[size_t(chain)];
        auto &revision = B.chains[size_t(chain)].revisions[size_t(part)];
        const size_t at = size_t(slot - uint32_t(first));
        if (at < revision.groups.size()) {
            revision.groups[at].ok = false;
            PassSetAsideBaseGroup(owner, at, &revision.groups[at]);
        }
        if (at < revision.chunks.size())
            revision.chunks[at].ok = false;
        revision.rangeSetAside = true;
        revision.currentSource = -1;
        return;
    }
}

void
RigExecBakedResetRevisionPacket(RigExecBakedProgramImpl &B, uint32_t slot)
{
    if (auto *revision = SetAsideRevision(B, slot)) {
        revision->parameters.valid = false;
        revision->acceptance = eval::RevisionAcceptance::Refuses;
    }
}

void
RigExecBakedResetRevisionTransforms(RigExecBakedProgramImpl &B, uint32_t slot)
{
    if (auto *revision = SetAsideRevision(B, slot))
        revision->influencesValid = false;
}

void
RigExecBakedResetRevisionDone(RigExecBakedProgramImpl &B, uint32_t slot)
{
    auto *revision = SetAsideRevision(B, slot);
    if (!revision)
        return;
    revision->ran = false;
    revision->executed = false;
    revision->resultStatus = RigExecBakedGeometryTokens->operationCycle;
    revision->currentSource = -1;
    const auto &owner = B.chains[size_t(B.revisionIndex[slot].first)];
    // A join of a chain cut into groups, set aside: readers past it resolve
    // to the base groups, and its version follows their ids, which is the
    // base it passes through.
    revision->rangeSetAside = true;
    PassSetAsideBaseGroups(owner, revision);
}

bool
RigExecBakedChainIdentity(const RigExecBakedProgramImpl &B, uint32_t slot,
                          RigExecPathText &text, std::string *out)
{
    if (slot >= B.chains.size())
        return false;
    *out += text(B.chains[slot].target);
    return true;
}

bool
RigExecBakedRevisionIdentity(const RigExecBakedProgramImpl &B, uint32_t slot,
                             RigExecPathText &text, std::string *out)
{
    if (slot >= B.revisionIndex.size())
        return false;
    AppendRevisionIdentity(B, slot, text, out);
    return true;
}

bool
RigExecBakedRevisionOutIdentity(const RigExecBakedProgramImpl &B, uint32_t slot,
                                RigExecPathText &text, std::string *out)
{
    for (size_t r = 0; r < B.revisionChunkBase.size(); ++r) {
        const int base = B.revisionChunkBase[r],
                  count = B.revisionChunkCount[r];
        if (base < 0 || count < 0 || slot < uint32_t(base) ||
            uint64_t(slot) - uint32_t(base) >= uint32_t(count))
            continue;
        const auto &index = B.revisionIndex[r];
        const auto &chain = B.chains[size_t(index.first)];
        const auto &revision = chain.revisions[size_t(index.second)];
        const size_t part = size_t(slot - uint32_t(base));
        AppendRevisionIdentity(B, r, text, out);
        *out += ":";
        if (part < revision.chunks.size()) {
            const auto &chunk = revision.chunks[part];
            *out +=
                std::to_string(chunk.begin) + ":" + std::to_string(chunk.end);
            return true;
        }
        // A Whole revision's published group, past its chunks.
        const size_t g = part - revision.chunks.size();
        if (g + 1 >= chain.groupBounds.size())
            return false;
        *out += "group:" + std::to_string(g) + ":" +
                std::to_string(chain.groupBounds[g]) + ":" +
                std::to_string(chain.groupBounds[g + 1]);
        return true;
    }
    return false;
}

} // namespace rigExec
