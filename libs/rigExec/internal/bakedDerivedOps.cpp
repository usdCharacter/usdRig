#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExecEvalCore/chain.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecMath/realConvert.h"
#include "rigExecOps/deform/derivedOps.h"
#include "rigExecOps/deform/projectorOps.h"
#include "rigExecStdTypes/stdTypes.h"

#include <cstring>
#include <string>
#include <vector>

namespace rigExec {

namespace {

using Derived = RigExecBakedProgramImpl::GeomChain::Derived;

bool
Fail(std::string *error, const std::string &why)
{
    if (error)
        *error = "op nodes: " + why;
    return false;
}

// The provider slots a projector's frames come from: its source, its
// source's space and the rig's space.
std::array<int, 3>
ProjectorSlots(const RigExecBakedProgramImpl::GeomRevision &revision)
{
    return {revision.transformSlot, revision.transformSpaceSlot,
            revision.carrySpaceSlot};
}

} // namespace

int
RigExecBakedDerivedOf(const RigExecBakedProgramImpl &B,
                      const RigExecBakedStep &step)
{
    const RigExecBakedOpOrigin *origin = RigExecBakedOriginOf(B, step);
    return origin && origin->family == RigExecBakedOpFamily::Derived
               ? origin->object
               : -1;
}

bool
RigExecBakedAddDerivedOps(const RigExecBakedProgramImpl &B,
                          RigExecRigDescBuilder *builder,
                          eval::OpStepLayout *layout, std::string *error)
{
    using namespace rigExecOps;
    using Read = eval::OpDerivedRead;
    for (size_t o = 0; o < B.opNodeOrigins.size(); ++o) {
        const RigExecBakedOpOrigin &origin = B.opNodeOrigins[o];
        if (origin.family != RigExecBakedOpFamily::Derived)
            continue;
        const uint32_t id = uint32_t(origin.object);
        const auto &[c, d] = B.derivedIndex[id];
        const Derived &derived = B.chains[size_t(c)].derived[size_t(d)];
        const RigExecBakedProgramImpl::GeomRevision &revision =
            derived.revision;
        const RigExecRevisionOp op = revision.op;
        RigExecNodeId node = kRigExecInvalidIndex;
        const RigExecPortHandle *out = nullptr;
        if (op == RigExecRevisionOp::RecomputeNormals) {
            NormalsPayload payload;
            payload.perCorner = revision.binding.normalsPerCorner;
            payload.leftHanded = revision.binding.normalsLeftHanded;
            node = builder->AddOp(RecomputeNormals(), &payload);
            out = &RecomputeNormalsOut();
        } else if (op == RigExecRevisionOp::RecomputeExtent) {
            node = builder->AddOp(RecomputeExtent());
            out = &RecomputeExtentOut();
        } else if (op == RigExecRevisionOp::SurfaceProjector) {
            SurfaceProjectorPayload payload;
            payload.sourceSpaceNamed =
                !revision.binding.transformSpace.IsEmpty();
            payload.spaceNamed = !revision.binding.carrySpace.IsEmpty();
            node = builder->AddOp(SurfaceProjector(), &payload);
            out = &SurfaceProjectorOut();
        } else if (op == RigExecRevisionOp::ShaderDials) {
            node = builder->AddOp(ShaderDials());
            out = &ShaderDialsOut();
        } else {
            return Fail(error, derived.targetText +
                                   ": no op node computes this target");
        }
        if (node != o)
            return Fail(error, derived.targetText + ": its op node " +
                                   std::to_string(o) + " was added as node " +
                                   std::to_string(node));
        const auto look = [&](const RigExecPortHandle &port, Read read,
                              int32_t part = -1) {
            builder->BindInput(node, port);
            layout->hostInputs.push_back({node, port.Index(),
                                          eval::OpHostSource::Lookup,
                                          uint32_t(layout->lookups.size())});
            layout->lookups.push_back(
                {uint8_t(eval::OpLookupSource::DerivedInput), id, part,
                 uint8_t(read)});
        };
        if (op == RigExecRevisionOp::RecomputeNormals) {
            look(RecomputeNormalsPoints(), Read::Points);
            look(RecomputeNormalsCounts(), Read::Counts);
            look(RecomputeNormalsIndices(), Read::Indices);
        } else if (op == RigExecRevisionOp::RecomputeExtent) {
            look(RecomputeExtentPoints(), Read::Points);
            look(RecomputeExtentWidths(), Read::Widths);
        } else if (op == RigExecRevisionOp::ShaderDials) {
            look(ShaderDialsDials(), Read::Dials);
        } else {
            look(SurfaceProjectorBasePoints(), Read::BasePoints);
            look(SurfaceProjectorPoints(), Read::Points);
            look(SurfaceProjectorCounts(), Read::Counts);
            look(SurfaceProjectorIndices(), Read::Indices);
            look(SurfaceProjectorWorldToMesh(), Read::WorldToMesh);
            look(SurfaceProjectorRayOrigin(), Read::RayOrigin);
            look(SurfaceProjectorRayDirection(), Read::RayDirection);
            look(SurfaceProjectorRayUp(), Read::RayUp);
            look(SurfaceProjectorShaderOffset(), Read::ShaderOffset);
            look(SurfaceProjectorReproject(), Read::Reproject);
            const RigExecPortHandle *bases[3] = {
                &SurfaceProjectorSourceBase(),
                &SurfaceProjectorSourceSpaceBase(), nullptr};
            const RigExecPortHandle *finals[3] = {
                &SurfaceProjectorSourceFinal(),
                &SurfaceProjectorSourceSpaceFinal(),
                &SurfaceProjectorSpaceFinal()};
            const std::array<int, 3> slots = ProjectorSlots(revision);
            for (int32_t k = 0; k < 3; ++k) {
                if (slots[size_t(k)] < 0)
                    continue;
                if (bases[k])
                    look(*bases[k], Read::FrameBase, k);
                look(*finals[k], Read::FrameFinal, k);
            }
            look(SurfaceProjectorResolved(), Read::FrameMask);
        }
        builder->BindOutput(node, *out);
        layout->hostOutputs.push_back(
            {node, out->Index(), uint8_t(eval::OpOutputTarget::DerivedOut),
             id});
    }
    return true;
}

bool
RigExecBakedLookUpDerived(RigExecBakedProgramImpl &B, uint32_t index,
                          const eval::OpLookup &lookup,
                          const RigExecTypeDesc &type, void *value,
                          std::string *error)
{
    const auto fail = [&]() {
        return Fail(error, "derived target " + std::to_string(lookup.object) +
                               " has no input " + std::to_string(lookup.read) +
                               " of the looked-up type");
    };
    if (lookup.object >= B.derivedIndex.size() ||
        index >= B.revisionLeafHold.size())
        return fail();
    const auto put = [&](const auto &v) {
        if (!type.triviallyCopyable || type.size != sizeof(v))
            return fail();
        std::memcpy(value, &v, sizeof(v));
        return true;
    };
    const auto lend = [&](const void *data, size_t count) {
        if (!type.borrow)
            return fail();
        type.borrow(value, data, count);
        return true;
    };
    using Read = eval::OpDerivedRead;
    using Role = RigExecRevisionLeafRole;
    const auto &[c, d] = B.derivedIndex[lookup.object];
    const RigExecBakedProgramImpl::GeomChain &chain = B.chains[size_t(c)];
    const RigExecBakedProgramImpl::GeomRevision &revision =
        chain.derived[size_t(d)].revision;
    const RigExecBakedPathLeaves &leaves = revision.leaves;
    const auto leaf = [&](int k) {
        return k >= 0 ? RigExecBakedResolvePathLeaf(B, leaves, size_t(k))
                      : VtValue();
    };
    const auto scalar = [&](Role role, auto fallback) {
        const VtValue v = leaf(leaves.decl.Role(role));
        using T = decltype(fallback);
        return v.IsHolding<T>() ? v.UncheckedGet<T>() : fallback;
    };
    VtValue &held = B.revisionLeafHold[index];
    const Read read = Read(lookup.read);
    switch (read) {
    case Read::Points:
        return lend(chain.result.cdata(), chain.result.size());
    case Read::BasePoints:
        return lend(chain.lastBase.cdata(), chain.lastBase.size());
    case Read::Widths: {
        held = leaf(leaves.decl.Role(Role::Widths));
        if (!held.IsHolding<VtFloatArray>())
            return lend(nullptr, 0);
        const VtFloatArray &widths = held.UncheckedGet<VtFloatArray>();
        return lend(widths.cdata(), widths.size());
    }
    case Read::Counts:
    case Read::Indices: {
        held = leaf(leaves.decl.Role(read == Read::Counts
                                         ? Role::TopologyCounts
                                         : Role::TopologyIndices));
        if (!held.IsHolding<VtIntArray>())
            return lend(nullptr, 0);
        const VtIntArray &ints = held.UncheckedGet<VtIntArray>();
        return lend(ints.cdata(), ints.size());
    }
    case Read::Dials: {
        const int begin = leaves.decl.dialBegin;
        VtDoubleArray dials(revision.binding.shaderDials.size());
        for (size_t i = 0; i < dials.size(); ++i) {
            const VtValue v = begin < 0 ? VtValue() : leaf(begin + int(i));
            dials[i] = v.IsHolding<double>() ? v.UncheckedGet<double>() : 0.0;
        }
        held = VtValue(std::move(dials));
        const VtDoubleArray &kept = held.UncheckedGet<VtDoubleArray>();
        return lend(kept.cdata(), kept.size());
    }
    case Read::WorldToMesh:
        return put(RigExecToRr(revision.binding.meshWorldInverse));
    case Read::FrameBase:
    case Read::FrameFinal:
    case Read::FrameMask: {
        const std::array<int, 3> slots = ProjectorSlots(revision);
        const auto resolved = [&](size_t k) {
            return slots[k] >= 0 && B.restFrames[size_t(slots[k])].IsValid();
        };
        if (read == Read::FrameMask) {
            uint32_t mask = 0;
            for (size_t k = 0; k < 3; ++k)
                mask |= resolved(k) ? uint32_t(1) << k : 0u;
            return put(mask);
        }
        if (lookup.part < 0 || lookup.part > 2)
            return fail();
        const size_t k = size_t(lookup.part);
        if (!resolved(k))
            return put(RrMat4r(1));
        const size_t slot = size_t(slots[k]);
        return put(RigExecWorldFromRest(B.restFrames[slot].points,
                                        read == Read::FrameBase
                                            ? B.baseMatrix[slot]
                                            : B.finalMatrix[slot]));
    }
    case Read::RayOrigin:
        return put(
            RigExecToRr(scalar(Role::RayOrigin, GfVec3d(0.0, 0.0, 0.0))));
    case Read::RayDirection:
        return put(
            RigExecToRr(scalar(Role::RayDirection, GfVec3d(0.0, 0.0, 1.0))));
    case Read::RayUp:
        return put(RigExecToRr(scalar(Role::RayUp, GfVec3d(0.0, 1.0, 0.0))));
    case Read::ShaderOffset:
        return put(RigExecConvertMat4<RrMat4d>(
            scalar(Role::ShaderOffset, GfMatrix4d(1.0))));
    case Read::Reproject: {
        const VtValue v = leaf(leaves.decl.Role(Role::ProjectionMode));
        const uint8_t reproject =
            v.IsHolding<TfToken>() && v.UncheckedGet<TfToken>() == "reproject"
                ? 1
                : 0;
        return put(reproject);
    }
    }
    return fail();
}

bool
RigExecBakedStoreDerived(RigExecBakedProgramImpl &B, RigExecBakedStep *step,
                         const eval::OpHostOutput &output, const void *value,
                         std::string *error)
{
    if (output.object >= B.derivedIndex.size())
        return Fail(error,
                    "no derived target " + std::to_string(output.object));
    const auto &[c, d] = B.derivedIndex[output.object];
    Derived &derived = B.chains[size_t(c)].derived[size_t(d)];
    if (derived.matrixTarget) {
        std::memcpy(derived.matrix.data(), value, sizeof(RrMat4d));
        derived.haveMatrix = true;
        derived.haveResult = true;
        if (step) {
            step->counters.revisionsBuilt = 1;
            step->counters.chainsBuilt = 1;
        }
        return true;
    }
    const auto &in =
        *static_cast<const rigExecStd::RigExecArray<rigExecStd::Vec3f> *>(
            value);
    static_assert(sizeof(rigExecStd::Vec3f) == sizeof(GfVec3f),
                  "derived values copy as points");
    const auto *points = reinterpret_cast<const GfVec3f *>(in.Data());
    if (in.Size() != derived.lastBase.size())
        return Fail(error, std::to_string(in.Size()) +
                               " values recomputed for an authored value of " +
                               std::to_string(derived.lastBase.size()));
    if (step) {
        step->counters.revisionsBuilt = 1;
        step->counters.revisionsExecuted = 1;
        step->counters.chainsBuilt = 1;
    }
    derived.haveResult = true;
    if (eval::PointsBitsEqualBody(points, in.Size(), derived.result.cdata(),
                                  derived.result.size()))
        return true;
    derived.spare.resize(in.Size());
    if (in.Size())
        std::memcpy(derived.spare.data(), points, in.Size() * sizeof(GfVec3f));
    derived.result.swap(derived.spare);
    ++derived.resultVersion;
    return true;
}

} // namespace rigExec
