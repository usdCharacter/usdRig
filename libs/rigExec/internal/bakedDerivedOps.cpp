#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecEvalCore/chain.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecOps/deform/derivedOps.h"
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

} // namespace

int
RigExecBakedDerivedOf(const RigExecBakedProgramImpl &B,
                      const RigExecBakedStep &step)
{
    if (step.kind == RigExecBakedStepKind::Derived)
        return step.object;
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
        const bool normals =
            derived.revision.op == RigExecRevisionOp::RecomputeNormals;
        NormalsPayload payload;
        payload.perCorner = derived.revision.binding.normalsPerCorner;
        payload.leftHanded = derived.revision.binding.normalsLeftHanded;
        const RigExecNodeId node =
            normals ? builder->AddOp(RecomputeNormals(), &payload)
                    : builder->AddOp(RecomputeExtent());
        if (node != o)
            return Fail(error, derived.targetText + ": its op node " +
                                   std::to_string(o) + " was added as node " +
                                   std::to_string(node));
        const auto look = [&](const RigExecPortHandle &port, Read read) {
            builder->BindInput(node, port);
            layout->hostInputs.push_back({node, port.Index(),
                                          eval::OpHostSource::Lookup,
                                          uint32_t(layout->lookups.size())});
            layout->lookups.push_back(
                {uint8_t(eval::OpLookupSource::DerivedInput), id, -1,
                 uint8_t(read)});
        };
        const RigExecPortHandle &out =
            normals ? RecomputeNormalsOut() : RecomputeExtentOut();
        if (normals) {
            look(RecomputeNormalsPoints(), Read::Points);
            look(RecomputeNormalsCounts(), Read::Counts);
            look(RecomputeNormalsIndices(), Read::Indices);
        } else {
            look(RecomputeExtentPoints(), Read::Points);
            look(RecomputeExtentWidths(), Read::Widths);
        }
        builder->BindOutput(node, out);
        layout->hostOutputs.push_back(
            {node, out.Index(), uint8_t(eval::OpOutputTarget::DerivedOut), id});
    }
    return true;
}

bool
RigExecBakedLookUpDerived(RigExecBakedProgramImpl &B, uint32_t index,
                          const eval::OpLookup &lookup,
                          const RigExecTypeDesc &type, void *value,
                          std::string *error)
{
    if (lookup.object >= B.derivedIndex.size() ||
        index >= B.revisionLeafHold.size() || !type.borrow)
        return Fail(error, "derived target " + std::to_string(lookup.object) +
                               " has no input " + std::to_string(lookup.read));
    const auto &[c, d] = B.derivedIndex[lookup.object];
    const RigExecBakedProgramImpl::GeomChain &chain = B.chains[size_t(c)];
    if (lookup.read == uint8_t(eval::OpDerivedRead::Points)) {
        type.borrow(value, chain.result.cdata(), chain.result.size());
        return true;
    }
    using Role = RigExecRevisionLeafRole;
    const RigExecBakedPathLeaves &leaves =
        chain.derived[size_t(d)].revision.leaves;
    const eval::OpDerivedRead read = eval::OpDerivedRead(lookup.read);
    const int k = leaves.decl.Role(
        read == eval::OpDerivedRead::Widths   ? Role::Widths
        : read == eval::OpDerivedRead::Counts ? Role::TopologyCounts
                                              : Role::TopologyIndices);
    VtValue &held = B.revisionLeafHold[index];
    held =
        k >= 0 ? RigExecBakedResolvePathLeaf(B, leaves, size_t(k)) : VtValue();
    if (read == eval::OpDerivedRead::Widths && held.IsHolding<VtFloatArray>()) {
        const VtFloatArray &widths = held.UncheckedGet<VtFloatArray>();
        type.borrow(value, widths.cdata(), widths.size());
    } else if (read != eval::OpDerivedRead::Widths &&
               held.IsHolding<VtIntArray>()) {
        const VtIntArray &ints = held.UncheckedGet<VtIntArray>();
        type.borrow(value, ints.cdata(), ints.size());
    } else {
        type.borrow(value, nullptr, 0);
    }
    return true;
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
