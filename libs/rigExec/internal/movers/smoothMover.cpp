// RigExecSmoothMover: everything about the smooth mover. A smooth mover
// applies fixed-adjacency Laplacian smoothing over the destination's
// standard topology. This TU owns its revision binder and its
// parity-oracle branch, and registers the row that points at them. Compile
// validation is the generic points-target + single-target rules.
#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/moverPacket.h"

#include "rigExecMath/geometryKernels.h"

using rigExec::RigExecMoverParameters;

PXR_NAMESPACE_USING_DIRECTIVE

// Interned once: callbacks and validators run on parallel lanes, and
// building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_smoothTokens,
    (smooth)
    (faceVertexCounts)
    (faceVertexIndices));

namespace {
const TfToken _oracleToken0("faceVertexCounts");
const TfToken _oracleToken1("faceVertexIndices");

void
_BindSmoothMover(const rigExec::RigExecMoverBindContext &ctx)
{
    rigExec::RigExecRevisionBinding &binding = *ctx.binding;
    const SdfPath &ownerPath = ctx.ownerPath;
    binding.topologyCounts =
        ownerPath.AppendProperty(_smoothTokens->faceVertexCounts);
    binding.topologyIndices =
        ownerPath.AppendProperty(_smoothTokens->faceVertexIndices);
}

rigExec::RigExecOracleResult
_OracleSmoothMover(const rigExec::RigExecMoverOracleContext &ctx)
{
    using rigExec::RigExecOracleResult;
    const rigExec::RigExecOracleScene &stage = ctx.stage;
    const SdfPath &target = ctx.target;
    const UsdTimeCode time = ctx.time;
    VtVec3fArray &points = *ctx.points;
    std::vector<rigExec::RrVec3f> scratch = rigExec::RigExecRrPoints(points);
    const rigExec::RigExecOraclePrim owner =
        stage->GetPrimAtPath(target.GetPrimPath());
    VtIntArray counts, indices;
    if (owner) {
        owner.GetAttribute(_oracleToken0).Get(&counts, time);
        owner.GetAttribute(_oracleToken1).Get(&indices, time);
    }
    rigExec::RigExecApplyLaplacianSmooth(
        &scratch, std::vector<int>(counts.begin(), counts.end()),
        std::vector<int>(indices.begin(), indices.end()), 1.0f);
    std::copy(scratch.begin(), scratch.end(),
              rigExec::RigExecAsRr(points.data()));
    return RigExecOracleResult::Blend;
}

rigExec::RigExecMoverHandler
_MakeHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecSmoothMover,
        &rigExec::RigExecFixedMoverOp<rigExec::RigExecRevisionOp::Smooth>,
        rigExec::RigExecMoverDomain::Points);
    handler.singleTarget = true;
    handler.bind = &_BindSmoothMover;
    handler.oracle = &_OracleSmoothMover;
    return handler;
}

} // namespace

RIGEXEC_REGISTER_MOVER(_MakeHandler());
