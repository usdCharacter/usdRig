#include "geometryProgram.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExec/internal/moverGraph.h"
namespace rigExec {
RigExecMoverParameters
RigExecAssembleGeometry(RigExecRevisionOp op,
                        const RigExecRevisionBinding &binding,
                        const RigExecRevisionLeafView &leaves,
                        const RigExecProviderValues &values)
{
    return RigExecAssembleFromLeaves(op, binding, leaves, values);
}
bool
RigExecBuildGeometryBlendLayout(const VtVec3fArray &offsets,
                                const VtIntArray &indices, size_t pointCount,
                                RigExecBlendSampleLayout *layout)
{
    return RigExecBuildBlendLayout(offsets, indices, pointCount, layout);
}
bool
RigExecGeometryBlendDeltas(const std::vector<RigExecBlendChannel> &channels,
                           const std::vector<GfVec3f> &base,
                           std::vector<GfVec3f> *deltas)
{
    return RigExecSumBlendChannels(channels, base, deltas);
}
bool
RigExecGeometryBlendDeltas(const std::vector<RigExecBlendChannel> &channels,
                           const GfVec3f *base, size_t count,
                           std::vector<GfVec3f> *deltas)
{
    return RigExecSumBlendChannels(channels, base, count, deltas);
}
} // namespace rigExec
