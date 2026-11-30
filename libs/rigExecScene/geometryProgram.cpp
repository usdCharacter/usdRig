#include "geometryProgram.h"
#include "rigExecMath/blendLayoutKernel.h"
namespace rigExec {
bool
RigExecBuildGeometryBlendLayout(const VtVec3fArray &offsets,
                                const VtIntArray &indices, size_t pointCount,
                                RigExecBlendSampleLayout *layout)
{
    return RigExecBuildBlendLayout(offsets, indices, pointCount, layout);
}
} // namespace rigExec
