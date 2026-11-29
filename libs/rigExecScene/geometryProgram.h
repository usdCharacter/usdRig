#ifndef RIGEXEC_GRAPH_GEOMETRY_PROGRAM_H
#define RIGEXEC_GRAPH_GEOMETRY_PROGRAM_H
#include "rigExec/internal/moverGraphTypes.h"
#include "rigExec/internal/moverPacket.h"
#include "rigExec/api/types.h"
#include "pxr/base/vt/types.h"
#include <memory>
#include <vector>
namespace rigExec {
/// Detached revision facts. Source/query handles remain in compiler adapters.
struct RigExecGeometryRecord {
    RigExecRevisionOp op = RigExecRevisionOp::Matrix;
    RigExecRevisionBinding binding;
    RigExecRevisionLeafDecl leaves;
};
/// Same pure packet assembler used by native and detached scene consumers.
RigExecMoverParameters RigExecAssembleGeometry(RigExecRevisionOp,
                                               const RigExecRevisionBinding &,
                                               const RigExecRevisionLeafView &,
                                               const RigExecProviderValues &);
bool RigExecBuildGeometryBlendLayout(const VtVec3fArray &, const VtIntArray &,
                                     size_t pointCount,
                                     RigExecBlendSampleLayout *);
/// Existing ordered channel interpolation and summation; no alternate arithmetic.
bool RigExecGeometryBlendDeltas(const std::vector<RigExecBlendChannel> &,
                                const std::vector<GfVec3f> &base,
                                std::vector<GfVec3f> *deltas);
bool RigExecGeometryBlendDeltas(const std::vector<RigExecBlendChannel> &,
                                const GfVec3f *base, size_t count,
                                std::vector<GfVec3f> *deltas);
} // namespace rigExec
#endif
