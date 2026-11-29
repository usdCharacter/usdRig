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
bool RigExecBuildGeometryBlendLayout(const VtVec3fArray &, const VtIntArray &,
                                     size_t pointCount,
                                     RigExecBlendSampleLayout *);
} // namespace rigExec
#endif
