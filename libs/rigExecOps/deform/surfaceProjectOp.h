#ifndef RIGEXEC_OPS_DEFORM_SURFACE_PROJECT_OP_H
#define RIGEXEC_OPS_DEFORM_SURFACE_PROJECT_OP_H

/// SurfaceProject: points snapped onto, inside or outside a surface mesh.
/// Default settings with identity spaces are the legacy projection
/// (surfaceProjectKernel.h), weighted by Strength; anything else is the snap
/// kernel (surfaceSnapKernel.h).

#include "rigExecMath/surfaceSnapKernel.h"
#include "rigExecOps/library.h"

namespace rigExecOps {

/// What a surface projection is configured with at compile.
struct SurfaceProjectPayload {
    rigExec::RigExecSurfaceSnapSettings settings;

    bool operator==(const SurfaceProjectPayload &o) const
    {
        return settings == o.settings;
    }
};

const rigExec::RigExecOpHandle &SurfaceProject();

// Points and Surface (Vec3fArray); Counts and Indices (IntArray, the
// surface's faces); Strength (optional float, 1 when unfed; the legacy
// projection only); TargetToSurface, SurfaceToTarget and SurfaceToMetric
// (optional Mat4d, identity when unfed); Envelope (optional FloatArray);
// Out. A snap the kernel refuses is an error.
//
// A point chain member also takes Enabled, DefaultWeight and Packet as
// the other point ops do, and its settings per frame: Mode
// (Int, a RigExecSurfaceSnapMode), Offset, Mask and Triangles override
// the payload's; SurfaceMatrix, TargetMatrix and PointSpace (Int: 0 local,
// 1 common), each frame carried by SurfaceFrame and TargetFrame when both
// are fed, give the three maps.
const rigExec::RigExecPortHandle &SurfaceProjectPoints();
const rigExec::RigExecPortHandle &SurfaceProjectSurface();
const rigExec::RigExecPortHandle &SurfaceProjectCounts();
const rigExec::RigExecPortHandle &SurfaceProjectIndices();
const rigExec::RigExecPortHandle &SurfaceProjectStrength();
const rigExec::RigExecPortHandle &SurfaceProjectTargetToSurface();
const rigExec::RigExecPortHandle &SurfaceProjectSurfaceToTarget();
const rigExec::RigExecPortHandle &SurfaceProjectSurfaceToMetric();
const rigExec::RigExecPortHandle &SurfaceProjectEnvelope();
const rigExec::RigExecPortHandle &SurfaceProjectOut();
const rigExec::RigExecPortHandle &SurfaceProjectEnabled();
const rigExec::RigExecPortHandle &SurfaceProjectDefaultWeight();
const rigExec::RigExecPortHandle &SurfaceProjectPacket();
const rigExec::RigExecPortHandle &SurfaceProjectMode();
const rigExec::RigExecPortHandle &SurfaceProjectOffset();
const rigExec::RigExecPortHandle &SurfaceProjectMask();
const rigExec::RigExecPortHandle &SurfaceProjectTriangles();
const rigExec::RigExecPortHandle &SurfaceProjectSurfaceMatrix();
const rigExec::RigExecPortHandle &SurfaceProjectTargetMatrix();
const rigExec::RigExecPortHandle &SurfaceProjectPointSpace();
const rigExec::RigExecPortHandle &SurfaceProjectSurfaceFrame();
const rigExec::RigExecPortHandle &SurfaceProjectTargetFrame();

} // namespace rigExecOps

#endif
