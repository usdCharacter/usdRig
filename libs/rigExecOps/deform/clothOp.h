#ifndef RIGEXEC_OPS_DEFORM_CLOTH_OP_H
#define RIGEXEC_OPS_DEFORM_CLOTH_OP_H

/// Cloth: a windowed cloth solve, run whole as a point chain member. Each
/// run records the tick's entering points, collider points and parameters,
/// then simulates the window of recorded ticks up to the current one. The
/// kernel is rigExecMath/clothKernel.h, reached through
/// rigExecBinary/clothPlayback.h.

#include "rigExecBinary/clothPlayback.h"
#include "rigExecOps/library.h"

#include <cstdint>

namespace rigExecOps {

/// The compiled cloth rig: mesh, rest shape, pins, solver settings, frame
/// length, collider topology and the constraint sets' material model.
struct ClothPayload {
    rigExec::RigExecClothCompiledData compiledRig;

    bool operator==(const ClothPayload &o) const
    {
        return compiledRig == o.compiledRig;
    }
};

const rigExec::RigExecOpHandle &Cloth();

// Points (Vec3fArray, a neighbourhood), the parameters (Float each, Gravity
// Vec3f), Colliders (optional Vec3fArray: every collider's points joined in
// compiled rig order), Out (the full-strength candidate), Enabled (optional
// Bool, on when unfed). A tick at which the cloth is disabled records nothing,
// so the history of a later one begins after it. A history tick that only
// records, or a solve deferred to the publication boundary,
// passes the points through; a solve that fails fails the evaluation, the
// tick staying recorded.
const rigExec::RigExecPortHandle &ClothPoints();
const rigExec::RigExecPortHandle &ClothStretchCompliance();
const rigExec::RigExecPortHandle &ClothBendCompliance();
const rigExec::RigExecPortHandle &ClothGravity();
const rigExec::RigExecPortHandle &ClothDamping();
const rigExec::RigExecPortHandle &ClothAttract();
const rigExec::RigExecPortHandle &ClothThickness();
const rigExec::RigExecPortHandle &ClothCollisionDepth();
const rigExec::RigExecPortHandle &ClothFriction();
const rigExec::RigExecPortHandle &ClothColliders();
const rigExec::RigExecPortHandle &ClothOut();
const rigExec::RigExecPortHandle &ClothEnabled();

} // namespace rigExecOps

#endif
