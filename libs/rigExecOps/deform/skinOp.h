#ifndef RIGEXEC_OPS_DEFORM_SKIN_OP_H
#define RIGEXEC_OPS_DEFORM_SKIN_OP_H

/// Skin: points moved by weighted influence transforms, linear blend or
/// scale-aware dual quaternion. The incoming points are the bind pose. The
/// kernels are rigExecMath/skinKernel.h and dualQuatKernel.h.

#include "rigExecOps/library.h"

namespace rigExecOps {

enum class SkinMethod { ClassicLinear, DualQuaternion };

/// What a skin is configured with at compile.
struct SkinPayload {
    SkinMethod method = SkinMethod::ClassicLinear;
    /// Influence slots per point.
    int elementSize = 1;
    /// Runs over every point at once: a layout read each frame.
    bool whole = false;

    bool operator==(const SkinPayload &o) const
    {
        return method == o.method && elementSize == o.elementSize &&
               whole == o.whole;
    }
};

const rigExec::RigExecOpHandle &Skin();

// Points (Vec3fArray), the influences, Indices (IntArray) and Weights
// (FloatArray, finite, non-negative), each elementSize per point, Out. The
// influences are Transforms (Mat4dArray), or Joints: one Mat4d per
// influence, each from its own node, so a range reads only the influences
// its vertex group names (Groups). Influences must be finite and affine.
// An unusable layout is an error; a dual quaternion blend degenerate at any
// point passes the points through: with Groups, the points of that group.
const rigExec::RigExecPortHandle &SkinPoints();
const rigExec::RigExecPortHandle &SkinTransforms();
const rigExec::RigExecPortHandle &SkinIndices();
const rigExec::RigExecPortHandle &SkinWeights();
/// Optional: blends the skinned points back toward Points.
const rigExec::RigExecPortHandle &SkinEnvelope();
const rigExec::RigExecPortHandle &SkinOut();
/// Inputs that take one value per influence, fed by SkinJoint nodes in
/// influence order: Joints (Mat4d), and for a dual quaternion blend all of
/// JointsReal, JointsDual (Quatd), JointsStretch (Mat3d) and JointsRigid
/// (Bool), else the skin splits the matrices itself.
const rigExec::RigExecPortHandle &SkinJoints();
const rigExec::RigExecPortHandle &SkinJointsReal();
const rigExec::RigExecPortHandle &SkinJointsDual();
const rigExec::RigExecPortHandle &SkinJointsStretch();
const rigExec::RigExecPortHandle &SkinJointsRigid();
/// Optional IntArray with Joints, fixed at compile: G, then the G + 1
/// point bounds of the vertex groups, the G + 1 offsets of their joint
/// lists, and the lists, positions in Joints. Indices then name a point's
/// place in its group's list.
const rigExec::RigExecPortHandle &SkinGroups();
/// Optional, as a point chain revision weighs: enabled false passes the
/// points through; a default weight or a weight packet (rigExecRig
/// PointWeights) blends like Envelope, one of the three at most; Written
/// names the [begin, end) point ranges the revision writes.
const rigExec::RigExecPortHandle &SkinEnabled();
const rigExec::RigExecPortHandle &SkinDefaultWeight();
const rigExec::RigExecPortHandle &SkinPacket();
const rigExec::RigExecPortHandle &SkinWritten();
/// Optional Ints overriding the payload each frame: the method (0
/// classicLinear, 1 dualQuaternion, any other value an error) and the
/// element size.
const rigExec::RigExecPortHandle &SkinMethodIn();
const rigExec::RigExecPortHandle &SkinElementSize();

/// One skin influence as every skin reading it takes it: its matrix and,
/// for a dual quaternion blend, the matrix split into the blend's palette
/// entry. One node per influence matrix, so it runs only when that
/// matrix moves.
struct SkinJointPayload {
    SkinMethod method = SkinMethod::ClassicLinear;

    bool operator==(const SkinJointPayload &o) const
    {
        return method == o.method;
    }
};

const rigExec::RigExecOpHandle &SkinJoint();

// Influence (Mat4d) in; Matrix (Mat4d), and for a dual quaternion method
// Real, Dual (Quatd), Stretch (Mat3d) and Rigid (Bool) out.
const rigExec::RigExecPortHandle &SkinJointInfluence();
const rigExec::RigExecPortHandle &SkinJointMatrix();
const rigExec::RigExecPortHandle &SkinJointReal();
const rigExec::RigExecPortHandle &SkinJointDual();
const rigExec::RigExecPortHandle &SkinJointStretch();
const rigExec::RigExecPortHandle &SkinJointRigid();

} // namespace rigExecOps

#endif
