// RigExec spline-IK spine kernel.
// A control-driven spline IK solver as the
// squarebit biped uses it for the spine and neck. Three control frames
// (root, mid, end)
// shape an open degree-2 B-spline with four CVs; the joint chain is laid
// out along that curve by arc length; each joint aims +X along the curve
// with an up vector carried from its rest frame by the minimal rotation; a
// twist that is linear in arc position is added; and a linear
// volume-preservation scale thins (stretch) or thickens (squash) the
// off-axis handles. The whole thing is pure math on plain types: no stage,
// no schema, no hierarchy. Callers resolve the frames and hand them in.
// Conventions (state them, then trust them):
//   * Row-vector matrices, p' = p * M, the GfMatrix4d layout used by every
//     other RigExec kernel. The only matrices used here are the rest->pose
//     affine maps of the control frames from RigExecPointsToMatrix.
//   * Frames are RigExecPointFrame landmarks [O, X, Y, Z]. The aim axis is
//     X (down the chain toward the next joint), the up axis is Y, Z closes
//     the basis with the handedness of the rest frame. Rest handle lengths
//     |X-O|, |Y-O|, |Z-O| are preserved and the volume scale multiplies the
//     Y and Z handles. Every input and output frame is in one common space
//     (in practice the chain parent's space; see the rigid-motion note in
//     RigExecSolveSplineIk).
//   * The curve is the open degree-2 B-spline with four CVs P0..P3 and the
//     knots [0,0,1,2,2] (full clamped vector [0,0,0,1,2,2,2]), parameter
//     u in [0,2], two spans. Inserting the knot u=1 to multiplicity two
//     adds the point (P1+P2)/2 (alpha = (1-0)/(2-0) = 1/2), so each span is
//     a quadratic Bezier:
//         span 0, u in [0,1]: (P0, P1, (P1+P2)/2)
//         span 1, u in [1,2]: ((P1+P2)/2, P2, P3)
//     The curve interpolates P0 and P3 only; it does NOT pass through P1 or
//     P2, which is why the interior joints of a chain whose rest CVs are
//     joint positions do not land exactly on their rest origins (the
//     rest-residual the tests measure; a caller absorbs it with a
//     maintained offset, as offset constraints do).
//   * Arc length is integrated with 8-point Gauss-Legendre quadrature on 32
//     sub-intervals per span (the speed |C'(u)| of a quadratic is smooth,
//     so this is accurate to roughly 1e-14 relative); the inverse (param at
//     arc distance) is a table lookup plus safeguarded Newton.
//   * Angles are radians; a positive twist is a right-handed rotation about
//     the joint's +X aim axis.
// The conventional spec, as implemented:
//   Curve.  Rest CVs are the rest origins of joints [0], [1], [N-2], [N-1].
//     cv0 and cv1 are carried by the root control's rest->pose map, cv2 and
//     cv3 by the end control's; cv1 and cv2 additionally receive the mid
//     control's translation offset relative to its follow point, which is
//     the mid control's rest origin carried by the root and end controls
//     and blended with RigExecSplineIkParams::midFollowWeight (a conventional
//     parentConstraint with maintainOffset on both parents). At rest the
//     offset is zero.
//   Placement.  ratio = arcLength / restArcLength. Joint 0 sits at the
//     curve start; joint i sits at arc distance ratio * sum(segment lengths
//     before i). No clamp: a joint past the curve end continues straight
//     along the end tangent. With restArcLength equal to the chain length
//     the chain spans the whole curve exactly; with restArcLength equal to
//     the rest curve length the ratio is exactly one at rest. Those two
//     differ whenever the rest chain is not itself the curve (the real
//     spine: chain 34.504 cm, curve 34.386 cm), so the choice is an
//     explicit input (RigExecSplineIkRestLength) and never guessed.
//   Frames.  +X aims at the next joint (the last joint aims along the curve
//     tangent at its position). The up vector is the rest Y direction
//     carried by the minimal rotation taking the rest X direction to the
//     posed aim, re-orthogonalised. Then Y and Z are rotated about +X by
//     roll + twist * t_i, with t_i = arcDistance_i / arcLength.
//   Twist.  roll is the root control's twist about the rest chain axis
//     (cv3 - cv0 at rest) relative to its rest frame, by swing-twist
//     decomposition of the rest->pose rotation; twist is the end control's
//     twist about the same axis minus roll: a linear twist.
//   Squash.  s_x = 1, s_y = s_z = 1 - w_i * preserveVolume * (ratio - 1).
//     Linear thinning, exactly as specified, no clamp: ratio < 1 thickens.
//     Reference weights: spine [0.1429, 0.2857, 0.4286, 0.5, 0.3571,
//     0.2143, 0.0714], neck [0.16, 0.32, 0.4, 0.24, 0.08].
#ifndef RIGEXEC_MATH_SPLINE_IK_H
#define RIGEXEC_MATH_SPLINE_IK_H

#include "rigExecMath/pointFrame.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/splineIkKernel.h"

#include <array>
#include <cstddef>
#include <vector>

namespace rigExec {

constexpr RigExecReal RigExecSplineIkEpsilon = kRigExecSplineIkEpsilon;

using RigExecSplineIkCurve = RigExecSplineIkCurveKernel<RrVec3r>;

enum class RigExecSplineIkRestLength {
    Curve,
    Chain,
};

struct RigExecSplineIkRest {
    std::array<RrVec3r, 4> cvs{};

    RrPointFrame rootControl;
    RrPointFrame midControl;
    RrPointFrame endControl;

    std::vector<RrPointFrame> joints;

    std::vector<RigExecReal> segmentLengths;

    RigExecReal restArcLength = 0.0;

    std::vector<RigExecReal> volumeWeights;
};

struct RigExecSplineIkControls {
    RrPointFrame root;
    RrPointFrame mid;
    RrPointFrame end;
};

struct RigExecSplineIkParams {
    RigExecReal preserveVolume = 1.0;

    RigExecReal midFollowWeight = 0.5;

    RigExecReal roll = 0.0;
    RigExecReal twist = 0.0;

    RigExecReal minLengthRatio = 0.0;

    bool aimRootTangent = false;
};

struct RigExecSplineIkJoint {
    RrPointFrame frame;
    RrVec3r scale{1.0, 1.0, 1.0};
    RigExecReal arcDistance = 0.0;
    RigExecReal arcParam = 0.0;
    RigExecReal twist = 0.0;
};

struct RigExecSplineIkResult {
    std::array<RrVec3r, 4> cvs{};
    RigExecReal arcLength = 0.0;
    RigExecReal ratio = 1.0;
    RigExecReal roll = 0.0;
    RigExecReal twist = 0.0;
    std::vector<RigExecSplineIkJoint> joints;
};

RigExecSplineIkRest RigExecSplineIkMakeRest(
    const std::vector<RrPointFrame> &joints, const RrPointFrame &rootControl,
    const RrPointFrame &midControl, const RrPointFrame &endControl,
    const std::vector<RigExecReal> &volumeWeights = {},
    RigExecSplineIkRestLength restLength = RigExecSplineIkRestLength::Curve);

bool RigExecSplineIkPoseCvs(const RigExecSplineIkRest &rest,
                            const RigExecSplineIkControls &controls,
                            const RigExecSplineIkParams &params,
                            std::array<RrVec3r, 4> *cvs);

RigExecReal RigExecSplineIkTwistAboutAxis(const RrPointFrame &restFrame,
                                          const RrPointFrame &posedFrame,
                                          const RrVec3r &axis);

bool RigExecSolveSplineIk(const RigExecSplineIkRest &rest,
                          const RigExecSplineIkControls &controls,
                          const RigExecSplineIkParams &params,
                          RigExecSplineIkResult *result);

} // namespace rigExec

#endif
