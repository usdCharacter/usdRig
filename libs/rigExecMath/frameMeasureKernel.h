// RigExec frame-measure kernels, USD-free.
//
// RigExecFrameMeasure reads one number from an evaluated provider frame:
// one of eight operations over a source frame and, optionally, a reference
// frame. One copy of the arithmetic for every adapter: the op instantiates
// these templates with the host's matrix and vector types, and the zero-USD
// runtime instantiates them with its own mirror types. M4 and V3 only need
// element access (m[r][c]) and, for M4, GetInverse() — the spelling
// affineFrameKernel.h already calls on both GfMatrix4d and the runtime
// mirror; the operations, their order and the double type of every
// intermediate are fixed here, so each instantiation computes the same
// bits.
//
// The TU that instantiates this kernel must carry the exact-FP flags from
// cmake/rigexec_flags.cmake (enforced per target by
// tests/checkExactFpFragment.cmake), like every kernel-instantiating TU.
#ifndef RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H
#define RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H

#include "rigExecMath/constraintKernel.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/propertyMathKernel.h"
#include "rigExecMath/rbf.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <cmath>
#include <cstdint>

namespace rigExec {

/// The operation a frame measure performs (schema `rigExec:operation`).
enum class RigExecFrameMeasureOp {
    Distance,
    TranslateX,
    TranslateY,
    TranslateZ,
    Scale,
    Angle,
    Twist,
    Euler,
    Element
};

/// The authored inputs a RigExecFrameMeasure carries.
template <class M4, class V3> struct RigExecFrameMeasureKernelParams {
    RigExecFrameMeasureOp op = RigExecFrameMeasureOp::Distance;
    /// Scale row / twist axis / euler component: 0, 1, 2 for x, y, z.
    uint8_t axis = 0;
    /// Euler order, XYZ through ZYX in that order (constraintKernel.h's
    /// OrderIndices convention).
    uint8_t order = 0;
    uint8_t elementRow = 0;
    uint8_t elementColumn = 0;
    /// The source frame's measure point, transformed as a point.
    V3 sourcePoint{};
    /// The reference frame's measure point, transformed as a point when a
    /// reference frame is measured against.
    V3 referencePoint{};
};

namespace frameMeasureDetail {

/// The determinant the upper 3x3 of a reference frame must exceed in
/// magnitude to be inverted: at or below it the measure fails instead of
/// reading a GetInverse() of a singular frame.
inline constexpr double kSingularDeterminant = 1e-12;

inline constexpr double kDegreesPerRadian = 180.0 / 3.14159265358979323846;

template <class M4>
bool
AllElementsFinite(const M4 &m)
{
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(double(m[r][c]))) {
                return false;
            }
        }
    }
    return true;
}

template <class V3>
bool
AllComponentsFinite(const V3 &v)
{
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(double(v[i]))) {
            return false;
        }
    }
    return true;
}

/// The upper-left 3x3 determinant, every product in double.
template <class M4>
double
Determinant3Upper(const M4 &m)
{
    const double m00 = m[0][0], m01 = m[0][1], m02 = m[0][2], m10 = m[1][0],
                 m11 = m[1][1], m12 = m[1][2], m20 = m[2][0], m21 = m[2][1],
                 m22 = m[2][2];
    return m00 * (m11 * m22 - m12 * m21) - m01 * (m10 * m22 - m12 * m20) +
           m02 * (m10 * m21 - m11 * m20);
}

/// The row-vector point transform p * m, every product in double.
template <class M4, class V3>
void
TransformPoint(const M4 &m, const V3 &p, double out[3])
{
    for (int i = 0; i < 3; ++i) {
        double v = m[3][i];
        for (int j = 0; j < 3; ++j) {
            v += double(p[j]) * double(m[j][i]);
        }
        out[i] = v;
    }
}

/// The rotation of m's upper 3x3 as a unit quaternion, extracted in double.
template <class M4>
RrQuatd
RotationQuaternion(const M4 &m)
{
    const RrMat3T<double> linear(m[0][0], m[0][1], m[0][2], m[1][0], m[1][1],
                                 m[1][2], m[2][0], m[2][1], m[2][2]);
    return RrMat3ExtractUnitQuaternion<double>(linear);
}

/// The unit axis vector for measure axis \p axis (0, 1, 2).
inline RrVec3r
MeasureAxisVector(int axis)
{
    RrVec3r v(0.0, 0.0, 0.0);
    v[axis] = 1.0;
    return v;
}

} // namespace frameMeasureDetail

/// Measures \p source (and, when \p hasReference, \p reference) in double.
/// R = hasReference ? source * reference.GetInverse() : source, in the
/// row-vector convention. Returns the value and sets \p ok; \p ok = false
/// (a singular reference, a non-finite input, or an out-of-range operation
/// selector) fails the evaluation like a FloatMath non-finite.
template <class M4, class V3>
double
RigExecApplyFrameMeasureKernel(
    const M4 &source, const M4 &reference, bool hasReference,
    const RigExecFrameMeasureKernelParams<M4, V3> &params, bool *ok)
{
    if (ok) {
        *ok = false;
    }
    if (!frameMeasureDetail::AllElementsFinite(source) ||
        (hasReference && !frameMeasureDetail::AllElementsFinite(reference)) ||
        !frameMeasureDetail::AllComponentsFinite(params.sourcePoint) ||
        !frameMeasureDetail::AllComponentsFinite(params.referencePoint)) {
        return 0.0;
    }
    // The singularity gate runs before the inverse: a reference whose
    // upper 3x3 determinant is at or below the floor fails the evaluation
    // instead of feeding an undefined GetInverse() into the measure.
    M4 relative = source;
    if (hasReference) {
        const double determinant =
            frameMeasureDetail::Determinant3Upper(reference);
        if (!(std::abs(determinant) >
              frameMeasureDetail::kSingularDeterminant)) {
            return 0.0;
        }
        relative = RigExecMultiplyMatrixKernel(source, reference.GetInverse());
    }
    double value = 0.0;
    switch (params.op) {
    case RigExecFrameMeasureOp::Distance: {
        // Points transform as points: the row-vector product p * m. The
        // reference point transforms with the reference frame only when a
        // reference frame is measured against.
        double sourcePoint[3], referencePoint[3];
        frameMeasureDetail::TransformPoint(source, params.sourcePoint,
                                           sourcePoint);
        if (hasReference) {
            frameMeasureDetail::TransformPoint(reference, params.referencePoint,
                                               referencePoint);
        } else {
            for (int i = 0; i < 3; ++i) {
                referencePoint[i] = double(params.referencePoint[i]);
            }
        }
        const double dx = sourcePoint[0] - referencePoint[0];
        const double dy = sourcePoint[1] - referencePoint[1];
        const double dz = sourcePoint[2] - referencePoint[2];
        value = std::sqrt(dx * dx + dy * dy + dz * dz);
        break;
    }
    case RigExecFrameMeasureOp::TranslateX:
        value = relative[3][0];
        break;
    case RigExecFrameMeasureOp::TranslateY:
        value = relative[3][1];
        break;
    case RigExecFrameMeasureOp::TranslateZ:
        value = relative[3][2];
        break;
    case RigExecFrameMeasureOp::Scale:
        if (params.axis > 2) {
            return 0.0;
        }
        // The length of rotation row `axis` of R (rows 0-2, cols 0-2).
        {
            double sum = 0.0;
            for (int c = 0; c < 3; ++c) {
                const double element = relative[params.axis][c];
                sum += element * element;
            }
            value = std::sqrt(sum);
        }
        break;
    case RigExecFrameMeasureOp::Angle: {
        // The full rotation magnitude of R, in degrees, 0..180.
        const RrQuatd rotation =
            frameMeasureDetail::RotationQuaternion(relative);
        value = 2.0 * std::acos(std::min(1.0, std::abs(rotation.GetReal()))) *
                frameMeasureDetail::kDegreesPerRadian;
        break;
    }
    case RigExecFrameMeasureOp::Twist: {
        if (params.axis > 2) {
            return 0.0;
        }
        // The signed swing-twist component of R about `axis`, in degrees,
        // -180..180. The decomposition reuses RigExecRbfSwingTwist, whose
        // RrQuatr types are the runtime quaternion; the angle itself wraps
        // in double.
        const RrQuatd rotation =
            frameMeasureDetail::RotationQuaternion(relative);
        const RrVec3r axis = frameMeasureDetail::MeasureAxisVector(params.axis);
        RrQuatr swing, twist;
        RigExecRbfSwingTwist(RrQuatr(rotation), axis, &swing, &twist);
        const RrVec3r &imaginary = twist.GetImaginary();
        const double sine = imaginary[0] * axis[0] + imaginary[1] * axis[1] +
                            imaginary[2] * axis[2];
        double degrees = 2.0 * std::atan2(sine, twist.GetReal()) *
                         frameMeasureDetail::kDegreesPerRadian;
        // The twist angle is determined modulo a full turn; keep the
        // (-180, 180] representative.
        if (degrees > 180.0) {
            degrees -= 360.0;
        } else if (degrees <= -180.0) {
            degrees += 360.0;
        }
        value = degrees;
        break;
    }
    case RigExecFrameMeasureOp::Euler: {
        if (params.axis > 2) {
            return 0.0;
        }
        // Component `axis` of the Euler degrees of R in `order`, through
        // constraintKernel.h's EulerDegreesFromQuat.
        const RrQuatd rotation =
            frameMeasureDetail::RotationQuaternion(relative);
        const RrVec3r degrees =
            constraintDetail::EulerDegreesFromQuat<RrVec3f, RrVec3r>(
                RrQuatr(rotation), params.order);
        value = degrees[params.axis];
        break;
    }
    case RigExecFrameMeasureOp::Element:
        if (params.elementRow > 3 || params.elementColumn > 3) {
            return 0.0;
        }
        value = relative[params.elementRow][params.elementColumn];
        break;
    default:
        return 0.0;
    }
    if (!std::isfinite(value)) {
        return 0.0;
    }
    if (ok) {
        *ok = true;
    }
    return value;
}

} // namespace rigExec

#endif // RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H
