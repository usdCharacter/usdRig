// The frame measure's arithmetic, USD-free: one number read from two frame
// matrices in the row-vector convention (a point p maps to p * M, and a
// frame's rows 0-2 are its axes and row 3 its origin). M4 needs only element
// access, m[r][c]. The operations and their order are fixed here, so every
// evaluator computes the same bits.
#ifndef RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H
#define RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rigExec {

/// What a frame measure returns (schema `rigExec:operation`).
enum class RigExecFrameMeasureOp : uint8_t {
    Distance,
    TranslateX,
    TranslateY,
    TranslateZ
};

inline constexpr RigExecFrameMeasureOp kRigExecFrameMeasureOpLast =
    RigExecFrameMeasureOp::TranslateZ;

/// A frame measure's uniform settings, read at compile.
struct RigExecFrameMeasureSettings {
    RigExecFrameMeasureOp op = RigExecFrameMeasureOp::Distance;
    /// Points in the source and reference frames' own coordinates.
    double sourcePoint[3] = {0.0, 0.0, 0.0};
    double referencePoint[3] = {0.0, 0.0, 0.0};
};

enum class RigExecFrameMeasureStatus : uint8_t {
    Ok,
    /// A translation's reference axes span no volume.
    SingularReference,
    NotFinite
};

/// \p point in \p frame's coordinates carried into the space \p frame is
/// expressed in. Affine: the fourth column is not read.
template <class M4>
void
RigExecFrameMeasurePoint(const M4 &frame, const double point[3], double out[3])
{
    for (size_t c = 0; c < 3; ++c) {
        out[c] = point[0] * frame[0][c] + point[1] * frame[1][c] +
                 point[2] * frame[2][c] + frame[3][c];
    }
}

inline double
RigExecFrameMeasureDet3(const double a[3], const double b[3], const double c[3])
{
    return a[0] * (b[1] * c[2] - b[2] * c[1]) -
           a[1] * (b[0] * c[2] - b[2] * c[0]) +
           a[2] * (b[0] * c[1] - b[1] * c[0]);
}

/// Distance: the length from \p referencePoint to \p sourcePoint, each
/// carried through its own frame. TranslateX/Y/Z: one coordinate of the
/// carried source point in \p reference's axes about its origin, less the
/// same coordinate of \p referencePoint; the coordinate is solved by
/// Cramer's rule, so an identity reference returns the carried point's
/// own component exactly. \p result is written only for Ok.
template <class M4>
RigExecFrameMeasureStatus
RigExecFrameMeasureKernel(RigExecFrameMeasureOp op, const M4 &source,
                          const M4 &reference, const double sourcePoint[3],
                          const double referencePoint[3], double *result)
{
    double p[3];
    RigExecFrameMeasurePoint(source, sourcePoint, p);
    double value = 0.0;
    if (op == RigExecFrameMeasureOp::Distance) {
        double q[3];
        RigExecFrameMeasurePoint(reference, referencePoint, q);
        const double d[3] = {p[0] - q[0], p[1] - q[1], p[2] - q[2]};
        value = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    } else {
        const size_t axis =
            size_t(op) - size_t(RigExecFrameMeasureOp::TranslateX);
        const double d[3] = {p[0] - reference[3][0], p[1] - reference[3][1],
                             p[2] - reference[3][2]};
        double rows[3][3];
        for (size_t r = 0; r < 3; ++r) {
            for (size_t c = 0; c < 3; ++c) {
                rows[r][c] = reference[r][c];
            }
        }
        const double det = RigExecFrameMeasureDet3(rows[0], rows[1], rows[2]);
        if (!std::isfinite(det)) {
            return RigExecFrameMeasureStatus::NotFinite;
        }
        if (det == 0.0) {
            return RigExecFrameMeasureStatus::SingularReference;
        }
        for (size_t c = 0; c < 3; ++c) {
            rows[axis][c] = d[c];
        }
        value = RigExecFrameMeasureDet3(rows[0], rows[1], rows[2]) / det -
                referencePoint[axis];
    }
    if (!std::isfinite(value)) {
        return RigExecFrameMeasureStatus::NotFinite;
    }
    *result = value;
    return RigExecFrameMeasureStatus::Ok;
}

} // namespace rigExec

#endif // RIGEXEC_MATH_FRAME_MEASURE_KERNEL_H
