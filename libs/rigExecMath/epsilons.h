#ifndef RIGEXEC_MATH_EPSILONS_H
#define RIGEXEC_MATH_EPSILONS_H

#include "rigExecMath/real.h"

#include <type_traits>

namespace rigExec {

template <class Real>
constexpr Real
RigExecEpsilon(double doubleValue, float floatValue)
{
    if constexpr (std::is_same<Real, float>::value) {
        return floatValue;
    } else {
        return Real(doubleValue);
    }
}

inline constexpr RigExecReal kRigExecLengthEpsilon =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecMinLength =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr double kRrMinVectorLength = 1e-10;
inline constexpr RigExecReal kRigExecDivisionFloor =
    RigExecEpsilon<RigExecReal>(1e-30, 1e-30f);
inline constexpr RigExecReal kRigExecLengthSqEpsilon =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-12f);
inline constexpr RigExecReal kRigExecPlanarLengthSqEpsilon =
    RigExecEpsilon<RigExecReal>(1e-24, 1e-12f);
inline constexpr RigExecReal kRigExecCollapsedEdgeRatioSq =
    RigExecEpsilon<RigExecReal>(1e-24, 1e-12f);
inline constexpr RigExecReal kRigExecRayHitMinDistance =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);

inline constexpr RigExecReal kRigExecFrameEpsilonScale =
    RigExecEpsilon<RigExecReal>(1e-10, 0x1p-20f);
inline constexpr RigExecReal kRigExecRelativeLengthTolerance =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecSplineIkEpsilon =
    RigExecEpsilon<RigExecReal>(1e-10, 1e-6f);
inline constexpr RigExecScratch kRigExecArcLengthTolerance =
    RigExecScratch(1e-15);
inline constexpr RigExecScratch kRigExecCurveParamStepTolerance =
    RigExecScratch(1e-16);
inline constexpr RigExecReal kRigExecSkeleton2dLockReachTolerance =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-5f);
inline constexpr RigExecReal kRigExecBone2dPlanarTolerance =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-5f);

inline constexpr RigExecReal kRigExecWeightFrameSingularDeterminant =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecSingularMatrixDeterminant =
    RigExecEpsilon<RigExecReal>(1e-14, 1e-6f);
inline constexpr RigExecReal kRigExecHandednessDeterminant =
    RigExecEpsilon<RigExecReal>(1e-10, 1e-6f);
inline constexpr RigExecReal kRigExecRayTriangleDeterminant =
    RigExecEpsilon<RigExecReal>(1e-16, 1e-9f);
inline constexpr RigExecScratch kRigExecStretchSolveDeterminant =
    RigExecScratch(1e-18);
inline constexpr RigExecReal kRigExecIkFkJacobianDeterminant =
    RigExecEpsilon<RigExecReal>(1e-14, 1e-8f);
inline constexpr RigExecReal kRigExecSingularValueRatio =
    RigExecEpsilon<RigExecReal>(1e-14, 1e-6f);
inline constexpr double kRigExecMatrixFactorEpsilon = 1e-10;
inline constexpr RigExecReal kRigExecLuPivotFloor =
    RigExecEpsilon<RigExecReal>(1.0e-20, 1e-20f);
inline constexpr RigExecScratch RigExecRbfSingular = RigExecScratch(1.0e-12);

inline constexpr RigExecReal kRigExecScaleEpsilon =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecAngleEpsilon =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecAntiparallelTolerance =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecGimbalEpsilon =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr RigExecReal kRigExecSkeleton2dLimitSlack =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-4f);
inline constexpr RigExecReal kRigExecSkeleton2dBendSideEpsilon =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr RigExecReal kRigExecQuatNormEpsilon =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecSwingTwistNormEpsilon =
    RigExecEpsilon<RigExecReal>(1.0e-9, 1e-6f);
inline constexpr RigExecReal kRigExecFrameBlendTwistNormEpsilon =
    RigExecEpsilon<RigExecReal>(1e-15, 1e-6f);
inline constexpr RigExecReal RigExecDualQuatEpsilon =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr double kRigExecUnitAxisTolerance = 1e-10;
inline constexpr RigExecReal kRigExecUnitNormTolerance =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecAffineColumnTolerance =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecUnitScaleTolerance =
    RigExecEpsilon<RigExecReal>(1e-15, 0x1p-22f);
inline constexpr RigExecReal kRigExecScaleChangeTolerance =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr RigExecReal kRigExecSwitchValueTolerance =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);

inline constexpr RigExecReal kRigExecOrthogonalizeConvergence =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecIkFkMatchConvergence =
    RigExecEpsilon<RigExecReal>(1e-12, 1e-6f);
inline constexpr RigExecReal kRigExecSpaceMatchSettled =
    RigExecEpsilon<RigExecReal>(1e-9, 1e-6f);
inline constexpr RigExecScratch kRigExecJacobiOffDiagonal =
    RigExecScratch(1e-15);
inline constexpr RigExecScratch kRigExecJacobiElementSkip =
    RigExecScratch(1e-18);
inline constexpr RigExecReal kRigExecEigenvalueTieTolerance =
    RigExecEpsilon<RigExecReal>(1e-8, 1e-5f);

inline constexpr RigExecReal kRigExecRbfSameTranslation =
    RigExecEpsilon<RigExecReal>(1.0e-9, 1e-6f);
inline constexpr RigExecReal kRigExecRbfSampleMatchTolerance =
    RigExecEpsilon<RigExecReal>(1.0e-9, 1e-6f);

inline constexpr RigExecReal kRigExecBvhRelativeSlack =
    RigExecEpsilon<RigExecReal>(1e-15, 1e-15f);
inline constexpr RigExecReal kRigExecBvhAbsoluteSlack =
    RigExecEpsilon<RigExecReal>(1e-37, 1e-37f);

inline constexpr float kRigExecFloatLengthEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDenominatorEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDeterminantEpsilon = 1e-12f;
inline constexpr float kRigExecFloatLengthSqEpsilon = 1e-20f;
inline constexpr float kRigExecFloatNormalLengthEpsilon = 1e-20f;
inline constexpr float kRigExecFloatContactEpsilon = 1e-10f;
inline constexpr float kRigExecFloatWeightSumEpsilon = 1e-9f;

} // namespace rigExec

#endif
