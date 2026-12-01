#ifndef RIGEXEC_MATH_EPSILONS_H
#define RIGEXEC_MATH_EPSILONS_H

#include "rigExecMath/real.h"
namespace rigExec {

inline constexpr RigExecReal kRigExecLengthEpsilon = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecMinLength = RigExecReal(1e-9);
inline constexpr double kRrMinVectorLength = 1e-10;
inline constexpr RigExecReal kRigExecDivisionFloor = RigExecReal(1e-30);
inline constexpr RigExecReal kRigExecLengthSqEpsilon = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecPlanarLengthSqEpsilon = RigExecReal(1e-24);
inline constexpr RigExecReal kRigExecCollapsedEdgeRatioSq = RigExecReal(1e-24);
inline constexpr RigExecReal kRigExecRayHitMinDistance = RigExecReal(1e-9);

inline constexpr RigExecReal kRigExecFrameEpsilonScale = RigExecReal(1e-10);
inline constexpr RigExecReal kRigExecRelativeLengthTolerance =
    RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecSplineIkEpsilon = RigExecReal(1e-10);
inline constexpr RigExecScratch kRigExecArcLengthTolerance =
    RigExecScratch(1e-15);
inline constexpr RigExecScratch kRigExecCurveParamStepTolerance =
    RigExecScratch(1e-16);
inline constexpr RigExecReal kRigExecSkeleton2dLockReachTolerance =
    RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecBone2dPlanarTolerance = RigExecReal(1e-9);

inline constexpr RigExecReal kRigExecWeightFrameSingularDeterminant =
    RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecSingularMatrixDeterminant =
    RigExecReal(1e-14);
inline constexpr RigExecReal kRigExecHandednessDeterminant = RigExecReal(1e-10);
inline constexpr RigExecReal kRigExecRayTriangleDeterminant =
    RigExecReal(1e-16);
inline constexpr RigExecReal kRigExecStretchSolveDeterminant =
    RigExecReal(1e-18);
inline constexpr RigExecReal kRigExecIkFkJacobianDeterminant =
    RigExecReal(1e-14);
inline constexpr RigExecReal kRigExecSingularValueRatio = RigExecReal(1e-14);
inline constexpr double kRigExecMatrixFactorEpsilon = RigExecReal(1e-10);
inline constexpr RigExecReal kRigExecLuPivotFloor = RigExecReal(1.0e-20);
inline constexpr RigExecReal RigExecRbfSingular = RigExecReal(1.0e-12);

inline constexpr RigExecReal kRigExecScaleEpsilon = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecAngleEpsilon = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecAntiparallelTolerance = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecGimbalEpsilon = RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecSkeleton2dLimitSlack = RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecSkeleton2dBendSideEpsilon =
    RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecQuatNormEpsilon = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecSwingTwistNormEpsilon =
    RigExecReal(1.0e-9);
inline constexpr RigExecReal kRigExecFrameBlendTwistNormEpsilon =
    RigExecReal(1e-15);
inline constexpr RigExecReal RigExecDualQuatEpsilon = RigExecReal(1e-9);
inline constexpr double kRigExecUnitAxisTolerance = 1e-10;
inline constexpr RigExecReal kRigExecUnitNormTolerance = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecAffineColumnTolerance = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecUnitScaleTolerance = RigExecReal(1e-15);
inline constexpr RigExecReal kRigExecScaleChangeTolerance = RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecSwitchValueTolerance = RigExecReal(1e-9);

inline constexpr RigExecReal kRigExecOrthogonalizeConvergence =
    RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecIkFkMatchConvergence = RigExecReal(1e-12);
inline constexpr RigExecReal kRigExecSpaceMatchSettled = RigExecReal(1e-9);
inline constexpr RigExecReal kRigExecJacobiOffDiagonal = RigExecReal(1e-15);
inline constexpr RigExecReal kRigExecJacobiElementSkip = RigExecReal(1e-18);
inline constexpr RigExecReal kRigExecEigenvalueTieTolerance = RigExecReal(1e-8);

inline constexpr RigExecReal kRigExecRbfSameTranslation = RigExecReal(1.0e-9);
inline constexpr RigExecReal kRigExecRbfSampleMatchTolerance =
    RigExecReal(1.0e-9);

inline constexpr RigExecReal kRigExecBvhRelativeSlack = RigExecReal(1e-15);
inline constexpr RigExecReal kRigExecBvhAbsoluteSlack = RigExecReal(1e-37);

inline constexpr float kRigExecFloatLengthEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDenominatorEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDeterminantEpsilon = 1e-12f;
inline constexpr float kRigExecFloatLengthSqEpsilon = 1e-20f;
inline constexpr float kRigExecFloatNormalLengthEpsilon = 1e-20f;
inline constexpr float kRigExecFloatContactEpsilon = 1e-10f;
inline constexpr float kRigExecFloatWeightSumEpsilon = 1e-9f;

} // namespace rigExec

#endif
