#ifndef RIGEXEC_MATH_EPSILONS_H
#define RIGEXEC_MATH_EPSILONS_H

namespace rigExec {

inline constexpr double kRigExecLengthEpsilon = 1e-12;
inline constexpr double kRigExecMinLength = 1e-9;
inline constexpr double kRrMinVectorLength = 1e-10;
inline constexpr double kRigExecDivisionFloor = 1e-30;
inline constexpr double kRigExecLengthSqEpsilon = 1e-12;
inline constexpr double kRigExecPlanarLengthSqEpsilon = 1e-24;
inline constexpr double kRigExecCollapsedEdgeRatioSq = 1e-24;
inline constexpr double kRigExecRayHitMinDistance = 1e-9;

inline constexpr double kRigExecFrameEpsilonScale = 1e-10;
inline constexpr double kRigExecRelativeLengthTolerance = 1e-12;
inline constexpr double kRigExecSplineIkEpsilon = 1e-10;
inline constexpr double kRigExecArcLengthTolerance = 1e-15;
inline constexpr double kRigExecCurveParamStepTolerance = 1e-16;
inline constexpr double kRigExecSkeleton2dLockReachTolerance = 1e-9;
inline constexpr double kRigExecBone2dPlanarTolerance = 1e-9;

inline constexpr double kRigExecWeightFrameSingularDeterminant = 1e-12;
inline constexpr double kRigExecSingularMatrixDeterminant = 1e-14;
inline constexpr double kRigExecHandednessDeterminant = 1e-10;
inline constexpr double kRigExecRayTriangleDeterminant = 1e-16;
inline constexpr double kRigExecStretchSolveDeterminant = 1e-18;
inline constexpr double kRigExecIkFkJacobianDeterminant = 1e-14;
inline constexpr double kRigExecSingularValueRatio = 1e-14;
inline constexpr double kRigExecMatrixFactorEpsilon = 1e-10;
inline constexpr double kRigExecLuPivotFloor = 1.0e-20;
inline constexpr double RigExecRbfSingular = 1.0e-12;

inline constexpr double kRigExecScaleEpsilon = 1e-12;
inline constexpr double kRigExecAngleEpsilon = 1e-12;
inline constexpr double kRigExecAntiparallelTolerance = 1e-12;
inline constexpr double kRigExecGimbalEpsilon = 1e-9;
inline constexpr double kRigExecSkeleton2dLimitSlack = 1e-9;
inline constexpr double kRigExecSkeleton2dBendSideEpsilon = 1e-9;
inline constexpr double kRigExecQuatNormEpsilon = 1e-12;
inline constexpr double kRigExecSwingTwistNormEpsilon = 1.0e-9;
inline constexpr double kRigExecFrameBlendTwistNormEpsilon = 1e-15;
inline constexpr double RigExecDualQuatEpsilon = 1e-9;
inline constexpr double kRigExecUnitAxisTolerance = 1e-10;
inline constexpr double kRigExecUnitNormTolerance = 1e-12;
inline constexpr double kRigExecAffineColumnTolerance = 1e-12;
inline constexpr double kRigExecUnitScaleTolerance = 1e-15;
inline constexpr double kRigExecScaleChangeTolerance = 1e-9;
inline constexpr double kRigExecSwitchValueTolerance = 1e-9;

inline constexpr double kRigExecOrthogonalizeConvergence = 1e-12;
inline constexpr double kRigExecIkFkMatchConvergence = 1e-12;
inline constexpr double kRigExecSpaceMatchSettled = 1e-9;
inline constexpr double kRigExecJacobiOffDiagonal = 1e-15;
inline constexpr double kRigExecJacobiElementSkip = 1e-18;
inline constexpr double kRigExecEigenvalueTieTolerance = 1e-8;

inline constexpr double kRigExecRbfSameTranslation = 1.0e-9;
inline constexpr double kRigExecRbfSampleMatchTolerance = 1.0e-9;

inline constexpr double kRigExecBvhRelativeSlack = 1e-15;
inline constexpr double kRigExecBvhAbsoluteSlack = 1e-37;

inline constexpr float kRigExecFloatLengthEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDenominatorEpsilon = 1e-12f;
inline constexpr float kRigExecFloatDeterminantEpsilon = 1e-12f;
inline constexpr float kRigExecFloatLengthSqEpsilon = 1e-20f;
inline constexpr float kRigExecFloatNormalLengthEpsilon = 1e-20f;
inline constexpr float kRigExecFloatContactEpsilon = 1e-10f;
inline constexpr float kRigExecFloatWeightSumEpsilon = 1e-9f;

} // namespace rigExec

#endif
