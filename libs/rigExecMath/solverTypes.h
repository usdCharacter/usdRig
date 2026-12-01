#ifndef RIGEXEC_MATH_SOLVER_TYPES_H
#define RIGEXEC_MATH_SOLVER_TYPES_H

#include "rigExecMath/limbStretchKernel.h"
#include "rigExecMath/pointFrame.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/skinKernel.h"

#include <array>
#include <cstddef>
#include <optional>
#include <string>

namespace rigExec {

template <class Vec3> struct RigExecFkChainElementT {
    std::array<Vec3, 4> restPoints;
    std::array<Vec3, 4> posePoints;
    std::array<Vec3, 4> outRestPoints;
    bool hasOutRest = false;
    int parentIndex = -1;
};

template <class Mat4> struct RigExecTwoBoneIkParamsT {
    double upperLength = 1.0;
    double lowerLength = 1.0;
    double stretch = 1.0;
    double softness = 0.0;
    double preferredBendRadians = 0.0;
    bool softDistancePolicy = false;
    RigExecLimbStretch limb;
    double twistRadians = 0.0;
    bool scaleSegments = false;
    Mat4 space = Mat4(1.0);
};

template <class Mat4> struct RigExecSkinLayoutT {
    const Mat4 *transforms = nullptr;
    size_t transformCount = 0;
    const int *indices = nullptr;
    const float *weights = nullptr;
    size_t indexCount = 0;
    size_t elementSize = 0;
    size_t pointCount = 0;

    const Mat4 &Transform(size_t point, size_t slot) const
    {
        return transforms[indices[point * elementSize + slot]];
    }
    float Weight(size_t point, size_t slot) const
    {
        return weights[point * elementSize + slot];
    }

    bool Validate(std::string *error = nullptr) const
    {
        return RigExecValidateSkinLayoutKernel(*this, error);
    }
};

enum class RigExecEulerOrder { XYZ, XZY, YXZ, YZX, ZXY, ZYX };

struct RigExecConstraintAxisMask {
    bool x = true;
    bool y = true;
    bool z = true;
};

template <class Frame, class Vec3> struct RigExecConstraintSourceT {
    Frame frame;
    double normalizedWeight = 1.0;
    Vec3 translationOffset{0.0, 0.0, 0.0};
    Vec3 rotationOffsetDegrees{0.0, 0.0, 0.0};
};

template <class Vec3> struct RigExecPositionConstraintParamsT {
    Vec3 offset{0.0, 0.0, 0.0};
    RigExecConstraintAxisMask affect;
    double weight = 1.0;
};

template <class Vec3, class Mat4> struct RigExecRotationConstraintParamsT {
    Vec3 offsetDegrees{0.0, 0.0, 0.0};
    RigExecConstraintAxisMask affect;
    RigExecEulerOrder rotationOrder = RigExecEulerOrder::XYZ;
    double weight = 1.0;
    const Mat4 *carry = nullptr;
};

template <class Vec3> struct RigExecScaleConstraintParamsT {
    Vec3 offset{0.0, 0.0, 0.0};
    RigExecConstraintAxisMask affect;
    double weight = 1.0;
    bool blendShear = false;
};

template <class Mat4> struct RigExecParentConstraintParamsT {
    RigExecConstraintAxisMask translationAxes;
    RigExecConstraintAxisMask rotationAxes;
    RigExecConstraintAxisMask scaleAxes{false, false, false};
    RigExecEulerOrder rotationOrder = RigExecEulerOrder::XYZ;
    double weight = 1.0;
    bool blendShear = false;
    const Mat4 *carry = nullptr;
};

template <class Vec3> struct RigExecAimConstraintParamsT {
    Vec3 localAimVector{1.0, 0.0, 0.0};
    Vec3 localUpVector{0.0, 1.0, 0.0};
    std::optional<Vec3> worldUpDirection;
    bool preserveInputUp = true;
    Vec3 rotationOffsetDegrees{0.0, 0.0, 0.0};
    RigExecConstraintAxisMask affectRotation;
    RigExecEulerOrder rotationOrder = RigExecEulerOrder::XYZ;
    double weight = 1.0;
};

using RrFkChainElement = RigExecFkChainElementT<RrVec3d>;
using RrTwoBoneIkParams = RigExecTwoBoneIkParamsT<RrMat4d>;
using RrSkinLayout = RigExecSkinLayoutT<RrMat4d>;
using RrConstraintSource = RigExecConstraintSourceT<RrPointFrame, RrVec3d>;
using RrPositionConstraintParams = RigExecPositionConstraintParamsT<RrVec3d>;
using RrRotationConstraintParams =
    RigExecRotationConstraintParamsT<RrVec3d, RrMat4d>;
using RrScaleConstraintParams = RigExecScaleConstraintParamsT<RrVec3d>;
using RrParentConstraintParams = RigExecParentConstraintParamsT<RrMat4d>;
using RrAimConstraintParams = RigExecAimConstraintParamsT<RrVec3d>;

} // namespace rigExec

#endif
