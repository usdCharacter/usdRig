// RigExec volumetric weight-field kernels.
// Pure, deterministic CPU kernels that turn a point set plus a placed
// volume into a scalar weight field. Everything here is expressed in the
// VOLUME's local space: callers hand in the world-to-volume matrix and the
// kernel transforms as it goes, so a non-uniform volume transform gives
// ellipsoidal (sphere) or sheared (plane, curve) iso-surfaces for free
// rather than needing a separate radius-per-axis authoring surface.
#ifndef RIGEXEC_MATH_WEIGHT_FIELDS_H
#define RIGEXEC_MATH_WEIGHT_FIELDS_H

#include "rigExecSchema/schemaNames.h"
#include "pointFrame.h"
#include "rangeRunner.h"
#include "weightFieldKernel.h"

#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <cstddef>
#include <vector>

namespace rigExec {

enum class RigExecFalloffProfile {
    Linear,
    Smooth,
    EaseIn,
    EaseOut,
    Constant,
};

constexpr size_t RigExecFalloffLutSize = 257;

std::vector<float> RigExecBuildFalloffLut(RigExecFalloffProfile profile,
                                          size_t count = RigExecFalloffLutSize);
/// The same into \p out, reusing its memory.
void RigExecFillFalloffLut(RigExecFalloffProfile profile, size_t count,
                           std::vector<float> *out);

struct RigExecWeightPointView {
    const RrVec3f *data = nullptr;
    size_t count = 0;
};

struct RigExecFalloffParams {
    float falloffMin = 0.0f;
    float falloffMax = 1.0f;
    float invert = 0.0f;
    float strength = 1.0f;
    std::vector<float> curve;
    const float *curveData = nullptr;
    size_t curveCount = 0;
};

float RigExecEvaluateFalloff(float distance, const RigExecFalloffParams &p);

float RigExecSampleFalloffLut(const std::vector<float> &curve, float r);
float RigExecSampleFalloffLut(const float *curve, size_t count, float r);

float RigExecSphereDistance(const RrVec3f &p);

float RigExecPlaneDistance(const RrVec3f &p, int axis);

struct RigExecPlaneBounds {
    float extentU = 1.0f;
    float extentV = 1.0f;
};

bool RigExecPlaneWithinBounds(const RrVec3f &p, int axis,
                              const RigExecPlaneBounds &bounds);

float RigExecCurveDistance(const RrVec3f &p, const RrVec3f *curvePoints,
                           size_t count);

float RigExecSegmentDistance(const RrVec3f &p, const RrVec3f &a,
                             const RrVec3f &b);

void RigExecSphereWeightField(const std::vector<RrVec3f> &points,
                              const RrMat4r &worldToLocal,
                              const RigExecFalloffParams &params,
                              std::vector<float> *weights,
                              const RrVec3f &positiveScales = RrVec3f(1.0f),
                              const RrVec3f &negativeScales = RrVec3f(1.0f));

void RigExecPlaneWeightField(const std::vector<RrVec3f> &points,
                             const RrMat4r &worldToLocal, int axis,
                             const RigExecFalloffParams &params,
                             std::vector<float> *weights,
                             const RigExecPlaneBounds *bounds = nullptr);

void RigExecCurveWeightField(const std::vector<RrVec3f> &points,
                             const std::vector<RrVec3f> &curvePoints,
                             const RrMat4r &worldToLocal,
                             const RigExecFalloffParams &params,
                             std::vector<float> *weights);

void RigExecSphereWeightField(RigExecWeightPointView points, const RrMat4r &,
                              const RigExecFalloffParams &,
                              std::vector<float> *,
                              const RrVec3f &positiveScales = RrVec3f(1.0f),
                              const RrVec3f &negativeScales = RrVec3f(1.0f),
                              const RigExecRangeRunner *ranges = nullptr);
void RigExecPlaneWeightField(RigExecWeightPointView points, const RrMat4r &,
                             int axis, const RigExecFalloffParams &,
                             std::vector<float> *,
                             const RigExecPlaneBounds *bounds = nullptr,
                             const RigExecRangeRunner *ranges = nullptr);
void RigExecCurveWeightField(RigExecWeightPointView points,
                             RigExecWeightPointView curvePoints,
                             const RrMat4r &, const RigExecFalloffParams &,
                             std::vector<float> *,
                             std::vector<RrVec3f> *localCurve,
                             const RigExecRangeRunner *ranges = nullptr);

bool RigExecCombineWeightFields(RigExecWeightCombine mode,
                                const std::vector<std::vector<float>> &inputs,
                                size_t elementCount, std::vector<float> *out);

} // namespace rigExec

#endif
