// RigExec volumetric weight-field kernels implementation.
#include "rigExecMath/realMath.h"
#include "weightFields.h"
#include "spatialAccel.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rigExec {

void
RigExecFillFalloffLut(RigExecFalloffProfile profile, size_t count,
                      std::vector<float> *out)
{
    if (count < 2) {
        out->clear();
        return;
    }
    out->resize(count);
    std::vector<float> &lut = *out;
    for (size_t i = 0; i < count; ++i) {
        const float r = float(i) / float(count - 1);
        switch (profile) {
        case RigExecFalloffProfile::Linear:
            lut[i] = r;
            break;
        case RigExecFalloffProfile::Smooth:
            lut[i] = r * r * (3.0f - 2.0f * r);
            break;
        case RigExecFalloffProfile::EaseIn:
            lut[i] = r * r;
            break;
        case RigExecFalloffProfile::EaseOut:
            lut[i] = 1.0f - (1.0f - r) * (1.0f - r);
            break;
        case RigExecFalloffProfile::Constant:
            lut[i] = r > 0.0f ? 1.0f : 0.0f;
            break;
        }
    }
}

std::vector<float>
RigExecBuildFalloffLut(RigExecFalloffProfile profile, size_t count)
{
    std::vector<float> lut;
    RigExecFillFalloffLut(profile, count, &lut);
    return lut;
}

float
RigExecSampleFalloffLut(const std::vector<float> &curve, float r)
{
    return RigExecSampleFalloffLut(curve.data(), curve.size(), r);
}

float
RigExecSampleFalloffLut(const float *curve, size_t count, float r)
{
    return RigExecSampleFalloffLutKernel(curve, count, r);
}

namespace {

RigExecFalloffKernelParams
_KernelParams(const RigExecFalloffParams &p)
{
    RigExecFalloffKernelParams k;
    k.falloffMin = p.falloffMin;
    k.falloffMax = p.falloffMax;
    k.invert = p.invert;
    k.strength = p.strength;
    k.curve = p.curveData ? p.curveData : p.curve.data();
    k.curveCount = p.curveData ? p.curveCount : p.curve.size();
    return k;
}

} // namespace

float
RigExecEvaluateFalloff(float distance, const RigExecFalloffParams &p)
{
    return RigExecEvaluateFalloffKernel(distance, _KernelParams(p));
}

float
RigExecSphereDistance(const RrVec3f &p)
{
    return p.GetLength();
}

float
RigExecPlaneDistance(const RrVec3f &p, int axis)
{
    if (axis < 0 || axis > 2) {
        return 0.0f;
    }
    return p[axis];
}

bool
RigExecPlaneWithinBounds(const RrVec3f &p, int axis,
                         const RigExecPlaneBounds &bounds)
{
    return RigExecPlaneWithinBoundsKernel(p, axis, bounds.extentU,
                                          bounds.extentV);
}

float
RigExecSegmentDistance(const RrVec3f &p, const RrVec3f &a, const RrVec3f &b)
{
    return RigExecSegmentDistanceKernel(p, a, b);
}

float
RigExecCurveDistance(const RrVec3f &p, const RrVec3f *curvePoints, size_t count)
{
    return RigExecCurveDistanceKernel(p, curvePoints, count);
}

namespace {

inline RrVec3f
_ToLocal(const RrMat4r &worldToLocal, const RrVec3f &p)
{
    return RigExecWeightToLocal<RrVec3f, RrVec3r>(worldToLocal, p);
}

constexpr size_t kRigExecFieldGrain = 1024;

} // namespace

void
RigExecSphereWeightField(const std::vector<RrVec3f> &points,
                         const RrMat4r &matrix,
                         const RigExecFalloffParams &params,
                         std::vector<float> *weights, const RrVec3f &positive,
                         const RrVec3f &negative)
{
    RigExecSphereWeightField({points.data(), points.size()}, matrix, params,
                             weights, positive, negative);
}
void
RigExecPlaneWeightField(const std::vector<RrVec3f> &points,
                        const RrMat4r &matrix, int axis,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        const RigExecPlaneBounds *bounds)
{
    RigExecPlaneWeightField({points.data(), points.size()}, matrix, axis,
                            params, weights, bounds);
}
void
RigExecCurveWeightField(const std::vector<RrVec3f> &points,
                        const std::vector<RrVec3f> &curve,
                        const RrMat4r &matrix,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights)
{
    std::vector<RrVec3f> localCurve;
    RigExecCurveWeightField({points.data(), points.size()},
                            {curve.data(), curve.size()}, matrix, params,
                            weights, &localCurve);
}

void
RigExecSphereWeightField(RigExecWeightPointView points,
                         const RrMat4r &worldToLocal,
                         const RigExecFalloffParams &params,
                         std::vector<float> *weights,
                         const RrVec3f &positiveScales,
                         const RrVec3f &negativeScales,
                         const RigExecRangeRunner *ranges)
{
    weights->resize(points.count);
    float *const out = weights->data();
    const RigExecFalloffKernelParams k = _KernelParams(params);
    RigExecRunRanges(ranges, points.count, kRigExecFieldGrain,
                     [&](size_t begin, size_t end) {
                         RigExecSphereWeightFieldKernel<RrVec3f, RrVec3r>(
                             points.data, begin, end, worldToLocal, k,
                             positiveScales, negativeScales, out);
                     });
}

void
RigExecPlaneWeightField(RigExecWeightPointView points,
                        const RrMat4r &worldToLocal, int axis,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        const RigExecPlaneBounds *bounds,
                        const RigExecRangeRunner *ranges)
{
    weights->resize(points.count);
    float *const out = weights->data();
    const RigExecFalloffKernelParams k = _KernelParams(params);
    RigExecRunRanges(ranges, points.count, kRigExecFieldGrain,
                     [&](size_t begin, size_t end) {
                         RigExecPlaneWeightFieldKernel<RrVec3f, RrVec3r>(
                             points.data, begin, end, worldToLocal, axis, k,
                             bounds != nullptr, bounds ? bounds->extentU : 0.0f,
                             bounds ? bounds->extentV : 0.0f, out);
                     });
}

void
RigExecCurveWeightField(RigExecWeightPointView points,
                        RigExecWeightPointView curvePoints,
                        const RrMat4r &worldToLocal,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        std::vector<RrVec3f> *curveScratch,
                        const RigExecRangeRunner *ranges)
{
    weights->resize(points.count);
    if (curvePoints.count == 0) {
        std::fill(weights->begin(), weights->end(), 0.0f);
        return;
    }
    auto &localCurve = *curveScratch;
    localCurve.resize(curvePoints.count);
    for (size_t k = 0; k < curvePoints.count; ++k) {
        localCurve[k] = _ToLocal(worldToLocal, curvePoints.data[k]);
    }
    if (localCurve.size() - 1 >= kRigExecBvhMinSegments &&
        points.count >= kRigExecBvhMinQueries) {
        RigExecSegmentBvh<RrVec3f> bvh;
        if (bvh.Build(localCurve.data(), localCurve.size())) {
            float *const out = weights->data();
            const RigExecFalloffKernelParams k = _KernelParams(params);
            RigExecRunRanges(
                ranges, points.count, kRigExecFieldGrain,
                [&](size_t begin, size_t end) {
                    RigExecCurveWeightFieldKernel<RrVec3f, RrVec3r>(
                        points.data, begin, end, worldToLocal, k,
                        [&](const RrVec3f &local) {
                            return bvh.QueryNearest(local, localCurve.data(),
                                                    RigExecSegmentDistance);
                        },
                        out);
                });
            return;
        }
    }
    float *const out = weights->data();
    const RigExecFalloffKernelParams k = _KernelParams(params);
    RigExecRunRanges(ranges, points.count, kRigExecFieldGrain,
                     [&](size_t begin, size_t end) {
                         RigExecCurveWeightFieldKernel<RrVec3f, RrVec3r>(
                             points.data, begin, end, worldToLocal, k,
                             [&](const RrVec3f &local) {
                                 return RigExecCurveDistanceKernel(
                                     local, localCurve.data(),
                                     localCurve.size());
                             },
                             out);
                     });
}

bool
RigExecCombineWeightFields(RigExecWeightCombine mode,
                           const std::vector<std::vector<float>> &inputs,
                           size_t elementCount, std::vector<float> *out)
{
    return RigExecCombineWeightFieldsStreamed(
        mode, inputs.size(), elementCount,
        [&](size_t k, const float **data, size_t *size) {
            *data = inputs[k].data();
            *size = inputs[k].size();
            return true;
        },
        out);
}

} // namespace rigExec
