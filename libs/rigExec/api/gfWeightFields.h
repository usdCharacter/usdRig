#ifndef RIGEXEC_API_GF_WEIGHT_FIELDS_H
#define RIGEXEC_API_GF_WEIGHT_FIELDS_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/weightFields.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3f.h"

#include <cstddef>
#include <vector>

namespace rigExec {

inline RigExecWeightPointView
RigExecWeightPoints(const GfVec3f *points, size_t count)
{
    return {RigExecAsRr(points), count};
}

inline RigExecWeightPointView
RigExecWeightPoints(const std::vector<GfVec3f> &points)
{
    return RigExecWeightPoints(points.data(), points.size());
}

inline float
RigExecSphereDistance(const GfVec3f &p)
{
    return RigExecSphereDistance(RigExecToRr(p));
}

inline float
RigExecPlaneDistance(const GfVec3f &p, int axis)
{
    return RigExecPlaneDistance(RigExecToRr(p), axis);
}

inline bool
RigExecPlaneWithinBounds(const GfVec3f &p, int axis,
                         const RigExecPlaneBounds &bounds)
{
    return RigExecPlaneWithinBounds(RigExecToRr(p), axis, bounds);
}

inline float
RigExecCurveDistance(const GfVec3f &p, const GfVec3f *curvePoints, size_t count)
{
    return RigExecCurveDistance(RigExecToRr(p), RigExecAsRr(curvePoints),
                                count);
}

inline float
RigExecSegmentDistance(const GfVec3f &p, const GfVec3f &a, const GfVec3f &b)
{
    return RigExecSegmentDistance(RigExecToRr(p), RigExecToRr(a),
                                  RigExecToRr(b));
}

inline void
RigExecSphereWeightField(RigExecWeightPointView points,
                         const GfMatrix4d &worldToLocal,
                         const RigExecFalloffParams &params,
                         std::vector<float> *weights,
                         const GfVec3f &positiveScales = GfVec3f(1.0f),
                         const GfVec3f &negativeScales = GfVec3f(1.0f),
                         const RigExecRangeRunner *ranges = nullptr)
{
    RigExecSphereWeightField(points, RigExecToRr(worldToLocal), params, weights,
                             RigExecToRr(positiveScales),
                             RigExecToRr(negativeScales), ranges);
}

inline void
RigExecPlaneWeightField(RigExecWeightPointView points,
                        const GfMatrix4d &worldToLocal, int axis,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        const RigExecPlaneBounds *bounds = nullptr,
                        const RigExecRangeRunner *ranges = nullptr)
{
    RigExecPlaneWeightField(points, RigExecToRr(worldToLocal), axis, params,
                            weights, bounds, ranges);
}

inline void
RigExecCurveWeightField(RigExecWeightPointView points,
                        RigExecWeightPointView curvePoints,
                        const GfMatrix4d &worldToLocal,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        std::vector<RrVec3f> *localCurve,
                        const RigExecRangeRunner *ranges = nullptr)
{
    RigExecCurveWeightField(points, curvePoints, RigExecToRr(worldToLocal),
                            params, weights, localCurve, ranges);
}

inline void
RigExecSphereWeightField(const std::vector<GfVec3f> &points,
                         const GfMatrix4d &worldToLocal,
                         const RigExecFalloffParams &params,
                         std::vector<float> *weights,
                         const GfVec3f &positiveScales = GfVec3f(1.0f),
                         const GfVec3f &negativeScales = GfVec3f(1.0f))
{
    RigExecSphereWeightField(
        RigExecWeightPoints(points), RigExecToRr(worldToLocal), params, weights,
        RigExecToRr(positiveScales), RigExecToRr(negativeScales));
}

inline void
RigExecPlaneWeightField(const std::vector<GfVec3f> &points,
                        const GfMatrix4d &worldToLocal, int axis,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights,
                        const RigExecPlaneBounds *bounds = nullptr)
{
    RigExecPlaneWeightField(RigExecWeightPoints(points),
                            RigExecToRr(worldToLocal), axis, params, weights,
                            bounds);
}

inline void
RigExecCurveWeightField(const std::vector<GfVec3f> &points,
                        const std::vector<GfVec3f> &curvePoints,
                        const GfMatrix4d &worldToLocal,
                        const RigExecFalloffParams &params,
                        std::vector<float> *weights)
{
    std::vector<RrVec3f> localCurve;
    RigExecCurveWeightField(
        RigExecWeightPoints(points), RigExecWeightPoints(curvePoints),
        RigExecToRr(worldToLocal), params, weights, &localCurve);
}

} // namespace rigExec

#endif
