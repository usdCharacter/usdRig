#ifndef RIGEXEC_TESTS_GF_GEOMETRY_H
#define RIGEXEC_TESTS_GF_GEOMETRY_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/geometryKernels.h"

#include <algorithm>
#include <initializer_list>
#include <vector>

namespace rigExec {

inline std::vector<RrVec3f>
RigExecTestRr(const std::vector<GfVec3f> &points)
{
    return RigExecRrPoints(points);
}

inline std::vector<GfVec3f>
RigExecTestGf(const std::vector<RrVec3f> &points)
{
    std::vector<GfVec3f> out(points.size());
    std::copy(points.begin(), points.end(), RigExecAsRr(out.data()));
    return out;
}

template <class Apply>
void
RigExecTestInGf(std::vector<GfVec3f> *points, Apply apply)
{
    std::vector<RrVec3f> rr = RigExecTestRr(*points);
    apply(&rr);
    *points = RigExecTestGf(rr);
}

inline double
RigExecBoundVolume(const GfVec3f *points, size_t count)
{
    return RigExecBoundVolume(RigExecAsRr(points), count);
}

inline void
RigExecApplyVolumeCorrect(std::vector<GfVec3f> *points, double referenceVolume,
                          double strength)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyVolumeCorrect(rr, RigExecToReal(referenceVolume),
                                  RigExecToReal(strength));
    });
}

inline void
RigExecApplyLaplacianSmooth(std::vector<GfVec3f> *points,
                            const std::vector<int> &faceVertexCounts,
                            const std::vector<int> &faceVertexIndices,
                            double strength, const GfVec3f *source = nullptr,
                            size_t sourceCount = 0)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyLaplacianSmooth(rr, faceVertexCounts, faceVertexIndices,
                                    RigExecToReal(strength),
                                    RigExecAsRr(source), sourceCount);
    });
}

inline void
RigExecApplyLaplacianSmooth(std::vector<GfVec3f> *points,
                            const int *faceVertexCounts,
                            size_t faceVertexCountsSize,
                            const int *faceVertexIndices,
                            size_t faceVertexIndicesSize, double strength,
                            const GfVec3f *source = nullptr,
                            size_t sourceCount = 0)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyLaplacianSmooth(rr, faceVertexCounts, faceVertexCountsSize,
                                    faceVertexIndices, faceVertexIndicesSize,
                                    RigExecToReal(strength),
                                    RigExecAsRr(source), sourceCount);
    });
}

inline void
RigExecApplyLaplacianSmoothWithAdjacency(std::vector<GfVec3f> *points,
                                         const RigExecMeshAdjacency &adjacency,
                                         double strength,
                                         const GfVec3f *source = nullptr,
                                         size_t sourceCount = 0)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyLaplacianSmoothWithAdjacency(
            rr, adjacency, RigExecToReal(strength), RigExecAsRr(source),
            sourceCount);
    });
}

inline bool
RigExecApplyDeltaMush(std::vector<GfVec3f> *points,
                      const std::vector<GfVec3f> &rest,
                      const std::vector<int> &counts,
                      const std::vector<int> &indices, int iterations = 10,
                      double step = 0.5, bool pinBorders = true,
                      double distanceWeight = 0.0, double displacement = 1.0,
                      const RigExecDeltaMushSettings &settings = {},
                      const GfMatrix4d &computationToTarget = GfMatrix4d(1),
                      const RigExecDeltaMushRest *restData = nullptr)
{
    bool ok = false;
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        ok = RigExecApplyDeltaMush(rr, RigExecTestRr(rest), counts, indices,
                                   iterations, RigExecToReal(step), pinBorders,
                                   RigExecToReal(distanceWeight),
                                   RigExecToReal(displacement), settings,
                                   RigExecToRr(computationToTarget), restData);
    });
    return ok;
}

inline bool
RigExecApplyWrinkle(std::vector<GfVec3f> *points,
                    const std::vector<GfVec3f> &rest,
                    const std::vector<int> &counts,
                    const std::vector<int> &indices,
                    const RigExecWrinkleSettings &settings = {},
                    const RigExecWrinkleMesh *topology = nullptr)
{
    bool ok = false;
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        ok = RigExecApplyWrinkle(rr, RigExecTestRr(rest), counts, indices,
                                 settings, topology);
    });
    return ok;
}

inline GfMatrix4d
RigExecPartialTransform(const GfMatrix4d &transform, double weight)
{
    return RigExecToGf(
        RigExecPartialTransform(RigExecToRr(transform), RigExecToReal(weight)));
}

inline RigExecPartialDecomposition
RigExecDecomposePartialTransform(const GfMatrix4d &transform)
{
    return RigExecDecomposePartialTransform(RigExecToRr(transform));
}

using RigExecGfVertexNormalsFn = std::vector<GfVec3f> (*)(
    const std::vector<GfVec3f> &, const std::vector<int> &,
    const std::vector<int> &);

inline std::vector<GfVec3f>
RigExecComputeVertexNormals(const std::vector<GfVec3f> &points,
                            const std::vector<int> &faceVertexCounts,
                            const std::vector<int> &faceVertexIndices)
{
    return RigExecTestGf(RigExecComputeVertexNormals(
        RigExecAsRr(points.data()), points.size(), faceVertexCounts.data(),
        faceVertexCounts.size(), faceVertexIndices.data(),
        faceVertexIndices.size()));
}

inline std::vector<GfVec3f>
RigExecComputeVertexNormals(const GfVec3f *points, size_t pointsSize,
                            const int *faceVertexCounts,
                            size_t faceVertexCountsSize,
                            const int *faceVertexIndices,
                            size_t faceVertexIndicesSize,
                            const RigExecRangeRunner *ranges = nullptr)
{
    return RigExecTestGf(RigExecComputeVertexNormals(
        RigExecAsRr(points), pointsSize, faceVertexCounts, faceVertexCountsSize,
        faceVertexIndices, faceVertexIndicesSize, ranges));
}

inline std::vector<GfVec3f>
RigExecComputeVertexNormals(const GfVec3f *points, size_t pointsSize,
                            const int *faceVertexCounts,
                            size_t faceVertexCountsSize,
                            const int *faceVertexIndices,
                            size_t faceVertexIndicesSize,
                            const RigExecVertexNormalsTopology &topology,
                            const RigExecRangeRunner *ranges = nullptr)
{
    return RigExecTestGf(RigExecComputeVertexNormals(
        RigExecAsRr(points), pointsSize, faceVertexCounts, faceVertexCountsSize,
        faceVertexIndices, faceVertexIndicesSize, topology, ranges));
}

inline bool
RigExecTransportSurfaceOffsets(const std::vector<GfVec3f> &rest,
                               const std::vector<GfVec3f> &posed,
                               const std::vector<int> &faceCounts,
                               const std::vector<int> &faceIndices,
                               const std::vector<GfVec3f> &deltas,
                               std::vector<GfVec3f> *out)
{
    std::vector<RrVec3f> rr = RigExecTestRr(*out);
    const bool ok = RigExecTransportSurfaceOffsets(
        RigExecTestRr(rest), RigExecTestRr(posed), faceCounts, faceIndices,
        RigExecTestRr(deltas), &rr);
    *out = RigExecTestGf(rr);
    return ok;
}

inline std::vector<GfVec3f>
RigExecComputeExtent(const std::vector<GfVec3f> &points,
                     const std::vector<float> &widths)
{
    return RigExecTestGf(RigExecComputeExtent(RigExecTestRr(points), widths));
}

inline void
RigExecApplyLattice(std::vector<GfVec3f> *points,
                    const std::vector<GfVec3f> &restPoints,
                    const std::vector<GfVec3f> &restCage,
                    const std::vector<GfVec3f> &posedCage,
                    const GfVec3i &divisions)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyLattice(rr, RigExecTestRr(restPoints),
                            RigExecTestRr(restCage), RigExecTestRr(posedCage),
                            RigExecToRr(divisions));
    });
}

inline void
RigExecBuildSurfaceAccel(const std::vector<int> &faceVertexCounts,
                         const std::vector<int> &faceVertexIndices,
                         const std::vector<GfVec3f> &surfacePoints,
                         RigExecSurfaceAccel *accel)
{
    RigExecBuildSurfaceAccel(faceVertexCounts, faceVertexIndices,
                             RigExecTestRr(surfacePoints), accel);
}

inline void
RigExecApplySurfaceProject(std::vector<GfVec3f> *points,
                           const std::vector<GfVec3f> &surfacePoints,
                           const std::vector<int> &faceVertexCounts,
                           const std::vector<int> &faceVertexIndices,
                           double weight,
                           const RigExecSurfaceAccel *accel = nullptr)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplySurfaceProject(rr, RigExecTestRr(surfacePoints),
                                   faceVertexCounts, faceVertexIndices,
                                   RigExecToReal(weight), accel);
    });
}

using RigExecGfCurveFrameSamples = RigExecCurveFrameSamplesT<GfVec3f>;

inline RigExecGfCurveFrameSamples
RigExecTestGf(const RigExecCurveFrameSamples &samples)
{
    RigExecGfCurveFrameSamples out;
    out.positions = RigExecTestGf(samples.positions);
    out.tangents = RigExecTestGf(samples.tangents);
    out.normals = RigExecTestGf(samples.normals);
    out.binormals = RigExecTestGf(samples.binormals);
    out.parameters = samples.parameters;
    return out;
}

inline RigExecCurveFrameSamples
RigExecTestRr(const RigExecGfCurveFrameSamples &samples)
{
    RigExecCurveFrameSamples out;
    out.positions = RigExecTestRr(samples.positions);
    out.tangents = RigExecTestRr(samples.tangents);
    out.normals = RigExecTestRr(samples.normals);
    out.binormals = RigExecTestRr(samples.binormals);
    out.parameters = samples.parameters;
    return out;
}

inline RigExecGfCurveFrameSamples
RigExecSampleCurveRMF(const std::vector<GfVec3f> &controlPoints,
                      int sampleCount)
{
    return RigExecTestGf(
        RigExecSampleCurveRMF(RigExecTestRr(controlPoints), sampleCount));
}

inline RigExecGfCurveFrameSamples
RigExecSampleCurveRMF(std::initializer_list<GfVec3f> controlPoints,
                      int sampleCount)
{
    return RigExecSampleCurveRMF(std::vector<GfVec3f>(controlPoints),
                                 sampleCount);
}

inline RigExecGfCurveFrameSamples
RigExecSampleCurveRMF(const GfVec3f *controlPoints, size_t controlPointsSize,
                      int sampleCount)
{
    return RigExecTestGf(RigExecSampleCurveRMF(RigExecAsRr(controlPoints),
                                               controlPointsSize, sampleCount));
}

inline void
RigExecApplyRibbonTransport(std::vector<GfVec3f> *points,
                            const std::vector<GfVec2f> &bindCoords,
                            const RigExecGfCurveFrameSamples &restSamples,
                            const RigExecGfCurveFrameSamples &posedSamples)
{
    const RigExecCurveFrameSamples rest = RigExecTestRr(restSamples);
    const RigExecCurveFrameSamples posed = RigExecTestRr(posedSamples);
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyRibbonTransport(rr, RigExecAsRr(bindCoords.data()),
                                    bindCoords.size(), rest, posed);
    });
}

inline std::vector<GfVec3f>
RigExecComputeVertexNormals(std::initializer_list<GfVec3f> points,
                            const std::vector<int> &faceVertexCounts,
                            const std::vector<int> &faceVertexIndices)
{
    return RigExecComputeVertexNormals(std::vector<GfVec3f>(points),
                                       faceVertexCounts, faceVertexIndices);
}

inline std::vector<GfVec3f>
RigExecComputeExtent(std::initializer_list<GfVec3f> points,
                     const std::vector<float> &widths)
{
    return RigExecComputeExtent(std::vector<GfVec3f>(points), widths);
}

inline bool
RigExecApplyWire(std::vector<GfVec3f> *points,
                 const RigExecNurbsCurve &restCurve,
                 const RigExecNurbsCurve &posedCurve, const GfVec2f *bindCoords,
                 size_t bindCount, double dropoffDistance, size_t begin,
                 size_t end, const GfVec3f *restEvals = nullptr,
                 size_t restEvalCount = 0)
{
    bool ok = false;
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        ok =
            RigExecApplyWire(rr, restCurve, posedCurve, RigExecAsRr(bindCoords),
                             bindCount, RigExecToReal(dropoffDistance), begin,
                             end, RigExecAsRr(restEvals), restEvalCount);
    });
    return ok;
}

inline std::vector<GfVec2f>
RigExecBindWire(const std::vector<GfVec3f> &points,
                const RigExecNurbsCurve &restCurve)
{
    const std::vector<RrVec2f> bind =
        RigExecBindWire(RigExecTestRr(points), restCurve);
    std::vector<GfVec2f> out;
    out.reserve(bind.size());
    for (const RrVec2f &b : bind)
        out.push_back(RigExecToGf(b));
    return out;
}

template <class Knot>
inline bool
RigExecBuildWireBasis(const GfVec2f *bindCoords, size_t bindCount,
                      size_t meshPointCount, const std::vector<int> &indices,
                      int order, const std::vector<Knot> &knots,
                      size_t controlPointCount, double dropoffDistance,
                      RigExecWireBasis *basis)
{
    std::vector<RigExecReal> realKnots;
    return RigExecBuildWireBasis(
        RigExecAsRr(bindCoords), bindCount, meshPointCount, indices, order,
        RigExecVectorAs<RigExecReal>(knots, &realKnots), controlPointCount,
        RigExecToReal(dropoffDistance), basis);
}

inline bool
RigExecApplyWireBasis(std::vector<GfVec3f> *points,
                      const RigExecWireBasis &basis,
                      const std::vector<int> &indices,
                      const std::vector<float> &weights,
                      const std::vector<GfVec3f> &restControlPoints,
                      const std::vector<GfVec3f> &posedControlPoints)
{
    bool ok = false;
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        ok = RigExecApplyWireBasis(rr, basis, indices, weights,
                                   RigExecTestRr(restControlPoints),
                                   RigExecTestRr(posedControlPoints));
    });
    return ok;
}

inline bool
RigExecApplyPatchMover(std::vector<GfVec3f> *points,
                       const RigExecNurbsPatch &patch, const GfVec3f *uvPoints,
                       size_t uvPointCount,
                       const RigExecRangeRunner *ranges = nullptr)
{
    bool ok = false;
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        const GfVec3f *begin = points->data();
        const bool aliased =
            uvPoints >= begin && uvPoints < begin + points->size();
        const RrVec3f *uv =
            aliased ? rr->data() + (uvPoints - begin) : RigExecAsRr(uvPoints);
        ok = RigExecApplyPatchMover(rr, patch, uv, uvPointCount, ranges);
    });
    return ok;
}

inline std::vector<GfVec3f>
RigExecComputeExtent(const GfVec3f *points, size_t pointsSize,
                     const float *widths, size_t widthsSize)
{
    return RigExecTestGf(RigExecComputeExtent(RigExecAsRr(points), pointsSize,
                                              widths, widthsSize));
}

inline void
RigExecApplyLattice(std::vector<GfVec3f> *points, const GfVec3f *restPoints,
                    size_t restPointsSize, const GfVec3f *restCage,
                    size_t restCageSize, const GfVec3f *posedCage,
                    size_t posedCageSize, const GfVec3i &divisions)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyLattice(rr, RigExecAsRr(restPoints), restPointsSize,
                            RigExecAsRr(restCage), restCageSize,
                            RigExecAsRr(posedCage), posedCageSize,
                            RigExecToRr(divisions));
    });
}

inline void
RigExecBuildSurfaceAccel(const int *faceVertexCounts,
                         size_t faceVertexCountsSize,
                         const int *faceVertexIndices,
                         size_t faceVertexIndicesSize,
                         const GfVec3f *surfacePoints, size_t surfacePointsSize,
                         RigExecSurfaceAccel *accel)
{
    RigExecBuildSurfaceAccel(faceVertexCounts, faceVertexCountsSize,
                             faceVertexIndices, faceVertexIndicesSize,
                             RigExecAsRr(surfacePoints), surfacePointsSize,
                             accel);
}

inline void
RigExecApplySurfaceProject(std::vector<GfVec3f> *points,
                           const GfVec3f *surfacePoints,
                           size_t surfacePointsSize,
                           const int *faceVertexCounts,
                           size_t faceVertexCountsSize,
                           const int *faceVertexIndices,
                           size_t faceVertexIndicesSize, double weight,
                           const RigExecSurfaceAccel *accel = nullptr)
{
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplySurfaceProject(
            rr, RigExecAsRr(surfacePoints), surfacePointsSize, faceVertexCounts,
            faceVertexCountsSize, faceVertexIndices, faceVertexIndicesSize,
            RigExecToReal(weight), accel);
    });
}

inline void
RigExecApplyRibbonTransport(std::vector<GfVec3f> *points,
                            const GfVec2f *bindCoords, size_t bindCoordsSize,
                            const RigExecGfCurveFrameSamples &restSamples,
                            const RigExecGfCurveFrameSamples &posedSamples)
{
    const RigExecCurveFrameSamples rest = RigExecTestRr(restSamples);
    const RigExecCurveFrameSamples posed = RigExecTestRr(posedSamples);
    RigExecTestInGf(points, [&](std::vector<RrVec3f> *rr) {
        RigExecApplyRibbonTransport(rr, RigExecAsRr(bindCoords), bindCoordsSize,
                                    rest, posed);
    });
}

} // namespace rigExec

#endif
