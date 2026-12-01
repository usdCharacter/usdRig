// RigExec geometry mover kernels.
// Pure, deterministic CPU reference kernels over exact native property
// values. Callers collect the vectorized element stream into transient
// scratch, apply one kernel, and write the result back before the
// callback returns.
#ifndef RIGEXEC_MATH_GEOMETRY_KERNELS_H
#define RIGEXEC_MATH_GEOMETRY_KERNELS_H

#include "rigExecSchema/schemaNames.h"
#include "rangeRunner.h"
#include "pointFrame.h"
#include "wrinkleSettings.h"
#include "meshConnectivity.h"
#include "normalsLayoutKernel.h"
#include "deltaMushSettings.h"
#include "matrixKernel.h"
#include "patchKernel.h"

#include "rigExecMath/runtimeMath.h"

#include <memory>
#include <vector>
#include "rigExecMath/deltaMushKernel.h"
#include "rigExecMath/spatialAccel.h"
#include "rigExecMath/ribbonFramesKernel.h"
#include "rigExecMath/surfaceProjectorKernel.h"

namespace rigExec {

using RigExecDeltaMushRest = RigExecDeltaMushRestData<RrVec3f, RrVec3d>;

using RigExecTransportRest = RigExecTransportRestData<RrVec3f, RrVec3d>;

bool RigExecApplyDeltaMush(std::vector<RrVec3f> *points,
                           const std::vector<RrVec3f> &rest,
                           const std::vector<int> &counts,
                           const std::vector<int> &indices, int iterations = 10,
                           double step = 0.5, bool pinBorders = true,
                           double distanceWeight = 0.0,
                           double displacement = 1.0,
                           const RigExecDeltaMushSettings &settings = {},
                           const RrMat4d &computationToTarget = RrMat4d(1),
                           const RigExecDeltaMushRest *restData = nullptr);

bool RigExecApplyWrinkle(std::vector<RrVec3f> *points,
                         const std::vector<RrVec3f> &rest,
                         const std::vector<int> &counts,
                         const std::vector<int> &indices,
                         const RigExecWrinkleSettings &settings = {},
                         const RigExecWrinkleMesh *topology = nullptr);

double RigExecBoundVolume(const RrVec3f *points, size_t count);

void RigExecApplyVolumeCorrect(std::vector<RrVec3f> *points,
                               double referenceVolume, double strength);

void RigExecApplyLaplacianSmooth(std::vector<RrVec3f> *points,
                                 const std::vector<int> &faceVertexCounts,
                                 const std::vector<int> &faceVertexIndices,
                                 double strength,
                                 const RrVec3f *source = nullptr,
                                 size_t sourceCount = 0);

void RigExecApplyLaplacianSmooth(std::vector<RrVec3f> *points,
                                 const int *faceVertexCounts,
                                 size_t faceVertexCountsSize,
                                 const int *faceVertexIndices,
                                 size_t faceVertexIndicesSize, double strength,
                                 const RrVec3f *source = nullptr,
                                 size_t sourceCount = 0);

void RigExecApplyLaplacianSmoothWithAdjacency(
    std::vector<RrVec3f> *points, const RigExecMeshAdjacency &adjacency,
    double strength, const RrVec3f *source = nullptr, size_t sourceCount = 0);

RrMat4d RigExecPartialTransform(const RrMat4d &transform, double weight);

using RigExecPartialDecomposition = RigExecPartialDecompositionOf<RrVec3d>;

RigExecPartialDecomposition
RigExecDecomposePartialTransform(const RrMat4d &transform);

RrMat4d RigExecApplyPartialDecomposition(
    const RigExecPartialDecomposition &decomposition, double w);

std::vector<RrVec3f>
RigExecComputeVertexNormals(const std::vector<RrVec3f> &points,
                            const std::vector<int> &faceVertexCounts,
                            const std::vector<int> &faceVertexIndices);

using RigExecVertexNormalsFn = std::vector<RrVec3f> (*)(
    const std::vector<RrVec3f> &, const std::vector<int> &,
    const std::vector<int> &);

std::vector<RrVec3f> RigExecComputeVertexNormals(
    const RrVec3f *points, size_t pointsSize, const int *faceVertexCounts,
    size_t faceVertexCountsSize, const int *faceVertexIndices,
    size_t faceVertexIndicesSize, const RigExecRangeRunner *ranges = nullptr);

RigExecVertexNormalsTopology RigExecBuildVertexNormalsTopology(
    size_t pointsSize, const int *faceVertexCounts, size_t faceVertexCountsSize,
    const int *faceVertexIndices, size_t faceVertexIndicesSize);

std::vector<RrVec3f> RigExecComputeVertexNormals(
    const RrVec3f *points, size_t pointsSize, const int *faceVertexCounts,
    size_t faceVertexCountsSize, const int *faceVertexIndices,
    size_t faceVertexIndicesSize, const RigExecVertexNormalsTopology &topology,
    const RigExecRangeRunner *ranges = nullptr);

bool RigExecTransportSurfaceOffsets(const std::vector<RrVec3f> &rest,
                                    const std::vector<RrVec3f> &posed,
                                    const std::vector<int> &faceCounts,
                                    const std::vector<int> &faceIndices,
                                    const std::vector<RrVec3f> &deltas,
                                    std::vector<RrVec3f> *out);

std::vector<RrVec3f> RigExecComputeExtent(const std::vector<RrVec3f> &points,
                                          const std::vector<float> &widths);

std::vector<RrVec3f> RigExecComputeExtent(const RrVec3f *points,
                                          size_t pointsSize,
                                          const float *widths,
                                          size_t widthsSize);

void RigExecApplyLattice(std::vector<RrVec3f> *points,
                         const std::vector<RrVec3f> &restPoints,
                         const std::vector<RrVec3f> &restCage,
                         const std::vector<RrVec3f> &posedCage,
                         const RrVec3i &divisions);

void RigExecApplyLattice(std::vector<RrVec3f> *points,
                         const RrVec3f *restPoints, size_t restPointsSize,
                         const RrVec3f *restCage, size_t restCageSize,
                         const RrVec3f *posedCage, size_t posedCageSize,
                         const RrVec3i &divisions);

void RigExecApplyLattice(std::vector<RrVec3f> *points,
                         const std::vector<RrVec3f> &restPoints,
                         const std::vector<RrVec3f> &restCage,
                         const std::vector<RrVec3f> &posedCage,
                         const RrVec3i &divisions,
                         RigExecSurfaceKernelCache<RrVec3f, RrVec3d> *cache);

struct RigExecNurbsCurve {
    const std::vector<RrVec3f> *points = nullptr;
    int order = 0;
    const std::vector<double> *knots = nullptr;

    bool IsValid() const;
    double DomainStart() const;
    double DomainEnd() const;
    RrVec3f Evaluate(double u) const;
};

std::vector<RrVec2f> RigExecBindWire(const std::vector<RrVec3f> &points,
                                     const RigExecNurbsCurve &restCurve);

bool RigExecApplyWire(std::vector<RrVec3f> *points,
                      const RigExecNurbsCurve &restCurve,
                      const RigExecNurbsCurve &posedCurve,
                      const RrVec2f *bindCoords, size_t bindCount,
                      double dropoffDistance, size_t begin, size_t end,
                      const RrVec3f *restEvals = nullptr,
                      size_t restEvalCount = 0);

bool RigExecApplyWireGroup(RrVec3f *out, size_t begin, size_t end, size_t count,
                           const RigExecNurbsCurve &restCurve,
                           const RigExecNurbsCurve &posedCurve,
                           const RrVec2f *bindCoords, size_t bindCount,
                           double dropoffDistance,
                           const RrVec3f *restEvals = nullptr,
                           size_t restEvalCount = 0);

struct RigExecWireBasis {
    std::vector<std::vector<std::pair<uint32_t, float>>> byControlPoint;
    bool ascendingIndices = false;
};

bool RigExecBuildWireBasis(const RrVec2f *bindCoords, size_t bindCount,
                           size_t meshPointCount,
                           const std::vector<int> &indices, int order,
                           const std::vector<double> &knots,
                           size_t controlPointCount, double dropoffDistance,
                           RigExecWireBasis *basis);

bool RigExecApplyWireBasis(std::vector<RrVec3f> *points,
                           const RigExecWireBasis &basis,
                           const std::vector<int> &indices,
                           const std::vector<float> &weights,
                           const std::vector<RrVec3f> &restControlPoints,
                           const std::vector<RrVec3f> &posedControlPoints);

bool RigExecApplyWireBasisRange(std::vector<RrVec3f> *points,
                                const RigExecWireBasis &basis,
                                const std::vector<int> &indices,
                                const std::vector<float> &weights,
                                const std::vector<RrVec3f> &restControlPoints,
                                const std::vector<RrVec3f> &posedControlPoints,
                                size_t begin, size_t end);

bool RigExecApplyWireBasisGroup(RrVec3f *out, size_t begin, size_t end,
                                const RigExecWireBasis &basis,
                                const std::vector<int> &indices,
                                const std::vector<float> &weights,
                                const std::vector<RrVec3f> &restControlPoints,
                                const std::vector<RrVec3f> &posedControlPoints);

struct RigExecSurfaceAccel {
    std::shared_ptr<const RigExecFanTrisH7> fan;
    std::shared_ptr<const RigExecTriangleBvh<RrVec3f>> bvh;
    std::vector<int> counts;
    std::vector<int> indices;
    std::vector<RrVec3f> points;
};

void RigExecBuildSurfaceAccel(const std::vector<int> &faceVertexCounts,
                              const std::vector<int> &faceVertexIndices,
                              const std::vector<RrVec3f> &surfacePoints,
                              RigExecSurfaceAccel *accel);

void RigExecBuildSurfaceAccel(const int *faceVertexCounts,
                              size_t faceVertexCountsSize,
                              const int *faceVertexIndices,
                              size_t faceVertexIndicesSize,
                              const RrVec3f *surfacePoints,
                              size_t surfacePointsSize,
                              RigExecSurfaceAccel *accel);

void RigExecApplySurfaceProject(std::vector<RrVec3f> *points,
                                const std::vector<RrVec3f> &surfacePoints,
                                const std::vector<int> &faceVertexCounts,
                                const std::vector<int> &faceVertexIndices,
                                double weight,
                                const RigExecSurfaceAccel *accel = nullptr);

void RigExecApplySurfaceProject(std::vector<RrVec3f> *points,
                                const RrVec3f *surfacePoints,
                                size_t surfacePointsSize,
                                const int *faceVertexCounts,
                                size_t faceVertexCountsSize,
                                const int *faceVertexIndices,
                                size_t faceVertexIndicesSize, double weight,
                                const RigExecSurfaceAccel *accel = nullptr);

using RigExecCurveFrameSamples = RigExecCurveFrameSamplesT<RrVec3f>;

RigExecCurveFrameSamples
RigExecSampleCurveRMF(const std::vector<RrVec3f> &controlPoints,
                      int sampleCount);

RigExecCurveFrameSamples RigExecSampleCurveRMF(const RrVec3f *controlPoints,
                                               size_t controlPointsSize,
                                               int sampleCount);

void RigExecApplyRibbonTransport(std::vector<RrVec3f> *points,
                                 const std::vector<RrVec2f> &bindCoords,
                                 const RigExecCurveFrameSamples &restSamples,
                                 const RigExecCurveFrameSamples &posedSamples);

void RigExecApplyRibbonTransport(std::vector<RrVec3f> *points,
                                 const RrVec2f *bindCoords,
                                 size_t bindCoordsSize,
                                 const RigExecCurveFrameSamples &restSamples,
                                 const RigExecCurveFrameSamples &posedSamples);

using RigExecNurbsPatch = RigExecNurbsPatchKernel<RrVec3f>;

bool RigExecApplyPatchMover(std::vector<RrVec3f> *points,
                            const RigExecNurbsPatch &patch,
                            const RrVec3f *uvPoints, size_t uvPointCount,
                            const RigExecRangeRunner *ranges = nullptr);
} // namespace rigExec

#endif
