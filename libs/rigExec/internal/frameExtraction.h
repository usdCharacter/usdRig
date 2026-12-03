// Per-element frame extraction from a packed solver boundary.
// A solver publishes one aggregate RigExecPointFrameArray; each joint it
// poses takes exactly one element of it. Two places need that extraction and
// they must agree bit for bit: the joint's computePointFrame registration
// (when a joint is reached through exec) and RigExecRigEvaluator, which
// indexes the solver's array directly using its in-memory solver->joint
// binding. Duplicating the math would let the two drift silently, so it lives
// here once.
#ifndef RIGEXEC_FRAME_EXTRACTION_H
#define RIGEXEC_FRAME_EXTRACTION_H

#include "rigExec/api/types.h"
#include "rigExecMath/switchMathKernel.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec4d.h"

#include <array>
#include <cmath>
#include <cstddef>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

inline const std::array<GfVec3d, 4> RigExecIdentityLandmarkPoints = {
    GfVec3d(0), GfVec3d(1, 0, 0), GfVec3d(0, 1, 0), GfVec3d(0, 0, 1)};

/// The four identity landmarks a frame is measured against.
inline const std::array<GfVec3d, 4> &
RigExecIdentityLandmarks()
{
    return RigExecIdentityLandmarkPoints;
}

inline RigExecPointFrame
RigExecFrameFromMatrix(const GfMatrix4d &m)
{
    RigExecPointFrame frame;
    std::array<GfVec3d, 4> axes;
    frame.flags = RigExecMatrixLandmarksT(m, &axes)
                      ? RigExecPointFrameValid
                      : RigExecPointFrameDegenerate;
    frame.points = RigExecAxesToLandmarksT(axes);
    return frame;
}

inline RrPointFrame
RigExecFrameFromMatrix(const RrMat4r &m)
{
    RrPointFrame frame;
    frame.flags = RigExecMatrixLandmarksT(m, &frame.points)
                      ? RigExecPointFrameValid
                      : RigExecPointFrameDegenerate;
    return frame;
}

/// Out-space of one element of an aggregate: normalized posed axes scaled by
/// the posed/rest axis-length ratios (rest spaces are orthonormalized per the
/// Ir contract, so the ratio is what carries stretch). Identity when the
/// element is absent or degenerate.
inline GfMatrix4d
RigExecElementOutSpace(const RigExecPointFrameArray *source, size_t index)
{
    GfMatrix4d m(1.0);
    if (!source || index >= source->GetSize() ||
        !source->frames[index].IsValid()) {
        return m;
    }
    const std::array<GfVec3d, 4> rest =
        index < source->rests.size()
            ? RigExecLandmarksToAxesT(source->rests[index])
            : std::array<GfVec3d, 4>{};
    return RigExecElementOutSpaceT<GfMatrix4d, GfVec4d>(
        RigExecLandmarksToAxesT(source->frames[index].points),
        index < source->rests.size() ? &rest : nullptr);
}

/// Extracts element \p index of \p source as a scalar joint frame.
///
/// A solver frame may carry Valid|Degenerate simultaneously; a degenerate
/// element must not be laundered into an identity frame by
/// RigExecElementOutSpace (which returns identity on a collapsed axis). Only a
/// valid, non-degenerate element extracts; otherwise degeneracy propagates so
/// downstream computeMatrix/consumers see the failure. An out-of-range element
/// is likewise degenerate rather than silently following the parent.
inline RigExecPointFrame
RigExecExtractElementFrame(const RigExecPointFrameArray *source, size_t index)
{
    if (source && index < source->GetSize()) {
        const RigExecPointFrame &f = source->frames[index];
        if (f.IsValid() && !f.IsDegenerate()) {
            return RigExecFrameFromMatrix(
                RigExecElementOutSpace(source, index));
        }
    }
    RigExecPointFrame degenerate;
    degenerate.flags = RigExecPointFrameDegenerate;
    return degenerate;
}

inline RrMat4r
RigExecElementOutSpace(const RrPointFrameArray *source, size_t index)
{
    RrMat4r m(1);
    if (!source || index >= source->frames.size() ||
        !source->frames[index].IsValid()) {
        return m;
    }
    return RigExecElementOutSpaceT<RrMat4r, RrVec4r>(
        source->frames[index].points,
        index < source->rests.size() ? &source->rests[index] : nullptr);
}

inline RrPointFrame
RigExecExtractElementFrame(const RrPointFrameArray *source, size_t index)
{
    if (source && index < source->frames.size()) {
        const RrPointFrame &f = source->frames[index];
        if (f.IsValid() && !f.IsDegenerate()) {
            return RigExecFrameFromMatrix(
                RigExecElementOutSpace(source, index));
        }
    }
    RrPointFrame degenerate;
    degenerate.flags = RigExecPointFrameDegenerate;
    return degenerate;
}

} // namespace rigExec

#endif // RIGEXEC_FRAME_EXTRACTION_H
