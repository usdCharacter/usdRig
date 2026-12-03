#ifndef RIGEXEC_API_GF_MATH_H
#define RIGEXEC_API_GF_MATH_H

#include "rigExecMath/pointFrame.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include "pxr/pxr.h"
#include "pxr/base/gf/matrix3d.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/quatd.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/gf/vec3i.h"

#include <array>
#include <cstddef>
#include <type_traits>
#include <vector>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

using RigExecPointFrame = RigExecPointFrameT<GfVec3d>;

inline RrVec2f
RigExecToRr(const GfVec2f &v)
{
    return RrVec2f(v[0], v[1]);
}

inline RrVec3f
RigExecToRr(const GfVec3f &v)
{
    return RrVec3f(v[0], v[1], v[2]);
}

inline RrVec3r
RigExecToRr(const GfVec3d &v)
{
    return RrVec3r(RigExecToReal(v[0]), RigExecToReal(v[1]),
                   RigExecToReal(v[2]));
}

inline RrVec3i
RigExecToRr(const GfVec3i &v)
{
    return RrVec3i(v[0], v[1], v[2]);
}

inline RrQuatr
RigExecToRr(const GfQuatd &q)
{
    return RrQuatr(RigExecToReal(q.GetReal()), RigExecToRr(q.GetImaginary()));
}

inline RrMat3r
RigExecToRr(const GfMatrix3d &m)
{
    RrMat3r out;
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j)
            out._mtx[i][j] = RigExecToReal(m[i][j]);
    return out;
}

inline RrMat4r
RigExecToRr(const GfMatrix4d &m)
{
    RrMat4r out;
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j)
            out._mtx[i][j] = RigExecToReal(m[i][j]);
    return out;
}

inline std::array<RrVec3r, 4>
RigExecToRrEach(const std::array<GfVec3d, 4> &points)
{
    return {RigExecToRr(points[0]), RigExecToRr(points[1]),
            RigExecToRr(points[2]), RigExecToRr(points[3])};
}

inline std::array<RrVec3r, 4>
RigExecLandmarksToRr(const std::array<GfVec3d, 4> &landmarks)
{
    return {RigExecToRr(landmarks[0]),
            RigExecToRr(GfVec3d(landmarks[1] - landmarks[0])),
            RigExecToRr(GfVec3d(landmarks[2] - landmarks[0])),
            RigExecToRr(GfVec3d(landmarks[3] - landmarks[0]))};
}

inline RrPointFrame
RigExecToRr(const RigExecPointFrame &frame)
{
    RrPointFrame out;
    out.points = RigExecLandmarksToRr(frame.points);
    out.flags = frame.flags;
    return out;
}

inline GfVec2f
RigExecToGf(const RrVec2f &v)
{
    return GfVec2f(v[0], v[1]);
}

inline GfVec3f
RigExecToGf(const RrVec3f &v)
{
    return GfVec3f(v[0], v[1], v[2]);
}

template <class S>
GfVec3d
RigExecToGf(const RrVec3T<S> &v)
{
    return GfVec3d(v[0], v[1], v[2]);
}

inline GfVec3i
RigExecToGf(const RrVec3i &v)
{
    return GfVec3i(v[0], v[1], v[2]);
}

template <class S>
GfQuatd
RigExecToGf(const RrQuatT<S> &q)
{
    return GfQuatd(q.GetReal(), RigExecToGf(RrVec3T<double>(q.GetImaginary())));
}

template <class S>
GfMatrix3d
RigExecToGf(const RrMat3T<S> &m)
{
    GfMatrix3d out;
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j)
            out[i][j] = m._mtx[i][j];
    return out;
}

template <class S>
GfMatrix4d
RigExecToGf(const RrMat4T<S> &m)
{
    GfMatrix4d out;
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j)
            out[i][j] = m._mtx[i][j];
    return out;
}

template <class S>
std::array<GfVec3d, 4>
RigExecToGfEach(const std::array<RrVec3T<S>, 4> &points)
{
    return {RigExecToGf(RrVec3T<double>(points[0])),
            RigExecToGf(RrVec3T<double>(points[1])),
            RigExecToGf(RrVec3T<double>(points[2])),
            RigExecToGf(RrVec3T<double>(points[3]))};
}

template <class S>
std::array<GfVec3d, 4>
RigExecLandmarksToGf(const std::array<RrVec3T<S>, 4> &frame)
{
    const GfVec3d origin = RigExecToGf(RrVec3T<double>(frame[0]));
    return {origin, origin + RigExecToGf(RrVec3T<double>(frame[1])),
            origin + RigExecToGf(RrVec3T<double>(frame[2])),
            origin + RigExecToGf(RrVec3T<double>(frame[3]))};
}

inline RigExecPointFrame
RigExecToGf(const RrPointFrame &frame)
{
    RigExecPointFrame out;
    out.points = RigExecLandmarksToGf(frame.points);
    out.flags = frame.flags;
    return out;
}

inline std::vector<RrPointFrame>
RigExecToRr(const std::vector<RigExecPointFrame> &frames)
{
    std::vector<RrPointFrame> out;
    out.reserve(frames.size());
    for (const RigExecPointFrame &frame : frames)
        out.push_back(RigExecToRr(frame));
    return out;
}

inline std::vector<RigExecPointFrame>
RigExecToGf(const std::vector<RrPointFrame> &frames)
{
    std::vector<RigExecPointFrame> out;
    out.reserve(frames.size());
    for (const RrPointFrame &frame : frames)
        out.push_back(RigExecToGf(frame));
    return out;
}

template <class Gf, class Rr>
constexpr bool
RigExecSameLayout()
{
    return sizeof(Gf) == sizeof(Rr) && alignof(Gf) == alignof(Rr) &&
           std::is_standard_layout_v<Gf> && std::is_standard_layout_v<Rr>;
}

inline const RrVec3f *
RigExecAsRr(const GfVec3f *points)
{
    static_assert(RigExecSameLayout<GfVec3f, RrVec3f>());
    return reinterpret_cast<const RrVec3f *>(points);
}

inline RrVec3f *
RigExecAsRr(GfVec3f *points)
{
    static_assert(RigExecSameLayout<GfVec3f, RrVec3f>());
    return reinterpret_cast<RrVec3f *>(points);
}

inline const RrVec2f *
RigExecAsRr(const GfVec2f *keys)
{
    static_assert(RigExecSameLayout<GfVec2f, RrVec2f>());
    return reinterpret_cast<const RrVec2f *>(keys);
}

template <class Points>
std::vector<RrVec3f>
RigExecRrPoints(const Points &points)
{
    const RrVec3f *begin = RigExecAsRr(points.data());
    return std::vector<RrVec3f>(begin, begin + points.size());
}

inline const RrMat4d *
RigExecAsRr(const GfMatrix4d *matrices)
{
    static_assert(RigExecSameLayout<GfMatrix4d, RrMat4d>());
    return reinterpret_cast<const RrMat4d *>(matrices);
}

template <class M>
const M *
RigExecMatricesAs(const GfMatrix4d *matrices, size_t count,
                  std::vector<M> *storage)
{
    if constexpr (std::is_same_v<M, RrMat4d>) {
        return RigExecAsRr(matrices);
    } else {
        storage->clear();
        storage->reserve(count);
        for (size_t i = 0; i < count; ++i)
            storage->push_back(RigExecToRr(matrices[i]));
        return storage->data();
    }
}

inline bool
RigExecPointsToMatrix(const std::array<GfVec3d, 4> &restPoints,
                      const std::array<GfVec3d, 4> &posePoints,
                      GfMatrix4d *matrix)
{
    RrMat4r out;
    const bool ok = RigExecPointsToMatrix(RigExecLandmarksToRr(restPoints),
                                          RigExecLandmarksToRr(posePoints),
                                          matrix ? &out : nullptr);
    if (matrix)
        *matrix = RigExecToGf(out);
    return ok;
}

inline bool
RigExecPointsToMatrix(const std::array<GfVec3d, 4> &restPoints,
                      const RigExecPointFrame &frame, GfMatrix4d *matrix)
{
    return RigExecPointsToMatrix(restPoints, frame.points, matrix);
}

inline RigExecPointFrame
RigExecMatrixToPoints(const std::array<GfVec3d, 4> &restPoints,
                      const GfMatrix4d &matrix)
{
    return RigExecToGf(RigExecMatrixToPoints(RigExecLandmarksToRr(restPoints),
                                             RigExecToRr(matrix)));
}

inline RigExecPointFrame
RigExecTransformFrame(const RigExecPointFrame &frame, const GfMatrix4d &space)
{
    return RigExecToGf(
        RigExecTransformFrame(RigExecToRr(frame), RigExecToRr(space)));
}

} // namespace rigExec

#endif
