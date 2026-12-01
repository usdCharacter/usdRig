#ifndef RIGEXEC_API_GF_MATH_H
#define RIGEXEC_API_GF_MATH_H

#include "rigExecMath/pointFrame.h"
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

inline RrVec3d
RigExecToRr(const GfVec3d &v)
{
    return RrVec3d(v[0], v[1], v[2]);
}

inline RrVec3i
RigExecToRr(const GfVec3i &v)
{
    return RrVec3i(v[0], v[1], v[2]);
}

inline RrQuatd
RigExecToRr(const GfQuatd &q)
{
    return RrQuatd(q.GetReal(), RigExecToRr(q.GetImaginary()));
}

inline RrMat3d
RigExecToRr(const GfMatrix3d &m)
{
    RrMat3d out;
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j)
            out._mtx[i][j] = m[i][j];
    return out;
}

inline RrMat4d
RigExecToRr(const GfMatrix4d &m)
{
    RrMat4d out;
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j)
            out._mtx[i][j] = m[i][j];
    return out;
}

inline std::array<RrVec3d, 4>
RigExecToRr(const std::array<GfVec3d, 4> &points)
{
    return {RigExecToRr(points[0]), RigExecToRr(points[1]),
            RigExecToRr(points[2]), RigExecToRr(points[3])};
}

inline RrPointFrame
RigExecToRr(const RigExecPointFrame &frame)
{
    RrPointFrame out;
    out.points = RigExecToRr(frame.points);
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

inline GfVec3d
RigExecToGf(const RrVec3d &v)
{
    return GfVec3d(v[0], v[1], v[2]);
}

inline GfVec3i
RigExecToGf(const RrVec3i &v)
{
    return GfVec3i(v[0], v[1], v[2]);
}

inline GfQuatd
RigExecToGf(const RrQuatd &q)
{
    return GfQuatd(q.GetReal(), RigExecToGf(q.GetImaginary()));
}

inline GfMatrix3d
RigExecToGf(const RrMat3d &m)
{
    return GfMatrix3d(m._mtx);
}

inline GfMatrix4d
RigExecToGf(const RrMat4d &m)
{
    return GfMatrix4d(m._mtx);
}

inline std::array<GfVec3d, 4>
RigExecToGf(const std::array<RrVec3d, 4> &points)
{
    return {RigExecToGf(points[0]), RigExecToGf(points[1]),
            RigExecToGf(points[2]), RigExecToGf(points[3])};
}

inline RigExecPointFrame
RigExecToGf(const RrPointFrame &frame)
{
    RigExecPointFrame out;
    out.points = RigExecToGf(frame.points);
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

inline bool
RigExecPointsToMatrix(const std::array<GfVec3d, 4> &restPoints,
                      const std::array<GfVec3d, 4> &posePoints,
                      GfMatrix4d *matrix)
{
    RrMat4d out;
    const bool ok =
        RigExecPointsToMatrix(RigExecToRr(restPoints), RigExecToRr(posePoints),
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
    return RigExecToGf(
        RigExecMatrixToPoints(RigExecToRr(restPoints), RigExecToRr(matrix)));
}

inline RigExecPointFrame
RigExecTransformFrame(const RigExecPointFrame &frame, const GfMatrix4d &space)
{
    return RigExecToGf(
        RigExecTransformFrame(RigExecToRr(frame), RigExecToRr(space)));
}

} // namespace rigExec

#endif
