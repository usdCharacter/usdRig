// rigExecRuntime shared value types (M2 framework).
// Zero-USD mirrors of the pose values the step bodies pass around:
// point frames, input values, weight packets and per-step outputs.
// Family .cpps build their private state from these; the store owns the
// framework-visible instances.
#ifndef RIGEXEC_RUNTIME_VALUES_H
#define RIGEXEC_RUNTIME_VALUES_H

#include "rigExecBinary/wireTypes.h"
#include "rigExecMath/pointFrame.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/solverTypes.h"
#include "rigExecMath/switchMathKernel.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/realConvert.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace rigExec {

// The four identity landmarks a frame is measured against. Initialised at
// load rather than as a function-local static, whose first-use guard every
// call would test.
inline const std::array<RrVec3r, 4> kRrIdentityLandmarks = {
    RrVec3r(0.0), RrVec3r(1.0, 0.0, 0.0), RrVec3r(0.0, 1.0, 0.0),
    RrVec3r(0.0, 0.0, 1.0)};

inline const std::array<RrVec3r, 4> &
RrIdentityLandmarks()
{
    return kRrIdentityLandmarks;
}

// Mirrors RigExecPointFrameFlags bit for bit.
enum RrPointFrameFlags : uint32_t {
    RrPointFrameValid = 1u << 0,
    RrPointFrameDegenerate = 1u << 1,
    RrPointFrameReflected = 1u << 2,
    RrPointFrameAffine = 1u << 3,
    RrPointFrameLiveRest = 1u << 4,
};

inline RrPointFrame
RrWireToFrame(const RigExecWireFrame &frame)
{
    RrPointFrame out;
    for (size_t i = 0; i < 4; ++i) {
        out.points[i] =
            RrVec3r(frame.points[i][0], frame.points[i][1], frame.points[i][2]);
    }
    out.flags = frame.flags;
    return out;
}

inline RrMat4r
RrWireAffineToMat4(const RigExecWireAffine34f &wire)
{
    RrMat4r m;
    for (size_t r = 0; r < 4; ++r) {
        for (size_t c = 0; c < 3; ++c) {
            m[r][c] = wire[r * 3 + c];
        }
        m[r][3] = r == 3 ? RigExecReal(1) : RigExecReal(0);
    }
    return m;
}

inline std::array<RrVec3r, 4>
RrWireToLandmarks(const RigExecWireLandmarks &wire)
{
    std::array<RrVec3r, 4> out;
    for (size_t i = 0; i < 4; ++i) {
        out[i] = RrVec3r(wire[i][0], wire[i][1], wire[i][2]);
    }
    return out;
}

// Mirrors RigExecBakedUsable: the commit gate of the pose walk.
inline bool
RrFrameUsable(const RrPointFrame &frame)
{
    return RigExecFrameUsableT(frame.points, frame.IsValid(),
                               frame.IsDegenerate());
}

// Mirrors RigExecPointFrameArray: one solver's aggregate boundary.
struct RrPointFrameArray {
    std::vector<RrPointFrame> frames;
    std::vector<std::array<RrVec3r, 4>> rests;

    bool operator==(const RrPointFrameArray &o) const
    {
        return frames == o.frames && rests == o.rests;
    }
    bool operator!=(const RrPointFrameArray &o) const
    {
        return !(*this == o);
    }
};

// The value type of an input, a read or a constant, numbered as the
// file's InputTag. The array tags hold int32_t, float, double, float[2]
// and float[3] elements.
enum class RrInputTag : uint8_t {
    Double = 0,
    Float = 1,
    Bool = 2,
    Int = 3,
    Matrix4d = 4,
    Token = 5,
    Vec3d = 6,
    Vec3f = 7,
    IntArray = 8,
    FloatArray = 9,
    DoubleArray = 10,
    Vec2fArray = 11,
    Vec3fArray = 12,
    Vec3dArray = 13,
    Matrix4dArray = 14,
    TokenArray = 15,
    BoolArray = 16,
    Vec3i = 17,
};

inline bool
RrInputTagIsArray(RrInputTag tag)
{
    return uint8_t(tag) >= uint8_t(RrInputTag::IntArray) &&
           uint8_t(tag) <= uint8_t(RrInputTag::BoolArray);
}

// A view of an array input's elements: `count` elements of the type `tag`
// names (int32_t, float, double, float[2] or float[3]) at `data`. A set
// copies them; the reader never keeps the caller's pointer.
struct RigExecRuntimeArray {
    RrInputTag tag = RrInputTag::FloatArray;
    const void *data = nullptr;
    size_t count = 0;
};

// A resolved input value: a read the slots answered, a wire constant, or
// an input's value. The member `tag` names holds the value; Token is a
// path id of the file (or an id the reader interned for unknown text).
struct RrInputValue {
    RrInputTag tag = RrInputTag::Double;
    double f64 = 0;
    float f32 = 0;
    bool boolean = false;
    int32_t i32 = 0;
    RrMat4d matrix;
    uint32_t token = 0;
    RrVec3d vec = RrVec3d(0.0);
    RrVec3f vec3f = RrVec3f(0.0f);
    RrVec3i vec3i = RrVec3i(0);

    bool operator==(const RrInputValue &o) const
    {
        return tag == o.tag && f64 == o.f64 && f32 == o.f32 &&
               boolean == o.boolean && i32 == o.i32 && matrix == o.matrix &&
               token == o.token && vec == o.vec && vec3f == o.vec3f &&
               vec3i == o.vec3i;
    }
    bool operator!=(const RrInputValue &o) const
    {
        return !(*this == o);
    }
};

// One IK/FK match's published values (RigExecIkFkMatchConstraint
// outputs:ikValues and outputs:fkValues), by the constraint's prim path.
struct RigExecRuntimeIkFkMatch {
    std::string path;
    std::vector<RigExecReal> ikValues;
    std::vector<RigExecReal> fkValues;
};

// One space switch's space match (`<control>.spaces:matchValues`): six
// channels, tx ty tz rx ry rz, per source index, by the switched control's
// prim path.
struct RigExecRuntimeSpaceMatch {
    std::string path;
    std::vector<RigExecReal> values;
};

// One input of a .rigexec: an attribute whose authored value the rig reads.
struct RigExecRuntimeInputInfo {
    /// The attribute path, e.g. "/Rig/Controls/Hips.avars:tx".
    std::string name;
    /// The attribute's value type.
    RrInputTag type = RrInputTag::Double;
    /// Whether the attribute is time-varying in the baked stage.
    bool animated = false;
    /// Its value at the bake time; the type's zero when that read failed.
    /// An array input's carries the tag alone.
    RrInputValue defaultValue;
    /// An array input's default element count; 0 for a scalar.
    size_t defaultCount = 0;
};

// Mirrors RigExecWeightPacket with token path ids.
struct RrWeightPacket {
    uint32_t representation = 0;
    uint32_t rangePolicy = 0;
    std::vector<float> values;
    std::vector<int32_t> indices;
    float defaultWeight = 0;
    bool valid = false;

    bool operator==(const RrWeightPacket &o) const
    {
        return representation == o.representation &&
               rangePolicy == o.rangePolicy && values == o.values &&
               indices == o.indices && defaultWeight == o.defaultWeight &&
               valid == o.valid;
    }
    bool operator!=(const RrWeightPacket &o) const
    {
        return !(*this == o);
    }
};

// One property-chain result: the four types _EvaluatePropertyChains
// instantiates, keyed by path id.
struct RrPropertyValue {
    enum class Tag : uint8_t {
        Float = 0,
        Double = 1,
        Matrix4d = 2,
        Vec3f = 3,
    };
    Tag tag = Tag::Float;
    float f32 = 0;
    double f64 = 0;
    RrMat4d matrix;
    RrVec3f vec = RrVec3f(0.0f);

    bool operator==(const RrPropertyValue &o) const
    {
        return tag == o.tag && f32 == o.f32 && f64 == o.f64 &&
               matrix == o.matrix && vec == o.vec;
    }
    bool operator!=(const RrPropertyValue &o) const
    {
        return !(*this == o);
    }
};

// Mirrors RigExecBakedStepCounters.
struct RrStepCounters {
    uint32_t revisionsExecuted = 0;
    uint32_t revisionsCreated = 0;
    uint32_t schedulesBuilt = 0;
    uint32_t chainsBuilt = 0;
    uint32_t revisionsBuilt = 0;

    void Clear()
    {
        *this = RrStepCounters();
    }
};

// One step's run output: diagnostics, counters, bail.
struct RrStepOutput {
    std::vector<std::string> diagnostics;
    RrStepCounters counters;

    void BeginRun()
    {
        diagnostics.clear();
        counters.Clear();
    }

    void MarkSkipped()
    {
        counters.revisionsExecuted = 0;
        counters.revisionsCreated = 0;
        counters.schedulesBuilt = 0;
    }
};

// A constraint's authored arrays, as the bake read them.
struct RrConstraintArraysLive {
    std::vector<RigExecReal> weights;
    std::vector<RrVec3r> translationOffsets, rotationOffsets;
    std::vector<std::string> diagnostics;
    bool ok = true;
    bool readPole = false;
    std::vector<RigExecReal> poleWeights;
    std::vector<std::string> poleDiagnostics;
    bool poleOk = true;
};

// One commit's per-run scratch, mirroring RigExecBakedCommit's run state.
struct RrCommitScratch {
    std::vector<char> present;
    std::vector<RrPointFrame> frames;
    std::vector<RrMat4r> deltas;
    std::vector<char> deltaOk;
    std::vector<RrPointFrame> staged;
    std::vector<uint8_t> outcome;
    bool abandoned = true;
    std::vector<RrConstraintSource> sources;
    std::vector<RrPointFrame> ikChain, ikPrepared, ikRest, ikSolved;
};

} // namespace rigExec

#endif // RIGEXEC_RUNTIME_VALUES_H
