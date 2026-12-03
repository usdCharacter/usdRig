#ifndef RIGEXEC_API_HOST_INPUTS_H
#define RIGEXEC_API_HOST_INPUTS_H

/// The values a host pushes into an evaluator: the attributes a rig reads,
/// each named by its path and set as the host's source holds it at the time
/// being evaluated. The native evaluator's adapter and the .rigexec runtime
/// both take inputs through this interface, so a source (the stage sampler,
/// a game loop, a recorded transcript) feeds either without knowing which.
/// Use an implementation from the thread that owns the evaluator behind it.

#include "rigExec/api/ticks.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace rigExec {

/// A value's kind, numbered as a .rigexec numbers its input tags. The
/// elements RigExecHostValue::data points at: Double and DoubleArray
/// double; Float and FloatArray float; Bool and BoolArray uint8_t (0 or
/// 1); Int and IntArray int32_t; Matrix4d and Matrix4dArray double[16],
/// row-major; Token and TokenArray std::string_view; Vec3d and Vec3dArray
/// double[3]; Vec3f and Vec3fArray float[3]; Vec2fArray float[2]; Vec3i
/// int32_t[3].
enum class RigExecHostValueKind : uint8_t {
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
RigExecHostValueKindIsArray(RigExecHostValueKind kind)
{
    return uint8_t(kind) >= uint8_t(RigExecHostValueKind::IntArray) &&
           uint8_t(kind) <= uint8_t(RigExecHostValueKind::BoolArray);
}

/// The kind as a stage spells its type ("double", "float3[]").
inline const char *
RigExecHostValueKindName(RigExecHostValueKind kind)
{
    switch (kind) {
    case RigExecHostValueKind::Double:
        return "double";
    case RigExecHostValueKind::Float:
        return "float";
    case RigExecHostValueKind::Bool:
        return "bool";
    case RigExecHostValueKind::Int:
        return "int";
    case RigExecHostValueKind::Matrix4d:
        return "matrix4d";
    case RigExecHostValueKind::Token:
        return "token";
    case RigExecHostValueKind::Vec3d:
        return "double3";
    case RigExecHostValueKind::Vec3f:
        return "float3";
    case RigExecHostValueKind::IntArray:
        return "int[]";
    case RigExecHostValueKind::FloatArray:
        return "float[]";
    case RigExecHostValueKind::DoubleArray:
        return "double[]";
    case RigExecHostValueKind::Vec2fArray:
        return "float2[]";
    case RigExecHostValueKind::Vec3fArray:
        return "float3[]";
    case RigExecHostValueKind::Vec3dArray:
        return "double3[]";
    case RigExecHostValueKind::Matrix4dArray:
        return "matrix4d[]";
    case RigExecHostValueKind::TokenArray:
        return "token[]";
    case RigExecHostValueKind::BoolArray:
        return "bool[]";
    case RigExecHostValueKind::Vec3i:
        return "int3";
    }
    return "unknown";
}

/// A borrowed value: \p count elements of \p kind at \p data (one for a
/// scalar). A set copies them; no implementation keeps the pointer.
struct RigExecHostValue {
    RigExecHostValueKind kind = RigExecHostValueKind::Double;
    const void *data = nullptr;
    size_t count = 1;
};

struct RigExecHostInputInfo {
    /// The attribute path, e.g. "/Rig/Controls/Hips.avars:tx".
    std::string name;
    RigExecHostValueKind kind = RigExecHostValueKind::Double;
    /// The source the program was compiled from holds another value at
    /// another time.
    bool animated = false;
    /// The evaluator reads this input only from what is pushed: a source
    /// sets it at every time it moves to. False where the evaluator reads
    /// its own source and a push stands in for that source's value.
    bool fed = false;
    /// ClearHostInput tells an explicit block apart from a missing value.
    bool tellsBlocked = false;
    bool transform = false;
    bool anchored = false;
    std::string anchor;
};

class RigExecHostInputs {
public:
    virtual ~RigExecHostInputs() = default;

    virtual size_t GetHostInputCount() const = 0;
    /// An info with an empty name past the count.
    virtual const RigExecHostInputInfo &
    GetHostInputInfo(size_t input) const = 0;
    virtual bool FindHostInput(std::string_view name, size_t *input) const = 0;
    /// The source time the inputs hold before any push, as a .rigexec holds
    /// its bake-time values; false when nothing was read for them yet.
    virtual bool GetHostInputsTime(RigExecTicks *time) const = 0;
    /// Input \p input holds \p value, of its kind, as the source holds it
    /// at the evaluated time: finite or not, an array of any count the
    /// program's fixed topology admits. False with the reason, changing
    /// nothing, when the evaluator refuses it.
    virtual bool SetHostInput(size_t input, const RigExecHostValue &value,
                              std::string *error) = 0;
    /// Input \p input holds no value, as a source whose read fails there;
    /// \p blocked says an explicit block caused it.
    virtual bool ClearHostInput(size_t input, bool blocked,
                                std::string *error) = 0;
    /// Input \p input goes back to what the evaluator holds without a push.
    virtual bool ResetHostInput(size_t input, std::string *error) = 0;
    /// Ends one push. \p timeMoved says the source moved to another time,
    /// so what a time change recomputes runs even where no value changed.
    virtual void CommitHostInputs(bool timeMoved) = 0;
};

} // namespace rigExec

#endif
