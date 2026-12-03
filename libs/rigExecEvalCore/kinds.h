// The step kinds EvalCore runs, in the ordinals the wire schema and the baked
// program agree on: rigexec.fbs declares its StepKind as
// "RigExecBakedStepKind, in the same order".
#ifndef RIGEXEC_EVAL_CORE_KINDS_H
#define RIGEXEC_EVAL_CORE_KINDS_H

#include <cstddef>
#include <cstdint>

namespace rigExec {
namespace fb {
// The generated wire schema (rigExecBinary/generated/rigexec_generated.h)
// defines this enum. It is declared here without its enumerators so the
// header-only step contract, which every op kernel includes, does not parse
// that 1.3 MB header; kinds.cpp pins the ordinals below against the
// definition.
enum class StepKind : uint8_t;
} // namespace fb

/// The same alias format.h declares.
using RigExecWireStepKind = fb::StepKind;

namespace eval {

/// The wire ordinal of a step; the same spelling the baked enum uses.
using StepKind = RigExecWireStepKind;

/// The schema's ordinals, for code that has not included the wire schema.
constexpr StepKind StepKindOpNode = static_cast<StepKind>(0);
constexpr StepKind StepKindOpChainHead = static_cast<StepKind>(1);
constexpr StepKind StepKindOpChainRange = static_cast<StepKind>(2);
constexpr StepKind StepKindOpChainTail = static_cast<StepKind>(3);

/// One past the last ordinal.
constexpr std::size_t StepKindCount =
    static_cast<std::size_t>(StepKindOpChainTail) + 1;

/// The kind's name, spelled by the schema the wire enum is generated from.
const char *StepKindName(StepKind kind);

} // namespace eval
} // namespace rigExec

#endif // RIGEXEC_EVAL_CORE_KINDS_H
