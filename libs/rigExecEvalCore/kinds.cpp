#include "kinds.h"

#include "rigExecBinary/format.h"

namespace rigExec {
namespace eval {

// The ordinals the shared contract names, pinned against the schema.
static_assert(static_cast<uint8_t>(fb::StepKind::OpNode) == 0 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainHead) == 1 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainRange) == 2 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainTail) == 3,
              "the op step kinds are 0 to 3 (eval::OpStepKind)");
static_assert(StepKindOpNode == fb::StepKind::OpNode &&
                  StepKindOpChainHead == fb::StepKind::OpChainHead &&
                  StepKindOpChainRange == fb::StepKind::OpChainRange &&
                  StepKindOpChainTail == fb::StepKind::OpChainTail &&
                  StepKindOpChainTail == fb::StepKind::MAX,
              "kinds.h spells the schema's step kinds");

const char *
StepKindName(StepKind kind)
{
    return fb::EnumNameStepKind(kind);
}

} // namespace eval
} // namespace rigExec
