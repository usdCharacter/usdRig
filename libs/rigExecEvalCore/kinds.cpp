#include "kinds.h"

namespace rigExec {
namespace eval {

// The ordinals the shared contract names, pinned against the schema.
static_assert(static_cast<uint8_t>(fb::StepKind::ChainInputs) == 25,
              "ChainInputs keeps its ordinal");
static_assert(static_cast<uint8_t>(fb::StepKind::OpNode) == 30 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainHead) == 31 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainRange) == 32,
              "the op step kinds are 30, 31 and 32 (eval::OpStepKind)");

const char *
StepKindName(StepKind kind)
{
    return fb::EnumNameStepKind(kind);
}

} // namespace eval
} // namespace rigExec
