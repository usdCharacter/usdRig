#include "kinds.h"

namespace rigExec {
namespace eval {

// The ordinals the shared contract names, pinned against the schema.
static_assert(static_cast<uint8_t>(fb::StepKind::OpNode) == 0 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainHead) == 1 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainRange) == 2 &&
                  static_cast<uint8_t>(fb::StepKind::OpChainTail) == 3,
              "the op step kinds are 0 to 3 (eval::OpStepKind)");

const char *
StepKindName(StepKind kind)
{
    return fb::EnumNameStepKind(kind);
}

} // namespace eval
} // namespace rigExec
