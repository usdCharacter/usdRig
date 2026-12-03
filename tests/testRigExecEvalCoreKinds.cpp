// Witness that EvalCore's step kinds are the ordinals the baked program and
// the wire schema already agree on: same numbers, same spellings.
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecBinary/format.h"
#include "rigExecEvalCore/kinds.h"
#include "rigExecEvalCore/step.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <cstddef>

using namespace rigExec;
namespace {
int failures = 0;
#define CHECK(value)                                                           \
    do {                                                                       \
        if (!(value)) {                                                        \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #value);       \
        }                                                                      \
    } while (0)

void
CheckOrdinals()
{
    CHECK(eval::StepKindCount == 4);
    // Every ordinal is spelled as the baked kind of the same ordinal.
    for (size_t i = 0; i < eval::StepKindCount; ++i) {
        const auto kind = static_cast<eval::StepKind>(i);
        CHECK(std::strcmp(eval::StepKindName(kind),
                          RigExecBakedStepKindName(
                              static_cast<RigExecBakedStepKind>(i))) == 0);
    }
    CHECK(eval::StepKindName(
              static_cast<eval::StepKind>(eval::StepKindCount))[0] == '\0');
    CHECK(static_cast<uint8_t>(eval::StepKind::OpNode) == 0);
    CHECK(static_cast<uint8_t>(eval::StepKind::OpChainTail) == 3);
}

void
CheckStepShape()
{
    eval::StepRef step{static_cast<uint32_t>(eval::StepKind::OpNode), 3, 1, 7};
    eval::StepResult result{eval::Outcome::Held, 0};
    CHECK(step.kind == static_cast<uint32_t>(eval::StepKind::OpNode));
    CHECK(result.outcome == eval::Outcome::Held);
    CHECK(result.detail == 0);
}
} // namespace
int
main()
{
    CheckOrdinals();
    CheckStepShape();
    std::printf("EvalCoreKinds: %d failures\n", failures);
    return failures ? 1 : 0;
}
