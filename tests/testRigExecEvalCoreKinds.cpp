// Witness that EvalCore's step kinds are the ordinals the baked program and
// the wire schema already agree on: same numbers, same spellings.
#include "rigExec/internal/bakedProgramImpl.h"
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
    CHECK(eval::StepKindCount == 34);
    // An op kind is spelled as the baked kind of its ordinal; the other
    // ordinals have no wire name or no baked kind.
    size_t named = 0;
    for (size_t i = 0; i < eval::StepKindCount; ++i) {
        const auto kind = static_cast<eval::StepKind>(i);
        const char *name = eval::StepKindName(kind);
        if (!*name)
            continue;
        ++named;
        if (i >= size_t(RigExecBakedStepKind::OpNode))
            CHECK(std::strcmp(name,
                              RigExecBakedStepKindName(
                                  static_cast<RigExecBakedStepKind>(i))) == 0);
    }
    CHECK(named == 7);
    CHECK(eval::StepKindName(
              static_cast<eval::StepKind>(eval::StepKindCount))[0] == '\0');
    CHECK(static_cast<uint8_t>(eval::StepKind::ChainInputs) == 25);
    CHECK(static_cast<uint8_t>(eval::StepKind::OpNode) == 30);
    CHECK(static_cast<uint8_t>(eval::StepKind::OpChainRange) == 32);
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
