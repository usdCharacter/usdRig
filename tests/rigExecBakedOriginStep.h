// Hand-built op node steps for tests that assemble a baked program by hand.
#ifndef RIGEXEC_TESTS_BAKED_ORIGIN_STEP_H
#define RIGEXEC_TESTS_BAKED_ORIGIN_STEP_H

#include "rigExec/internal/bakedProgramImpl.h"

#include <cstdint>

namespace rigExecTest {

/// An OpNode step of \p family keeping \p kind's identity with \p object and
/// \p part, its origin appended to \p B's opNodeOrigins. The caller pushes
/// the step.
inline rigExec::RigExecBakedStep
OriginStep(rigExec::RigExecBakedProgramImpl &B,
           rigExec::RigExecBakedOpFamily family,
           rigExec::RigExecBakedOpOriginKind kind, int object, int part = -1)
{
    rigExec::RigExecBakedOpOrigin origin;
    origin.family = family;
    origin.kind = kind;
    origin.object = int32_t(object);
    origin.part = int32_t(part);
    rigExec::RigExecBakedStep step;
    step.kind = rigExec::RigExecBakedStepKind::OpNode;
    step.object = int(B.opNodeOrigins.size());
    B.opNodeOrigins.push_back(origin);
    return step;
}

} // namespace rigExecTest

#endif
