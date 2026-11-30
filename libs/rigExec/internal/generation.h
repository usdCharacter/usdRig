#ifndef RIGEXEC_GENERATION_H
#define RIGEXEC_GENERATION_H

#include "rigExec/api/cancellation.h"

namespace rigExec {

inline bool
RigExecGenerationCheckAtStart(const RigExecCancellationToken &cancel)
{
    return !cancel.IsCanceled();
}

inline bool
RigExecGenerationCheckBeforePublish(const RigExecCancellationToken &cancel)
{
    return !cancel.IsCanceled();
}

} // namespace rigExec

#endif // RIGEXEC_GENERATION_H
