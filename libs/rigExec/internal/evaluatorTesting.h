#ifndef RIGEXEC_EVALUATOR_TESTING_H
#define RIGEXEC_EVALUATOR_TESTING_H

// Evaluator state that only tests read. Not part of the facade.

#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/compileMemo.h"

#include <cstddef>

namespace rigExec {

struct RigExecEvaluatorTesting {
    /// History ticks run so far.
    static size_t HistoryTickCount(const RigExecRigEvaluator &e)
    {
        return e.GetHistoryTickCountForTesting();
    }
    /// What the compiles so far kept (compileMemo.h).
    static const RigExecCompileMemo &CompileMemo(const RigExecRigEvaluator &e)
    {
        return *e._compileMemo;
    }
};

} // namespace rigExec

#endif
