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
    /// Whether the edits so far leave the structure digest to be computed
    /// by the next settle: a notice that could move it has come.
    static bool StructureDirty(const RigExecRigEvaluator &e)
    {
        return e._rigState.StructureDirty();
    }
};

} // namespace rigExec

#endif
