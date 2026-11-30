#ifndef RIGEXEC_INTERNAL_EXEC_VIEW_H
#define RIGEXEC_INTERNAL_EXEC_VIEW_H

#include "rigExec/api/frameView.h"
#include "rigExec/api/view.h"
#include "rigExec/internal/exec/run.h"

namespace rigExec {

struct RigExecViewAccess {
    static RigExecValueView Output(const RigExecRun &run,
                                   RigExecOutputId output,
                                   std::string *error = nullptr);
    static RigExecFrameView Frame(const RigExecRun &run, std::string *error);
    static RigExecFrameView Outputs(const RigExecRun &run,
                                    const RigExecOutputId *outputs,
                                    size_t count, std::string *error);
    static RigExecValueView Lend(std::shared_ptr<const void> owner,
                                 std::atomic<uint32_t> *pins, const void *data,
                                 const RigExecTypeHandle *type,
                                 uint64_t generation);
};

} // namespace rigExec

#endif
