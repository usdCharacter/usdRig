#ifndef RIGEXEC_API_COMPILE_H
#define RIGEXEC_API_COMPILE_H

#include "rigExec/api/rigDesc.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

class RigExecProgram;

struct RigExecCompileOptions {
    size_t maxBatchNodes = 0;
    bool useSimd = true;
    size_t rangeGrain = 0;
    size_t rangeThreshold = 0;
    bool hostOrder = false;
    bool hostBatches = false;
    bool hostCompiledOrder = false;
    std::vector<uint32_t> hostLevels;
};

std::shared_ptr<const RigExecProgram>
RigExecCompile(const RigExecRigDesc &desc,
               const RigExecCompileOptions &options = {},
               std::string *error = nullptr);

std::shared_ptr<const RigExecProgram>
RigExecRebatch(const RigExecRigDesc &desc, const RigExecProgram &compiled,
               const std::vector<uint32_t> &hostLevels,
               std::string *error = nullptr);

} // namespace rigExec

#endif
