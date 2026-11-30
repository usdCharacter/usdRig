#ifndef RIGEXEC_BAKED_SCHEDULE_SHARED_H
#define RIGEXEC_BAKED_SCHEDULE_SHARED_H

#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/compiledProgram.h"
#include "rigExec/internal/pathText.h"

#include <string>

namespace rigExec {

std::string StepLabel(const RigExecBakedProgramImpl &, const RigExecBakedStep &,
                      RigExecPathText &);

} // namespace rigExec

#endif
