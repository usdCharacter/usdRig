#ifndef RIGEXEC_BAKED_OP_GRAPH_H

#define RIGEXEC_BAKED_OP_GRAPH_H

#include "rigExec/internal/bakedProgramImpl.h"

namespace rigExec {

bool RigExecBakedEffectiveMemo(const RigExecBakedProgramImpl &, uint32_t,
                               std::string *, std::vector<uint32_t> *,
                               std::vector<std::pair<uint32_t, uint32_t>> *,
                               bool contentLeaves = false);
bool RigExecBakedCompileOpGraph(RigExecBakedProgramImpl *, std::string *);

bool RigExecBakedTranslateOpGraph(RigExecBakedProgramImpl *, std::string *);

bool RigExecBakedExecuteOpGraph(RigExecBakedProgramImpl *, UsdTimeCode, bool);

} // namespace rigExec

#endif
