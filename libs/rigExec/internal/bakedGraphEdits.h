#ifndef RIGEXEC_INTERNAL_BAKED_GRAPH_EDITS_H
#define RIGEXEC_INTERNAL_BAKED_GRAPH_EDITS_H

/// Reads a compiled program's steps gain or lose in place: the operation
/// graph, the steps, the clusters and the clusters' closures say what Build
/// would have declared. No step is made or renumbered.

#include "rigExec/internal/bakedProgramImpl.h"

#include <vector>

namespace rigExec {

/// Step \p reader reading \p slot of \p domain, which step \p writer writes.
struct RigExecBakedStepRead {
    uint32_t writer = 0, reader = 0;
    RigExecBakedSlotDomain domain = RigExecBakedSlotDomain::OpValue;
    uint32_t slot = 0;
};

/// Whether the graph can gain \p reads: none closes a cycle or has a history
/// tick run a step without what it reads.
bool RigExecBakedReadsFit(const RigExecBakedProgramImpl &program,
                          const std::vector<RigExecBakedStepRead> &reads);

/// Adds \p reads, which fit. False when one names no value of the program,
/// some of them added.
bool RigExecBakedAddReads(RigExecBakedProgramImpl *program,
                          const std::vector<RigExecBakedStepRead> &reads);

/// Takes \p reads away, and each edge nothing else asks for.
void RigExecBakedDropReads(RigExecBakedProgramImpl *program,
                           const std::vector<RigExecBakedStepRead> &reads);

} // namespace rigExec

#endif
