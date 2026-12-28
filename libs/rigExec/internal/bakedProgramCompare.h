#ifndef RIGEXEC_INTERNAL_BAKED_PROGRAM_COMPARE_H
#define RIGEXEC_INTERNAL_BAKED_PROGRAM_COMPARE_H

/// Two compiled programs compared by what they hold rather than by how it is
/// numbered: a program an edit was patched into and one compiled from the
/// edited stage say the same things, in another order and with gaps.

#include "rigExec/internal/bakedProgramImpl.h"

#include <string>
#include <vector>

namespace rigExec {

/// What \p program holds, a line per fact and sorted: the paths it is
/// invalidated by, its leaves, each geometry revision's channels, pins and
/// vertex groups, its property chains and pose weights, and every step's
/// reads, writes, sources and predecessors. A leaf is named by its reader
/// and path, a slot by the step that writes it. How steps are clustered is
/// the schedule's own affair and left out; that the clusters' closures cover
/// the edges between them is a line of its own.
std::vector<std::string>
RigExecBakedProgramFacts(const RigExecBakedProgramImpl &program);

/// The facts only one of the two holds, up to \p limit lines, "-" before
/// what \p a lacks and "+" before what \p b lacks. Empty when they hold the
/// same.
std::string RigExecBakedProgramDifference(const RigExecBakedProgramImpl &a,
                                          const RigExecBakedProgramImpl &b,
                                          size_t limit = 20);

/// Whether \p step is room Build kept for an edit to fill, which runs nothing.
bool RigExecBakedIsRoom(const RigExecBakedProgramImpl &program,
                        const RigExecBakedStep &step);

/// The steps an edit of \p program's inputs reached, as the facts name them:
/// room for an edit to fill is not among them.
std::vector<std::string>
RigExecBakedProgramClosedSteps(const RigExecBakedProgramImpl &program);

} // namespace rigExec

#endif
