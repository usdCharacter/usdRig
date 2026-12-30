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

/// \p difference (RigExecBakedProgramDifference of a program and a compile's)
/// without the lines its promoted avars account for. A channel whose first
/// key or sample a program took by patching its slot to a per-frame read
/// keeps the facts of the constant it was built with, where a compile binds
/// it varying. \p promoted: their attributes. Of one of them, and of the
/// steps its constant wakes, these lines go and no other:
///   + rebuild ATTRIBUTE
///   - liveInput ATTRIBUTE
///   + watch 5 1.ATTRIBUTE wakes STEP
///   - watch 5 0.ATTRIBUTE wakes any step
///   - reach time STEP
///   - step STEP varying 1xyz with + step STEP varying 0xyz, xyz the same
/// Any other line of the same attribute or step, and every line of another
/// avar of the same prim, stays.
std::string
RigExecBakedDifferenceBeyondPromotedAvars(const std::string &difference,
                                          const std::vector<SdfPath> &promoted);

/// Whether \p step is room Build kept for an edit to fill, which runs nothing.
bool RigExecBakedIsRoom(const RigExecBakedProgramImpl &program,
                        const RigExecBakedStep &step);

/// The steps an edit of \p program's inputs reached, as the facts name them:
/// room for an edit to fill is not among them.
std::vector<std::string>
RigExecBakedProgramClosedSteps(const RigExecBakedProgramImpl &program);

} // namespace rigExec

#endif
