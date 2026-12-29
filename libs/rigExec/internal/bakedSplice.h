#ifndef RIGEXEC_INTERNAL_BAKED_SPLICE_H
#define RIGEXEC_INTERNAL_BAKED_SPLICE_H

/// Structural edits a compiled program takes in place: the shapes of a blend
/// shape mover that appear, go, or change. What the program then holds is
/// what a compile of the edited stage would hold, in another order; what a
/// shape leaves behind the next one takes, so a program never holds more
/// than its fullest state asked for. Anything else is a full compile's.

#include "rigExec/internal/bakedProgramImpl.h"

#include <set>
#include <string>
#include <vector>

namespace rigExec {

/// One blend shape revision and the shapes it is to have.
struct RigExecBakedBlendSplice {
    int chain = -1;
    int revision = -1;
    RigExecRevisionBinding binding;
    /// Blend inputs whose prims an edit replaced: read anew even where the
    /// binding names them as it did.
    std::set<pxr::SdfPath> renewed;
};

/// Whether \p program holds something at or under \p prim beside what the
/// shapes at or under one of \p replaced are read through and what pose
/// interpolators hold of themselves: another reader of theirs, which a
/// splice would leave behind. A reader of one of \p standing, pose weights
/// the edit left what they were, reads on. What only the property chains
/// writing \p gone read there, and the shapes through them, does not count:
/// those chains go first (bakedSpliceChains.h).
bool RigExecBakedReadBesideShapes(const RigExecBakedProgramImpl &program,
                                  const pxr::SdfPath &prim,
                                  const std::set<pxr::SdfPath> &replaced,
                                  const std::set<pxr::SdfPath> &standing,
                                  const std::set<pxr::SdfPath> &gone = {});

/// Fills \p program's spareOps, so an edit copies no op program.
void RigExecBakedKeepSpareOps(RigExecBakedProgramImpl *program);

/// Gives each revision its shapes and has the next run rerun its chain.
/// False, with \p why, when an edit asks for more: \p touched is then set
/// when \p program holds part of it and must be rebuilt.
bool
RigExecBakedSpliceBlends(RigExecBakedProgramImpl *program,
                         const std::vector<RigExecBakedBlendSplice> &splices,
                         bool *touched, std::string *why);

} // namespace rigExec

#endif
