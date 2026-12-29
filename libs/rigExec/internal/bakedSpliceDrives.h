#ifndef RIGEXEC_INTERNAL_BAKED_SPLICE_DRIVES_H
#define RIGEXEC_INTERNAL_BAKED_SPLICE_DRIVES_H

/// Pose interpolators a compiled program takes in place: one that appears
/// fills room Build kept (RigExecRigEvaluator::SetEditRoom), one that goes
/// leaves it again, and one whose poses change solves anew within the slots
/// it has. No step is made or renumbered.

#include "rigExec/internal/bakedProgramImpl.h"

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecScenePoseInterpolatorDescriptor;

/// One pose interpolator and what it is to solve: null when it goes.
struct RigExecBakedDriveSplice {
    pxr::SdfPath path;
    std::shared_ptr<const RigExecScenePoseInterpolatorDescriptor> descriptor;
};

/// Whether \p path, which \p program files, is a pose interpolator's own: its
/// prim or what it is enabled by.
bool RigExecBakedIsDrivePath(const RigExecBakedProgramImpl &program,
                             const pxr::SdfPath &path);

/// Gives each interpolator what it is to solve and has the next run run it.
/// False, with \p why, when an edit asks for more: \p touched is then set
/// when \p program holds part of it and must be rebuilt.
bool
RigExecBakedSpliceDrives(RigExecBakedProgramImpl *program,
                         const std::vector<RigExecBakedDriveSplice> &splices,
                         bool *touched, std::string *why);

} // namespace rigExec

#endif
