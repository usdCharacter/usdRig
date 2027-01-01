#ifndef RIGEXEC_INTERNAL_RIG_EVALUATOR_SPLICE_DRIVES_H
#define RIGEXEC_INTERNAL_RIG_EVALUATOR_SPLICE_DRIVES_H

/// The pose interpolators an edit changes, as _SpliceCompiledRig takes them
/// up (rigEvaluatorSplice.cpp).

#include "rigExec/internal/rigEvaluatorInternal.h"

#include "rigExec/internal/bakedSpliceDrives.h"

#include <set>
#include <string>
#include <vector>

namespace rigExec {

/// What an edit makes of the rig's pose interpolators.
struct RigExecRigEvaluator::_DriveSplice {
    std::vector<RigExecBakedDriveSplice> splices;
    /// The weights their poses publish now.
    std::set<SdfPath> weights;
    std::vector<std::string> notes;
};

/// The pose interpolator whose solve \p property is a constant of: its own or
/// one of its poses'. Empty when it is anything else's.
SdfPath RigExecDriveOfProperty(const UsdStagePtr &stage,
                               const SdfPath &property);

/// Whether interpolator or pose \p prim says all of itself in values: none of
/// its attributes is connected or animated.
bool RigExecIsPlainDrive(const UsdPrim &prim);

} // namespace rigExec

#endif
