// Helpers the baked program's build, bakeability and run files share.
#ifndef RIGEXEC_BAKED_PROGRAM_SHARED_H
#define RIGEXEC_BAKED_PROGRAM_SHARED_H

#include "rigExec/api/assetTransform.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/tf/token.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"
#include "pxr/usd/usdGeom/xformCache.h"

#include <cstring>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace rigExec {

namespace bakedProgramDetail {

/// Appends a step of \p kind about \p object and returns it.
inline RigExecBakedStep &
AddStep(RigExecBakedProgramImpl *program, RigExecBakedStepKind kind, int object,
        int part = -1)
{
    RigExecBakedStep step;
    step.kind = kind;
    step.object = object;
    step.part = part;
    step.maxDiagnostics = 0;
    program->steps.push_back(std::move(step));
    return program->steps.back();
}

/// An op node step of \p family keeping the identity of \p kind.
inline RigExecBakedStep &
AddOriginStep(RigExecBakedProgramImpl *program, RigExecBakedOpFamily family,
              RigExecBakedOpOriginKind kind, int object, int part)
{
    RigExecBakedOpOrigin origin;
    origin.family = family;
    origin.kind = kind;
    origin.object = int32_t(object);
    origin.part = int32_t(part);
    RigExecBakedStep &step = AddStep(program, RigExecBakedStepKind::OpNode,
                                     int(program->opNodeOrigins.size()));
    step.maxDiagnostics = 1;
    program->opNodeOrigins.push_back(origin);
    return step;
}

inline SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (prim) {
        if (const UsdRelationship rel = prim.GetRelationship(name)) {
            rel.GetTargets(&targets);
        }
    }
    return targets;
}

// The three placeable weight shapes.
inline bool
_IsVolumeWeightTypeName(const TfToken &type)
{
    return type == SchemaTypeName::RigExecSphereWeight ||
           type == SchemaTypeName::RigExecPlaneWeight ||
           type == SchemaTypeName::RigExecCurveWeight;
}

// The volumes the walk places (_nativeVolumeProviders) that have no
// volume-typed provider slot, so the program could not place or publish
// them. Expected empty: compile seeds every discovered volume as a provider
// (seedProvider over the taps, rigEvaluatorCompile.cpp). The converse is
// not checked because it does not hold: a constraint can name a volume
// outside the rig as a source, which makes it a provider without a tap,
// and the program then holds a slot the walk never places (placedVolumes).
inline std::vector<SdfPath>
_WalkVolumesWithoutASlot(const std::set<SdfPath> &programVolumes,
                         const std::set<SdfPath> &walkVolumes)
{
    std::vector<SdfPath> missing;
    for (const SdfPath &path : walkVolumes) {
        if (!programVolumes.count(path)) {
            missing.push_back(path);
        }
    }
    return missing;
}

// The solvers the walk runs in a batch.
template <class Batches>
std::set<SdfPath>
_BatchedSolvers(const Batches &batches)
{
    std::set<SdfPath> batched;
    for (const auto &batch : batches) {
        for (const SdfPath &solverPath : batch.solvers) {
            batched.insert(solverPath);
        }
    }
    return batched;
}

// The read-phase solver checkpoints no batched solver commits: a pair
// (joint, solver) the compile named whose solver is not batched or does not
// bind the joint. "Is an aggregate solver" is _solverDependencies membership:
// every discovered solver is a key there.
inline std::vector<SdfPath>
_SolverCheckpointsWithoutAnOutput(
    const std::map<SdfPath, std::set<SdfPath>> &snapshots,
    const std::map<SdfPath, std::set<SdfPath>> &solverDependencies,
    const std::map<SdfPath, std::vector<std::pair<SdfPath, int>>> &solverJoints,
    const std::set<SdfPath> &batched)
{
    std::vector<SdfPath> missing;
    for (const auto &[joint, movers] : snapshots) {
        for (const SdfPath &mover : movers) {
            if (!solverDependencies.count(mover)) {
                continue;
            }
            bool bound = false;
            const auto joints = solverJoints.find(mover);
            if (batched.count(mover) && joints != solverJoints.end()) {
                for (const auto &[path, element] : joints->second) {
                    bound = bound || path == joint;
                }
            }
            if (!bound) {
                missing.push_back(mover);
            }
        }
    }
    return missing;
}

// A numeric probe time. Selection along a connection chain must not depend on
// which time code the caller asks for, and Default cannot read an attribute
// that carries only time samples, so stability is checked against both.
inline UsdTimeCode
_ProbeTime(const UsdStageRefPtr &stage)
{
    return stage && stage->HasAuthoredTimeCodeRange()
               ? UsdTimeCode(stage->GetStartTimeCode())
               : UsdTimeCode(0.0);
}

inline bool
_SampleIntervening(RigExecBakedProgramImpl *program, UsdTimeCode time)
{
    auto &B = *program;
    if (B.interveningSlots.empty())
        return true;
    UsdGeomXformCache cache(time);
    RigExecBakedStageInputEdit edit(B);
    bool written = true;
    for (size_t k = 0; k < B.interveningSlots.size(); ++k) {
        const size_t slot = size_t(B.interveningSlots[k]);
        GfMatrix4d matrix(1.0);
        RigExecTransformRelativeToAnchor(
            &cache, B.stage->GetPrimAtPath(B.paths[slot].GetParentPath()),
            B.stage->GetPrimAtPath(B.interveningAnchors[k]), &matrix);
        written = edit.Intervening(slot, matrix) && written;
    }
    return edit.Commit() && written;
}

} // namespace bakedProgramDetail

} // namespace rigExec

#endif
