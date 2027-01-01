// Poses that come, go or change, taken up without a compile. An interpolator
// is known to the compiled rig through its record, its part of the digest and
// the program's step that solves it (bakedSpliceDrives.h).

#include "rigExec/internal/rigEvaluatorSpliceDrives.h"

#include "rigExec/api/sceneDispatch.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/rigEvaluatorDependencies.h"
#include "rigExecScene/poseSceneTranslation.h"
#include "rigExecScene/sceneDescriptors.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <map>

namespace rigExec {

using namespace evaluatorDetail;

namespace {

const TfToken _pose(SchemaTypeName::RigExecPose);
const TfToken _poseInterpolator(SchemaTypeName::RigExecPoseInterpolator);
const TfToken _enabled(SchemaAttrText::inputsEnabled);
const TfToken _driver(SchemaAttrText::rigExecDriver);

} // namespace

SdfPath
RigExecDriveOfProperty(const UsdStagePtr &stage, const SdfPath &property)
{
    const UsdPrim prim = stage->GetPrimAtPath(property.GetPrimPath());
    if (!prim || !property.IsPropertyPath())
        return SdfPath();
    const bool constant = TfStringStartsWith(property.GetName(), "rigExec:");
    // What an interpolator is enabled by is a frame's to read; a pose is in
    // the solve or not.
    if (prim.GetTypeName() == _poseInterpolator)
        return constant ? prim.GetPath() : SdfPath();
    return prim.GetTypeName() == _pose &&
                   prim.GetParent().GetTypeName() == _poseInterpolator &&
                   (constant || property.GetNameToken() == _enabled)
               ? prim.GetParent().GetPath()
               : SdfPath();
}

bool
RigExecIsPlainDrive(const UsdPrim &prim)
{
    for (const UsdAttribute &attribute : prim.GetAuthoredAttributes())
        if (attribute.HasAuthoredConnections() ||
            attribute.ValueMightBeTimeVarying() ||
            attribute.GetNumTimeSamples() > 0)
            return false;
    return true;
}

bool
RigExecRigEvaluator::_GatherDrives(const std::set<SdfPath> &resynced,
                                   _DriveSplice *drives)
{
    std::set<SdfPath> changed = _pendingSplice.drives;
    for (const _PoseInterpolator &record : _poseInterpolators)
        for (const SdfPath &prim : resynced) {
            if (record.prim.HasPrefix(prim) || prim.HasPrefix(record.prim))
                changed.insert(record.prim);
            for (const SdfPath &dial : record.driverAttributes)
                if (dial.HasPrefix(prim))
                    return false;
        }
    for (const SdfPath &path : resynced) {
        const UsdPrim prim = _stage->GetPrimAtPath(path);
        if (!prim || !prim.IsActive())
            continue;
        for (const UsdPrim &part : UsdPrimRange(prim))
            if (part.GetTypeName() == _poseInterpolator)
                changed.insert(part.GetPath());
    }
    if (changed.empty())
        return true;
    RigExecProfilePhases phases(&_profiler, "compile");
    phases.Next("Settle.Splice.Scene");
    // All a pose interpolator is translated from: itself, its poses, and what
    // its driver and the prims that stands under are.
    std::set<SdfPath> read, providers;
    for (const SdfPath &path : changed) {
        const UsdPrim prim = _stage->GetPrimAtPath(path);
        if (!prim || !prim.IsActive())
            continue;
        read.insert(path);
        for (const UsdPrim &pose : prim.GetAllChildren())
            read.insert(pose.GetPath());
        SdfPathVector joints;
        if (const UsdRelationship rel = prim.GetRelationship(_driver))
            rel.GetForwardedTargets(&joints);
        for (const SdfPath &joint : joints)
            providers.insert(joint.GetPrimPath());
    }
    std::string error;
    RigExecSceneDescriptors scene;
    if (!read.empty() && !RigExecDispatchCaptureScenePrims(
                             _stage, _rigPath, {UsdTimeCode::Default()}, read,
                             providers, &scene, &error))
        return false;
    phases.Next("Settle.Splice.Poses");
    for (const SdfPath &path : changed) {
        // A connection that switched it is filed under what it led to.
        if (_rigState.digestGate.connected.count(path.AppendProperty(_enabled)))
            return false;
        const UsdPrim prim = _stage->GetPrimAtPath(path);
        RigExecBakedDriveSplice splice;
        splice.path = path;
        if (prim && prim.IsActive()) {
            // An ML mover's network and animated maps are a compile's.
            if (prim.GetTypeName() != _poseInterpolator ||
                !RigExecIsPlainDrive(prim))
                return false;
            for (const UsdPrim &pose : prim.GetChildren())
                if (!RigExecIsPlainDrive(pose))
                    return false;
            auto descriptor =
                std::make_shared<RigExecScenePoseInterpolatorDescriptor>();
            // What a compile would refuse, it is to say itself.
            if (!RigExecDispatchTranslateScenePoseInterpolator(
                    scene, path, descriptor.get(), &error))
                return false;
            for (const auto *weights :
                 {&descriptor->poseWeights, &descriptor->disabledPoseWeights})
                drives->weights.insert(weights->begin(), weights->end());
            drives->notes.insert(drives->notes.end(), descriptor->notes.begin(),
                                 descriptor->notes.end());
            splice.descriptor = std::move(descriptor);
        }
        drives->splices.push_back(std::move(splice));
    }
    return true;
}

bool
RigExecRigEvaluator::_SpliceDrives(_DriveSplice *drives, bool *touched)
{
    if (drives->splices.empty())
        return true;
    std::string why;
    if (!RigExecBakedSpliceDrives(_bakedProgram->_impl.get(), drives->splices,
                                  touched, &why))
        return false;
    std::map<SdfPath, _PoseInterpolator> records;
    for (_PoseInterpolator &record : _poseInterpolators)
        records[record.prim] = std::move(record);
    for (const RigExecBakedDriveSplice &splice : drives->splices) {
        if (!splice.descriptor) {
            records.erase(splice.path);
            continue;
        }
        _PoseInterpolator record;
        record.prim = splice.path;
        record.descriptor = splice.descriptor;
        record.driver = splice.descriptor->driver;
        record.driverParent = splice.descriptor->parent;
        record.poseWeights = splice.descriptor->poseWeights;
        record.disabledPoseWeights = splice.descriptor->disabledPoseWeights;
        records[splice.path] = std::move(record);
    }
    // In the order a compile finds them.
    _poseInterpolators.clear();
    _poseWeightProperties.clear();
    for (const SdfPath &path : _DiscoverPoseInterpolators(_stage, _rigPath)) {
        const auto found = records.find(path);
        if (found == records.end())
            continue;
        const _PoseInterpolator &record = found->second;
        for (const auto *weights :
             {&record.disabledPoseWeights, &record.poseWeights})
            _poseWeightProperties.insert(_poseWeightProperties.end(),
                                         weights->begin(), weights->end());
        _poseInterpolators.push_back(std::move(found->second));
    }
    return true;
}

} // namespace rigExec
