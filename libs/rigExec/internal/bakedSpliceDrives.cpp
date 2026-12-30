#include "rigExec/internal/bakedSpliceDrives.h"

#include "rigExec/internal/bakedGraphEdits.h"
#include "rigExec/internal/bakedKeyTable.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/bakedSplice.h"
#include "rigExecScene/poseSceneTranslation.h"
#include "rigExecSchema/schemaNames.h"

#include <algorithm>

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Drive = RigExecBakedPoseInterpolator;
using Domain = RigExecBakedSlotDomain;

const TfToken kEnabled(SchemaAttrText::inputsEnabled);

int
SlotOf(const Baked &B, const SdfPath &path)
{
    const auto found = std::find(B.paths.begin(), B.paths.end(), path);
    return found == B.paths.end() ? -1 : int(found - B.paths.begin());
}

/// The step running interpolator \p object, or kRigExecInvalidIndex.
uint32_t
StepOf(const Baked &B, size_t object)
{
    for (size_t i = 0; i < B.steps.size(); ++i) {
        const RigExecBakedOpOrigin *origin =
            RigExecBakedOriginOf(B, B.steps[i]);
        if (origin &&
            origin->family == RigExecBakedOpFamily::PoseInterpolator &&
            size_t(origin->object) == object)
            return uint32_t(i);
    }
    return kRigExecInvalidIndex;
}

/// The step writing \p slot of \p domain, or kRigExecInvalidIndex.
uint32_t
WriterOf(const Baked &B, Domain domain, uint32_t slot)
{
    for (size_t i = 0; i < B.steps.size(); ++i)
        for (const RigExecBakedSlotRange &range : B.steps[i].writes)
            if (range.domain == domain && slot >= range.begin &&
                slot < range.end)
                return uint32_t(i);
    return kRigExecInvalidIndex;
}

/// What an edit makes of one interpolator.
struct Plan {
    const RigExecBakedDriveSplice *splice = nullptr;
    size_t object = 0;
    uint32_t step = 0;
    int driver = -1, parent = -1;
    std::vector<RigExecBakedStepRead> gained, lost;
};

/// What interpolator step \p step reads of \p driver and \p parent: each
/// one's final frame, and its rest where that is a value of its own.
bool
FrameReads(const Baked &B, uint32_t step, int driver, int parent,
           std::vector<RigExecBakedStepRead> *reads)
{
    for (const int slot : {driver, parent}) {
        if (slot < 0)
            continue;
        const uint32_t version = uint32_t(B.finLast[size_t(slot)]);
        const uint32_t writer = WriterOf(B, Domain::PoseFin, version);
        if (writer == kRigExecInvalidIndex)
            return false;
        reads->push_back({writer, step, Domain::PoseFin, version});
        if (B.slotKind[size_t(slot)] != RigExecBakedSlotKind::FirstFramePose)
            continue;
        const uint32_t rest = WriterOf(B, Domain::Rest, uint32_t(slot));
        if (rest == kRigExecInvalidIndex)
            return false;
        reads->push_back({rest, step, Domain::Rest, uint32_t(slot)});
    }
    return true;
}

/// Judges \p splice, writing nothing. \p taken is the room others fill.
const char *
Judge(const Baked &B, const RigExecBakedDriveSplice &splice,
      std::set<size_t> *taken, Plan *plan)
{
    if (!B.editRoom || !B.opProgram || !B.opState || !B.stage)
        return "the program keeps no room for a pose";
    plan->splice = &splice;
    size_t standing = B.poseInterpolators.size(), room = standing;
    for (size_t k = 0; k < B.poseInterpolators.size(); ++k) {
        const Drive &drive = B.poseInterpolators[k];
        if (!drive.spare && drive.path == splice.path)
            standing = k;
        else if (drive.spare && room == B.poseInterpolators.size() &&
                 !taken->count(k))
            room = k;
    }
    const bool stands = standing < B.poseInterpolators.size();
    plan->object = stands ? standing : room;
    if (plan->object == B.poseInterpolators.size())
        return splice.descriptor ? "no room for another interpolator"
                                 : "the program has no such interpolator";
    if (!stands && !splice.descriptor)
        return "the program has no such interpolator";
    taken->insert(plan->object);
    const Drive &drive = B.poseInterpolators[plan->object];
    plan->step = StepOf(B, plan->object);
    if (plan->step == kRigExecInvalidIndex)
        return "the interpolator has no step";
    // One driven by numbers or by several frames is the compile's.
    if (stands && (drive.driverSlot < 0 || !drive.extraDriverSlots.empty() ||
                   !drive.valueInputs.empty() || drive.mlSolve ||
                   drive.mapsSolve || !drive.primvarSlots.empty()))
        return "the interpolator is no plain one";
    if (stands && drive.enabled.varying)
        return "what enables the interpolator is no plain value";
    if (stands && !splice.descriptor)
        return FrameReads(B, plan->step, drive.driverSlot, drive.parentSlot,
                          &plan->lost)
                   ? nullptr
                   : "the driver's frame has no step";
    const RigExecScenePoseInterpolatorDescriptor &wanted = *splice.descriptor;
    if (wanted.ml || wanted.maps || !wanted.driverAttributes.empty() ||
        !wanted.extraDrivers.empty() || !wanted.primvarPaths.empty())
        return "the interpolator is no plain one";
    if (wanted.poseWeights.size() + wanted.disabledPoseWeights.size() >
        size_t(drive.weightEnd - drive.weightBegin))
        return "no room for so many poses";
    plan->driver = SlotOf(B, wanted.driver);
    plan->parent = wanted.parent.IsEmpty() ? -1 : SlotOf(B, wanted.parent);
    if (plan->driver < 0 || (plan->parent < 0 && !wanted.parent.IsEmpty()))
        return "the driver is no provider";
    const UsdAttribute enabled =
        B.stage->GetPrimAtPath(splice.path).GetAttribute(kEnabled);
    if (!enabled || enabled.HasAuthoredConnections() ||
        enabled.ValueMightBeTimeVarying() || enabled.GetNumTimeSamples() > 0 ||
        B.chainTargets.count(enabled.GetPath()) || drive.enabled.varying)
        return "what enables the interpolator is no plain value";
    if (stands && drive.driverSlot == plan->driver &&
        drive.parentSlot == plan->parent)
        return nullptr;
    if (stands && !FrameReads(B, plan->step, drive.driverSlot, drive.parentSlot,
                              &plan->lost))
        return "the driver's frame has no step";
    if (!FrameReads(B, plan->step, plan->driver, plan->parent, &plan->gained))
        return "the driver's frame has no step";
    if (!RigExecBakedReadsFit(B, plan->gained))
        return "the driver waits on the interpolator";
    return nullptr;
}

/// Names step \p at as Build would: \p drive's, or room.
void
NameStep(Baked *B, uint32_t at, size_t object)
{
    const Drive &drive = B->poseInterpolators[object];
    RigExecBakedStep &step = B->steps[at];
    // The label is the key's first part, so the rest stands.
    const std::string rest = step.descriptorKey.substr(step.label.size());
    step.label =
        drive.spare ? "room/" + std::to_string(object) : drive.path.GetString();
    step.descriptorKey = step.label + rest;
    B->opGraph.Mutable().ops[at].descriptor.key = step.descriptorKey;
}

/// Files what \p drive is enabled by, under the number and the leaf Build
/// kept for it.
void
BindEnabled(Baked *B, Drive *drive)
{
    struct Sink : RigExecBakedProgramSink {
        int number = -1;
        int Number()
        {
            return number;
        }
    } sink;
    sink.program = B;
    sink.number = drive->enabled.overrideIndex;
    const int leaf = drive->enabled.leaf;
    const UsdPrim prim = B->stage->GetPrimAtPath(drive->path);
    SdfPathVector walk;
    drive->enabled = RigExecBakedBindInput(
        prim, kEnabled, true, UsdTimeCode::Default(), B->chainTargets, &walk);
    drive->enabled.leaf = leaf;
    // The registration of any other input, but for the number.
    RigExecBakedRecordBind(&sink, prim, kEnabled, &drive->enabled, walk);
    drive->enabled.overrideIndex = sink.number;
    B->queriedOverrides[size_t(sink.number)] = drive->enabled.query.IsValid();
    B->leafByPath[prim.GetPath().AppendProperty(kEnabled)].push_back(
        uint32_t(B->leafOfOverride[size_t(sink.number)]));
    RigExecBakedMarkLeaf(B, uint32_t(B->leafOfOverride[size_t(sink.number)]));
}

/// Takes back what BindEnabled filed.
void
UnbindEnabled(Baked *B, Drive *drive)
{
    const SdfPath path = drive->path.AppendProperty(kEnabled);
    B->overridableInputs.erase(path);
    B->leafByPath.erase(path);
    for (std::set<SdfPath> *paths :
         {&B->named, &B->rebuild, &B->pinnedQueryPaths, &B->liveInputPaths})
        paths->erase(path);
    if (drive->enabled.head)
        --B->boundInputs;
    RigExecBakedInput<bool> none;
    none.constant = true;
    none.overrideIndex = drive->enabled.overrideIndex;
    none.leaf = drive->enabled.leaf;
    drive->enabled = none;
    RigExecBakedMarkLeaf(
        B, uint32_t(B->leafOfOverride[size_t(none.overrideIndex)]));
}

/// Gives the poses \p wanted names their slots: the ones that stay keep
/// theirs, since shapes read them.
void
PlacePoses(Baked *B, Drive *drive,
           const RigExecScenePoseInterpolatorDescriptor *wanted)
{
    std::set<SdfPath> stay;
    if (wanted) {
        stay.insert(wanted->poseWeights.begin(), wanted->poseWeights.end());
        stay.insert(wanted->disabledPoseWeights.begin(),
                    wanted->disabledPoseWeights.end());
    }
    for (int slot = drive->weightBegin; slot < drive->weightEnd; ++slot) {
        SdfPath &path = B->poseWeightPaths[size_t(slot)];
        if (path.IsEmpty() || stay.count(path))
            continue;
        B->poseWeightIndex.erase(path);
        path = SdfPath();
        B->poseWeights[size_t(slot)] = 0.0f;
    }
    drive->poseSlots.clear();
    drive->disabledSlots.clear();
    if (!wanted)
        return;
    int free = drive->weightBegin;
    const auto place = [&](const SdfPath &weight) {
        const auto found = B->poseWeightIndex.find(weight);
        if (found != B->poseWeightIndex.end())
            return found->second;
        while (!B->poseWeightPaths[size_t(free)].IsEmpty())
            ++free;
        B->poseWeightPaths[size_t(free)] = weight;
        B->poseWeightIndex[weight] = free;
        return free;
    };
    for (const SdfPath &weight : wanted->disabledPoseWeights)
        drive->disabledSlots.push_back(place(weight));
    for (const SdfPath &weight : wanted->poseWeights)
        drive->poseSlots.push_back(place(weight));
}

bool
Apply(Baked *program, const Plan &plan, std::string *why)
{
    Baked &B = *program;
    Drive &drive = B.poseInterpolators[plan.object];
    const auto &wanted = plan.splice->descriptor;
    const bool stood = !drive.spare;
    B.ownOpStates[plan.object].reset();
    PlacePoses(&B, &drive, wanted.get());
    RigExecBakedDropReads(&B, plan.lost);
    if (!wanted) {
        UnbindEnabled(&B, &drive);
        B.prims.erase(drive.path);
        B.resolvedRoutedPrims.erase(drive.path);
        static_cast<RigExecPoseInterpolatorRecord &>(drive) =
            RigExecPoseInterpolatorRecord();
        drive.path = SdfPath();
        drive.pathText.clear();
        drive.driverSlot = drive.parentSlot = -1;
        drive.own.reset();
        drive.spare = true;
    } else {
        static_cast<RigExecPoseInterpolatorRecord &>(drive) = wanted->record;
        drive.poseCount = drive.poseSlots.size();
        drive.driverSlot = plan.driver;
        drive.parentSlot = plan.parent;
        drive.spare = false;
        // Its prim may be another by now.
        if (stood) {
            UnbindEnabled(&B, &drive);
            BindEnabled(&B, &drive);
        } else {
            drive.path = plan.splice->path;
            drive.pathText = drive.path.GetString();
            B.prims.insert(drive.path);
            B.resolvedRoutedPrims.insert(drive.path);
            BindEnabled(&B, &drive);
        }
        if (!RigExecBakedOwnInterpolator(B, plan.object, &drive.own, why))
            return false;
        if (!plan.gained.empty() && !RigExecBakedAddReads(&B, plan.gained)) {
            *why = "the driver's frame is no value";
            return false;
        }
    }
    NameStep(&B, plan.step, plan.object);
    RigExecBakedSeedStep(&B, plan.step);
    return true;
}

} // namespace

bool
RigExecBakedIsDrivePath(const Baked &B, const SdfPath &path)
{
    const SdfPath prim = path.GetPrimPath();
    return (path == prim || path.GetNameToken() == kEnabled) &&
           std::any_of(B.poseInterpolators.begin(), B.poseInterpolators.end(),
                       [&prim](const Drive &drive) {
                           return !drive.spare && drive.path == prim;
                       });
}

bool
RigExecBakedSpliceDrives(Baked *program,
                         const std::vector<RigExecBakedDriveSplice> &splices,
                         bool *touched, std::string *why)
{
    Baked &B = *program;
    std::set<size_t> taken;
    std::vector<Plan> plans(splices.size());
    for (size_t i = 0; i < splices.size(); ++i)
        if (const char *refused = Judge(B, splices[i], &taken, &plans[i])) {
            *why = refused;
            return false;
        }
    if (plans.empty())
        return true;
    *touched = true;
    for (const Plan &plan : plans)
        if (!Apply(&B, plan, why))
            return false;
    B.epilogue.keys = RigExecBakedMoveKeys(B, *B.epilogue.keys);
    ++B.spliceSerial;
    ++B.valueEditSerial;
    B.anyEdited = true;
    B.upstreamSetsBuilt = false;
    B.connectedSourcesFilled = false;
    return true;
}

} // namespace rigExec
