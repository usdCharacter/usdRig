// An opinion that comes in a stronger layer where there was none, and goes
// again: whatever the evaluator keeps of an attribute's resolution (a
// UsdAttributeQuery holds the spec it resolved) has to follow both. Each
// attribute a character authors is given a stronger value, another, none,
// and the first once more, with its spec staying (USD then says that a value
// changed and no more) and with it going; time samples in place of the value;
// a block; and its layer is muted and unmuted.
// After each the evaluator that lived through it poses as one made then, with
// a joint turned too; a snapshot frozen from it, and one frozen before the
// edits and kept while it stands, pose the same; and with the opinion gone the
// pose is the one from before.
#include "rigExecShapeStage.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/cancellation.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/gf/vec2f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/errorMark.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usd/primRange.h"

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

int failures = 0;

void
Fail(const std::string &where, const std::string &what)
{
    ++failures;
    std::printf("FAIL %s: %s\n", where.c_str(), what.c_str());
}

/// \p by up, or down from the upper half: a weight stays one.
template <class T>
T
Moved(const T &held, const T &by)
{
    if constexpr (std::is_arithmetic_v<T>)
        return held > T(0.5) ? held - by : held + by;
    else
        return held + by;
}

template <class T>
bool
Nudge(VtValue *value, const T &by)
{
    if (value->IsHolding<T>()) {
        *value = VtValue(Moved(value->UncheckedGet<T>(), by));
        return true;
    }
    if (value->IsHolding<VtArray<T>>()) {
        // One element, as a point pulled is.
        VtArray<T> array = value->UncheckedGet<VtArray<T>>();
        if (!array.empty())
            array[array.size() / 2] = Moved(array[array.size() / 2], by);
        *value = VtValue(array);
        return true;
    }
    return false;
}

/// Another value of the same type and size where the type has one that a rig
/// takes; else the value itself, which is an opinion all the same.
VtValue
Other(VtValue value, float by)
{
    Nudge(&value, by) || Nudge(&value, double(by)) ||
        Nudge(&value, GfVec2f(by)) || Nudge(&value, GfVec3f(by)) ||
        Nudge(&value, GfVec3d(by));
    return value;
}

/// From \p a at 1 to \p b at 9, both floats or doubles.
TsSpline
Curve(const VtValue &a, const VtValue &b)
{
    TsSpline curve(a.GetType());
    for (const auto &[time, value] : {std::pair(1.0, a), std::pair(9.0, b)}) {
        TsKnot knot(a.GetType());
        knot.SetTime(time);
        knot.SetValue(value);
        knot.SetNextInterpolation(TsInterpLinear);
        curve.SetKnot(knot);
    }
    return curve;
}

const std::vector<UsdTimeCode> kTimes = {UsdTimeCode::Default(),
                                         UsdTimeCode(5)};

/// The poses at each time, then one more with the first joint turned.
std::vector<RigExecRigPose>
Poses(RigExecRigEvaluator &evaluator, const SdfPath &joint)
{
    std::vector<RigExecRigPose> poses;
    for (const UsdTimeCode time : kTimes)
        poses.push_back(evaluator.Evaluate(time));
    if (!joint.IsEmpty()) {
        RigExecValueOverride turn;
        turn.prim = joint;
        turn.attribute = TfToken("avars:rz");
        turn.value = VtValue(33.0);
        evaluator.SetInteractiveOverrides({turn});
        poses.push_back(evaluator.Evaluate(kTimes[0]));
        evaluator.SetInteractiveOverrides({});
    }
    return poses;
}

using Snapshot = std::shared_ptr<const RigExecFrozenProgram>;

Snapshot
Freeze(RigExecRigEvaluator &evaluator)
{
    Snapshot snapshot;
    std::string error;
    if (!evaluator.GetBakedProgram() ||
        !RigExecFreezeProgram(evaluator, &snapshot, &error))
        return nullptr;
    return snapshot;
}

/// A snapshot kept through the edits as a frame cache keeps one: while the
/// program and the rig are the ones it was frozen from, patched where the
/// program says that a value moved.
class Kept {
public:
    Snapshot Now(RigExecRigEvaluator &live)
    {
        const RigExecBakedProgram *program = live.GetBakedProgram();
        if (!program)
            return nullptr;
        const uint64_t avars = RigExecFrozenAvarRegionDigest(*program);
        bool stands = _snapshot && _program == program &&
                      _builds == live.GetBakedProgramBuildCount() &&
                      _splices == live.GetBakedProgramSpliceCount() &&
                      _rig == live.GetCompiledRigSignature();
        if (stands && (avars != _avars || RigExecFrozenSnapshotOwesLiveEdits(
                                              *_snapshot, *program))) {
            Snapshot patched;
            std::string error;
            stands = RigExecPatchFrozenAvarConstants(*_snapshot, *program,
                                                     &patched, &error) &&
                     patched;
            if (stands)
                _snapshot = patched;
        }
        if (!stands)
            _snapshot = Freeze(live);
        _program = program;
        _builds = live.GetBakedProgramBuildCount();
        _splices = live.GetBakedProgramSpliceCount();
        _rig = live.GetCompiledRigSignature();
        _avars = avars;
        return _snapshot;
    }

private:
    Snapshot _snapshot;
    const RigExecBakedProgram *_program = nullptr;
    size_t _builds = 0, _splices = 0;
    uint64_t _rig = 0, _avars = 0;
};

/// The poses \p snapshot makes of what the stage holds now, empty where the
/// rig has no snapshot.
std::vector<RigExecRigPose>
FrozenPoses(RigExecRigEvaluator &evaluator, const Snapshot &snapshot)
{
    std::vector<RigExecRigPose> poses;
    std::string error;
    if (!snapshot)
        return {};
    for (const UsdTimeCode time : kTimes) {
        RigExecFrameInputs inputs;
        if (!RigExecSampleFrameInputs(evaluator, time, {}, &inputs, &error))
            return {};
        RigExecCancellationSource cancellation;
        RigExecFrozenEvalContext context;
        context.compiledRigSignature = evaluator.GetCompiledRigSignature();
        context.generation = cancellation.Serial();
        context.slotCount = evaluator.GetBakedProgram()->GetProviderCount();
        context.varyingInputCount = inputs.values.size();
        if (evaluator.GetPublishWeightFields())
            context.flags |= kRigExecFrozenPublishWeightFields;
        if (evaluator.GetSolverGuidesEnabled())
            context.flags |= kRigExecFrozenSolverGuidesEnabled;
        context.frozen = snapshot.get();
        poses.push_back(RigExecEvaluateFrozen(
            context, inputs, RigExecMakeProductionStepRunner(),
            cancellation.Token(context.generation)));
    }
    return poses;
}

/// \p pose with no report of the generation's own work, which differs, and
/// no negative zero: summed by groups or at once a point may have either.
RigExecRigPose
Comparable(RigExecRigPose pose)
{
    pose.diagnostics.clear();
    for (auto &[path, value] : pose.movedProperties)
        if (value.IsHolding<VtVec3fArray>()) {
            VtVec3fArray array = value.UncheckedGet<VtVec3fArray>();
            for (GfVec3f &v : array)
                v += GfVec3f(0.0f);
            value = VtValue(array);
        }
    return pose;
}

void
Compare(const std::string &where, const char *what,
        const std::vector<RigExecRigPose> &wanted,
        const std::vector<RigExecRigPose> &got)
{
    for (size_t i = 0; i < got.size(); ++i) {
        const std::string at =
            std::string(what) + (i < kTimes.size()
                                     ? " at " + TfStringify(kTimes[i])
                                     : std::string(", a joint turned"));
        if (wanted[i].valid != got[i].valid) {
            Fail(where, at +
                            (got[i].valid ? ": a pose where there is none: "
                                          : ": no pose: ") +
                            TfStringJoin(got[i].valid ? wanted[i].diagnostics
                                                      : got[i].diagnostics,
                                         "; "));
            continue;
        }
        if (!wanted[i].valid)
            continue;
        RigExecRigPose compared;
        RigExecComparePoses(Comparable(wanted[i]), Comparable(got[i]),
                            &compared);
        if (compared.comparisonMismatches || !compared.diagnostics.empty())
            Fail(where, at + ": " +
                            (compared.diagnostics.empty()
                                 ? "poses otherwise"
                                 : compared.diagnostics.front()));
        // Every difference, not the first alone.
        if (std::getenv("RIGEXEC_TEST_TRACE"))
            for (const std::string &line : compared.diagnostics)
                std::printf("    %s\n", line.c_str());
    }
}

/// The topmost joint, or control where there is none, that nothing drives.
SdfPath
FirstJoint(const UsdStageRefPtr &stage, const SdfPath &rig)
{
    const TfToken turn("avars:rz");
    for (const TfToken &type :
         {TfToken("RigExecJoint"), TfToken("RigExecControl")})
        for (const UsdPrim &prim : UsdPrimRange(stage->GetPrimAtPath(rig)))
            if (prim.GetTypeName() == type &&
                !prim.GetAttribute(turn).HasAuthoredConnections())
                return prim.GetPath();
    return SdfPath();
}

struct Counts {
    size_t attributes = 0, steps = 0, built = 0;
};

/// What the rig is compiled over: nothing in the stronger layer; a spec
/// there that holds nothing, as a pull undone and saved leaves; and nothing,
/// over time samples in the weaker layer, which the program reads each frame;
/// and nothing, over nothing: the weaker layer's own opinion is taken out
/// first, so that the first value is the only one and its undo leaves none.
enum class From { Nothing, EmptySpec, Samples, Bare };

/// The opinion of the stronger layer \p strong on \p path, coming and going.
void
Cycle(const UsdStageRefPtr &stage, const SdfPath &rig,
      const SdfLayerRefPtr &strong, const SdfPath &path, From from,
      Counts *counts)
{
    const UsdAttribute attribute = stage->GetAttributeAtPath(path);
    VtValue held;
    attribute.Get(&held, UsdTimeCode::EarliestTime());
    if (held.IsEmpty())
        held = attribute.GetTypeName().GetDefaultValue();
    if (held.IsEmpty())
        return;
    // A dense weight takes no default but 0, so there the opinion says the
    // same again.
    const auto other = [&](float by) {
        return path.GetNameToken() == "rigExec:defaultWeight" ? held
                                                              : Other(held, by);
    };
    // What is uniform has no value over time; a solver so animated is
    // another rig, or none.
    const bool varies = attribute.GetVariability() == SdfVariabilityVarying;
    const bool curved =
        varies && (held.IsHolding<double>() || held.IsHolding<float>());
    // The weaker opinion, kept beside the stage until the cycle is over.
    const SdfLayerRefPtr root = stage->GetRootLayer();
    const SdfLayerRefPtr aside = SdfLayer::CreateAnonymous("aside.usda");
    if (from == From::Bare) {
        SdfCreatePrimInLayer(aside, path.GetPrimPath());
        SdfCopySpec(root, path, aside, path);
        root->GetPrimAtPath(path.GetPrimPath())
            ->RemoveProperty(root->GetPropertyAtPath(path));
    }
    if (from == From::EmptySpec) {
        attribute.Set(held, UsdTimeCode::Default());
        attribute.ClearDefault();
    } else if (from == From::Samples) {
        if (!varies || other(0.125f) == held)
            return;
        stage->SetEditTarget(stage->GetRootLayer());
        attribute.Set(held, UsdTimeCode(1));
        attribute.Set(other(0.125f), UsdTimeCode(9));
        stage->SetEditTarget(strong);
    }
    ++counts->attributes;
    RigExecRigEvaluator living(stage, rig);
    living.SetEditRoom(true);
    living.Compile(nullptr);
    const SdfPath joint = FirstJoint(stage, rig);
    const std::vector<RigExecRigPose> before = Poses(living, joint);
    Kept kept;
    FrozenPoses(living, kept.Now(living));
    const auto gone = [&] {
        const SdfPrimSpecHandle prim =
            strong->GetPrimAtPath(path.GetPrimPath());
        if (const SdfPropertySpecHandle spec = strong->GetPropertyAtPath(path))
            prim->RemoveProperty(spec);
    };
    const auto set = [&](float by) {
        attribute.Set(other(by), UsdTimeCode::Default());
    };
    const std::string layer = strong->GetIdentifier();
    using Steps =
        std::vector<std::tuple<const char *, bool, std::function<void()>>>;
    Steps steps;
    if (from == From::Nothing || from == From::Bare)
        steps = {
            {"a stronger value", false, [&] { set(0.25f); }},
            {"another", false, [&] { set(0.125f); }},
            {"the value gone, not its spec", true,
             [&] { attribute.ClearDefault(); }},
            {"a value in the spec that is there", false, [&] { set(0.25f); }},
            {"time samples beside it", false,
             [&] {
                 if (!varies)
                     return;
                 attribute.Set(other(0.5f), UsdTimeCode(1));
                 attribute.Set(other(0.125f), UsdTimeCode(9));
             }},
            {"the value gone from beside them", false,
             [&] { attribute.ClearDefault(); }},
            {"the time samples gone, not the spec", true,
             [&] { attribute.Clear(); }},
            {"the empty spec gone", true, gone},
            {"the value once more", false, [&] { set(0.25f); }},
            {"its layer muted", true, [&] { stage->MuteLayer(layer); }},
            {"its layer unmuted", false, [&] { stage->UnmuteLayer(layer); }},
            {"gone once more", true, gone},
            {"blocked", false, [&] { attribute.Block(); }},
            {"the block gone", true, gone}};
    else
        steps = {
            {"a first value", false, [&] { set(0.25f); }},
            {"the value gone, not its spec", true,
             [&] { attribute.ClearDefault(); }},
            {"done again", false, [&] { set(0.25f); }},
            {"undone again", true, [&] { attribute.ClearDefault(); }},
            {"the empty layer muted", true, [&] { stage->MuteLayer(layer); }},
            {"and unmuted", true, [&] { stage->UnmuteLayer(layer); }},
            {"done after that", false, [&] { set(0.25f); }},
            {"undone after that", true, [&] { attribute.ClearDefault(); }},
            // A curve is read another way than through a query, and has to
            // give way to a value again.
            {"a value before a curve", false, [&] { set(0.25f); }},
            {"a curve over it", false,
             [&] {
                 if (curved)
                     attribute.SetSpline(Curve(other(0.125f), other(0.5f)));
             }},
            {"the curve gone from over it", false,
             [&] {
                 if (const SdfAttributeSpecHandle spec =
                         strong->GetAttributeAtPath(path))
                     spec->ClearField(TfToken("spline"));
             }},
            {"a new value there", false, [&] { set(0.125f); }},
            {"the prims' specs gone", true, [&] {
                 strong->GetPseudoRoot()->RemoveNameChild(
                     strong->GetPrimAtPath(path.GetPrefixes().front()));
             }}};
    // What an undo of a first edit does, before anything else is tried.
    if (from == From::Bare)
        steps.insert(
            steps.begin(),
            {{"a first value", false, [&] { set(0.25f); }},
             {"the first value's spec gone", true, gone},
             // A block ends the schema's own value too, so the pose need
             // not be the one before.
             {"blocked first", false, [&] { attribute.Block(); }},
             {"the first block gone", true, gone}});
    const std::string over = from == From::EmptySpec ? " (an empty spec)"
                             : from == From::Samples ? " (over time samples)"
                             : from == From::Bare    ? " (over nothing)"
                                                     : "";
    for (const auto &[name, asBefore, edit] : steps) {
        const std::string where = path.GetString() + over + ", " + name;
        const size_t builds = living.GetBakedProgramBuildCount();
        TfErrorMark mark;
        edit();
        const RigExecNoticeDisposition said = living.GetLastNoticeDisposition();
        const std::vector<RigExecRigPose> ours = Poses(living, joint);
        const std::vector<RigExecRigPose> old =
            FrozenPoses(living, kept.Now(living));
        const std::vector<RigExecRigPose> frozen =
            FrozenPoses(living, Freeze(living));
        // USD's own words, as "Resolve info source default has no default".
        std::set<std::string> coding;
        for (const TfError &error : mark)
            if (error.GetErrorCode() == TF_DIAGNOSTIC_CODING_ERROR_TYPE &&
                coding.insert(error.GetCommentary()).second)
                Fail(where, "coding error: " + error.GetCommentary());
        mark.Clear();
        const bool built = living.GetBakedProgramBuildCount() != builds;
        ++counts->steps;
        counts->built += built;
        if (std::getenv("RIGEXEC_TEST_TRACE"))
            std::printf("%s: disposition %d%s\n", where.c_str(), int(said),
                        built ? ", built" : "");
        RigExecRigEvaluator made(stage, rig);
        made.Compile(nullptr);
        const std::vector<RigExecRigPose> wanted = Poses(made, joint);
        Compare(where, "the living evaluator", wanted, ours);
        Compare(where, "its snapshot", wanted, frozen);
        Compare(where, "a snapshot kept", wanted, old);
        if (asBefore)
            Compare(where, "against the pose before", before, ours);
    }
    // For the next: nothing of this one is left.
    strong->Clear();
    if (from == From::Bare)
        SdfCopySpec(aside, path, root, path);
    if (from == From::Samples)
        stage->GetRootLayer()->GetAttributeAtPath(path)->ClearField(
            SdfFieldKeys->TimeSamples);
}

/// Every attribute \p stage authors, or \p only one, or of a schema too.
void
Sweep(const UsdStageRefPtr &stage, const SdfPath &rig, const std::string &name,
      const std::string &only, bool fallbacks)
{
    // A layer of its own above the root's, so that it can be muted.
    const SdfLayerRefPtr strong = SdfLayer::CreateAnonymous("strong.usda");
    stage->GetSessionLayer()->InsertSubLayerPath(strong->GetIdentifier());
    stage->SetEditTarget(strong);
    std::vector<SdfPath> paths;
    for (const UsdPrim &prim : stage->Traverse())
        for (const UsdAttribute &attribute :
             fallbacks ? prim.GetAttributes() : prim.GetAuthoredAttributes())
            if ((fallbacks || attribute.HasAuthoredValue()) &&
                (only.empty() || attribute.GetPath().GetString().find(only) !=
                                     std::string::npos))
                paths.push_back(attribute.GetPath());
    Counts counts;
    for (const SdfPath &path : paths) {
        Cycle(stage, rig, strong, path, From::Nothing, &counts);
        Cycle(stage, rig, strong, path, From::EmptySpec, &counts);
        // What the file animates itself, or another layer than the root's
        // authors, is not to be written over.
        const SdfAttributeSpecHandle weak =
            stage->GetRootLayer()->GetAttributeAtPath(path);
        if (weak && !weak->HasField(SdfFieldKeys->TimeSamples)) {
            Cycle(stage, rig, strong, path, From::Samples, &counts);
            Cycle(stage, rig, strong, path, From::Bare, &counts);
        }
    }
    if (counts.attributes == 0)
        Fail(name, "nothing to edit");
    std::printf("%s: %zu cycles, %zu steps, %zu built a program\n",
                name.c_str(), counts.attributes, counts.steps, counts.built);
}

/// A character whose mesh authors what is derived from its points too.
void
SweepCharacter(const std::string &only, bool fallbacks)
{
    ShapeStageOptions options;
    options.mush = true;
    const UsdStageRefPtr stage = ShapeStage(options);
    const UsdPrim mesh = stage->GetPrimAtPath(kShapeMesh);
    VtVec3fArray points;
    mesh.GetAttribute(TfToken("points")).Get(&points);
    mesh.GetAttribute(TfToken("normals"))
        .Set(VtVec3fArray(points.size(), GfVec3f(0, 1, 0)));
    mesh.GetAttribute(TfToken("extent"))
        .Set(VtVec3fArray{GfVec3f(-4, 0, -1), GfVec3f(4, 0.25f, 1)});
    PoseShapeStage(stage, 30, 10);
    Sweep(stage, kShapeRig, "the character", only, fallbacks);
}

void
SweepFile(const std::string &file, const std::string &only, bool fallbacks)
{
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        Fail(file, "does not open");
        return;
    }
    for (const UsdPrim &prim : stage->Traverse())
        if (prim.GetTypeName() == "RigExecRoot") {
            Sweep(stage, prim.GetPath(), TfGetBaseName(file), only, fallbacks);
            return;
        }
    Fail(file, "no rig");
}

} // namespace

/// With no argument the character made here; else files, each swept.
/// RIGEXEC_TEST_ONLY keeps to the attributes whose path has it, and
/// RIGEXEC_TEST_FALLBACKS takes those of the schemas nothing authors too.
/// RIGEXEC_TEST_TRACE prints how each step was taken and every difference.
int
main(int argc, char **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    const char *only = std::getenv("RIGEXEC_TEST_ONLY");
    const bool fallbacks = std::getenv("RIGEXEC_TEST_FALLBACKS") != nullptr;
    try {
        if (argc < 2)
            SweepCharacter(only ? only : "", fallbacks);
        for (int i = 1; i < argc; ++i)
            SweepFile(argv[i], only ? only : "", fallbacks);
    } catch (const std::exception &error) {
        Fail("the sweep", error.what());
    }
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("OK\n");
    return 0;
}
