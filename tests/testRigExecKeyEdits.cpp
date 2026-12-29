// Keys set and removed on the stage: an evaluator that lives through them
// holds the program and the poses of one compiled after each. On a control
// nothing is connected to, and on an avar a shape's weight is connected to,
// whose number of keys the structure digest writes; with none, one, two and
// three keys and back, a key over a key, a key moved between two, the undo
// and redo of each, at rest and beside an avar that is animated already,
// read linearly and held, a key that blocks the value, the one key at
// another time, keys in a weaker layer under a spec in a stronger, and keys
// over a value clip's. A snapshot frozen before the keys, kept as a frame
// cache keeps one, poses each time as the evaluator does.
//
// On the connected avar a key compiles only where it moves the avar between
// no key, one key and more: beside others it is a value.
#include "rigExecSpliceLiving.h"

#include "rigExec/api/cancellation.h"
#include "rigExec/api/frameCache.h"
#include "rigExec/api/frozenContext.h"

#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/usd/clipsAPI.h"

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

/// An avar that a shape's weight is connected to.
UsdAttribute
Switch(Scene &s)
{
    const UsdAttribute avar =
        s.stage->GetPrimAtPath(kShapeElbow)
            .CreateAttribute(TfToken("avars:switch"), SdfValueTypeNames->Float);
    avar.Set(0.5f);
    RigExecDriveShape(s.stage, s.Shapes()[0].path, avar.GetPath());
    return avar;
}

/// A snapshot of the program frozen once and kept through the edits as a
/// frame cache keeps one: while the program and the rig are the ones it was
/// frozen from it stands, patched where the program says a value moved, and
/// only another program freezes another.
class Frozen {
public:
    explicit Frozen(Living *living) : _living(living)
    {
    }

    /// After a step: a job of the snapshot poses each time as live does.
    void Check(const std::string &name)
    {
        RigExecRigEvaluator &live = _living->Live();
        const RigExecBakedProgram *program = live.GetBakedProgram();
        if (!program) {
            Fail(name, "no program");
            return;
        }
        std::string error;
        bool stands = _snapshot && _program == program &&
                      _builds == live.GetBakedProgramBuildCount() &&
                      _splices == live.GetBakedProgramSpliceCount() &&
                      _rig == live.GetCompiledRigSignature();
        if (stands) {
            const uint64_t avars = RigExecFrozenAvarRegionDigest(*program);
            if (avars == _avars &&
                !RigExecFrozenSnapshotOwesLiveEdits(*_snapshot, *program)) {
                ++kept;
            } else {
                std::shared_ptr<const RigExecFrozenProgram> patched;
                stands = RigExecPatchFrozenAvarConstants(*_snapshot, *program,
                                                         &patched, &error) &&
                         patched;
                if (stands) {
                    _snapshot = std::move(patched);
                    _avars = avars;
                    ++renewed;
                }
            }
        }
        if (!stands) {
            _snapshot.reset();
            if (!RigExecFreezeProgram(live, &_snapshot, &error) || !_snapshot) {
                Fail(name, "freeze refused: " + error);
                return;
            }
            _program = program;
            _builds = live.GetBakedProgramBuildCount();
            _splices = live.GetBakedProgramSpliceCount();
            _rig = live.GetCompiledRigSignature();
            _avars = RigExecFrozenAvarRegionDigest(*program);
            ++frozen;
        }
        for (const UsdTimeCode time : {UsdTimeCode::Default(), UsdTimeCode(5),
                                       UsdTimeCode(8), UsdTimeCode(2)}) {
            RigExecFrameInputs inputs;
            if (!RigExecSampleFrameInputs(live, time, {}, &inputs, &error)) {
                Fail(name, "sampling refused: " + error);
                return;
            }
            RigExecCancellationSource cancellation;
            RigExecFrozenEvalContext context;
            context.compiledRigSignature = live.GetCompiledRigSignature();
            context.generation = cancellation.Serial();
            context.slotCount = program->GetProviderCount();
            context.varyingInputCount = inputs.values.size();
            context.frozen = _snapshot.get();
            const RigExecRigPose job = RigExecEvaluateFrozen(
                context, inputs, RigExecMakeProductionStepRunner(),
                cancellation.Token(context.generation));
            if (!job.valid) {
                Fail(name, "the snapshot's job was declined");
                return;
            }
            const RigExecRigPose ours = live.Evaluate(time);
            const auto differs = [&](const RigExecRigPose &pose) {
                RigExecRigPose compared;
                RigExecComparePoses(ours, pose, &compared);
                return compared.comparisonMismatches ||
                               !compared.diagnostics.empty()
                           ? "; " + TfStringJoin(compared.diagnostics, "; ")
                           : std::string();
            };
            if (!differs(job).empty())
                Fail(name, "the snapshot poses otherwise" + differs(job));
            // A frame warmed before the edit is served again where its key
            // still stands, so there it has to be the frame of now.
            bool exact = false;
            const RigExecFrameCacheKey key{
                RigExecFrameCacheCompiledRigSignature(live),
                RigExecFrozenControlDigest(inputs, &exact)};
            _Warmed &warmed =
                _warmed[time.IsDefault() ? -1.0 : time.GetValue()];
            if (exact && warmed.held && warmed.key == key) {
                ++served;
                if (!differs(warmed.pose).empty())
                    Fail(name,
                         "a warmed frame is stale" + differs(warmed.pose));
            }
            warmed.held = exact;
            warmed.key = key;
            warmed.pose = job;
        }
    }

    /// Steps the snapshot stood through as it was, with new values, and
    /// steps that froze another; and warmed frames an edit left to serve.
    size_t kept = 0, renewed = 0, frozen = 0, served = 0;

private:
    static void Fail(const std::string &name, const std::string &what)
    {
        ++failures;
        std::printf("FAIL %s: %s\n", name.c_str(), what.c_str());
    }

    struct _Warmed {
        bool held = false;
        RigExecFrameCacheKey key;
        RigExecRigPose pose;
    };

    Living *_living;
    std::map<double, _Warmed> _warmed;
    std::shared_ptr<const RigExecFrozenProgram> _snapshot;
    const RigExecBakedProgram *_program = nullptr;
    size_t _builds = 0, _splices = 0;
    uint64_t _rig = 0, _avars = 0;
};

/// Which steps of a sequence built a program.
struct Built {
    std::vector<std::string> steps;
    size_t count = 0;
};

/// Keys from none to four and back on \p avar, each undone and done again
/// at the end. \p knots: as knots of a spline written whole, which is how an
/// application that edits curves keys; else as time samples.
Built
Keys(Scene &s, Living &living, Frozen &frozen, const UsdAttribute &avar,
     const char *what, bool knots)
{
    Built built;
    std::map<double, VtValue> keys;
    // The keys there are, written the one way or the other.
    const auto key = [&](double time, const VtValue *held) {
        if (held)
            keys[time] = *held;
        else
            keys.erase(time);
        if (!knots) {
            if (held)
                avar.Set(*held, UsdTimeCode(time));
            else
                avar.ClearAtTime(UsdTimeCode(time));
            return;
        }
        const SdfLayerHandle layer = s.stage->GetEditTarget().GetLayer();
        if (keys.empty()) {
            // As the undo of a first key does.
            if (const SdfAttributeSpecHandle spec =
                    layer->GetAttributeAtPath(avar.GetPath()))
                spec->ClearField(TfToken("spline"));
            return;
        }
        const TfType type = avar.GetTypeName().GetType();
        TsSpline spline(type);
        for (const auto &[at, value] : keys) {
            TsKnot knot(type);
            knot.SetTime(at);
            if (value.IsHolding<double>())
                knot.SetValue(value.UncheckedGet<double>());
            else
                knot.SetValue(value.UncheckedGet<float>());
            knot.SetNextInterpolation(TsInterpLinear);
            spline.SetKnot(knot);
        }
        UsdAttribute written = avar;
        written.SetSpline(spline);
    };
    std::vector<SdfLayerRefPtr> history{s.Copy()};
    float next = 0.1f;
    const auto value = [&]() -> VtValue {
        next += 0.07f;
        VtValue held;
        avar.Get(&held);
        return held.IsHolding<double>() ? VtValue(double(40.0f * next))
                                        : VtValue(next);
    };
    const auto step = [&](const std::string &name) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        living.Step(std::string(what) + ": " + name);
        frozen.Check(std::string(what) + ": " + name);
        ++built.count;
        if (living.Evaluator().GetBakedProgramBuildCount() != builds)
            built.steps.push_back(name);
    };
    const auto set = [&](double time) {
        const VtValue held = value();
        key(time, &held);
    };
    std::vector<std::pair<const char *, std::function<void()>>> edits = {
        {"a first key", [&] { set(3); }},
        {"the one key at another time",
         [&] {
             SdfChangeBlock block;
             key(3, nullptr);
             set(1);
         }},
        {"the one key set again", [&] { set(1); }},
        {"a second key", [&] { set(5); }},
        {"a third key", [&] { set(9); }},
        {"a key over a key", [&] { set(5); }},
        {"a key moved between two",
         [&] {
             SdfChangeBlock block;
             key(5, nullptr);
             set(7);
         }},
        {"a fourth key, outside the others", [&] { set(12); }},
        {"down to three", [&] { key(12, nullptr); }},
        {"down to two", [&] { key(7, nullptr); }},
        {"down to one", [&] { key(9, nullptr); }},
        {"down to none", [&] { key(1, nullptr); }}};
    // A sample that blocks the value where it stands, among four.
    if (!knots)
        edits.insert(edits.begin() + 8, {"a key that blocks", [&] {
                                             avar.Set(VtValue(SdfValueBlock()),
                                                      UsdTimeCode(7));
                                         }});
    for (const auto &[name, edit] : edits) {
        edit();
        step(name);
        history.push_back(s.Copy());
    }
    for (size_t i = history.size() - 1; i-- > 0;) {
        s.Restore(history[i]);
        step(std::string(edits[i].first) + ", undone");
    }
    for (size_t i = 1; i < history.size(); ++i) {
        s.Restore(history[i]);
        step(std::string(edits[i - 1].first) + ", done again");
    }
    s.Restore(history[0]);
    step("all undone");
    return built;
}

void
Print(const char *what, const Built &built)
{
    std::printf("%s: %zu of %zu steps compiled\n", what, built.steps.size(),
                built.count);
    for (const std::string &step : built.steps)
        std::printf("  compiled: %s\n", step.c_str());
}

/// The steps of \p built that may compile on an avar something is connected
/// to: the ones that move it between no key, one key and more.
void
CheckConnected(const Built &built, size_t allowed)
{
    for (const std::string &step : built.steps) {
        bool moves = false;
        for (const char *name :
             {"a first key", "a second key", "down to one", "down to none"})
            moves = moves || TfStringStartsWith(step, name);
        if (!moves) {
            ++failures;
            std::printf("FAIL a key beside others compiled: %s\n",
                        step.c_str());
        }
    }
    CHECK(built.steps.size() <= allowed);
}

/// \p animated: another avar holds keys before the first compile. \p held:
/// the stage holds a sample's value up to the next.
void
TestKeys(bool animated, bool held)
{
    Scene s(Large());
    const UsdAttribute avar = Switch(s);
    if (held)
        s.stage->SetInterpolationType(UsdInterpolationTypeHeld);
    if (animated) {
        s.Bend().Set(10.0, UsdTimeCode(1));
        s.Bend().Set(50.0, UsdTimeCode(8));
    }
    Living living(&s);
    Frozen frozen(&living);
    const UsdAttribute free =
        s.stage->GetAttributeAtPath(kWrist.AppendProperty(TfToken("avars:rz")));
    CHECK(free);
    for (const bool knots : {true, false}) {
        const std::string at =
            std::string(knots ? ", knots" : ", samples") +
            (animated ? ", beside an animated one" : ", at rest") +
            (held ? ", held" : "");
        // Nothing is connected to it: a key is a value, taken in place, and
        // the program stays the one it was.
        living.samePrograms = false;
        const Built built = Keys(s, living, frozen, free,
                                 ("a free control" + at).c_str(), knots);
        Print(("a free control" + at).c_str(), built);
        CHECK(built.steps.empty());
        living.samePrograms = true;
        const Built connected = Keys(s, living, frozen, avar,
                                     ("a connected avar" + at).c_str(), knots);
        Print(("a connected avar" + at).c_str(), connected);
        // Knots are no samples, and none of them is structure; a sample is
        // where it is the first, the second, or leaves one or none, with
        // the undo and the redo of each.
        CheckConnected(connected, knots ? 0 : 12);
    }
    std::printf("the snapshot: kept %zu, patched %zu, frozen %zu; warmed "
                "frames served %zu\n",
                frozen.kept, frozen.renewed, frozen.frozen, frozen.served);
    // It stood through steps, or there was nothing frozen across the keys.
    CHECK(frozen.kept + frozen.renewed > frozen.frozen);
}

/// Keys in a weaker layer under a spec in a stronger one, then keys in the
/// stronger: as many as before, read from another layer.
void
TestLayers()
{
    Scene s(Large());
    const UsdAttribute avar = Switch(s);
    for (const double time : {1.0, 5.0, 9.0})
        avar.Set(float(0.1 * time), UsdTimeCode(time));
    Living living(&s);
    Frozen frozen(&living);
    s.stage->SetEditTarget(s.stage->GetSessionLayer());
    avar.SetDocumentation("a spec without a value");
    living.Step("a spec in the stronger layer");
    avar.Set(0.9f, UsdTimeCode(2));
    avar.Set(0.2f, UsdTimeCode(6));
    living.Step("two keys in the stronger layer, over three in the weaker");
    avar.Set(0.4f, UsdTimeCode(8));
    living.Step("a third there");
    avar.Clear();
    living.Step("the stronger layer's keys cleared");
    // As many as the weaker layer has, so nothing of the count tells that
    // they are read from another layer now, and back.
    const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
    {
        SdfChangeBlock block;
        avar.Set(0.7f, UsdTimeCode(3));
        avar.Set(0.1f, UsdTimeCode(5));
        avar.Set(0.5f, UsdTimeCode(8));
    }
    living.Step("three keys at once in the stronger layer");
    frozen.Check("three keys at once in the stronger layer");
    avar.Set(0.3f, UsdTimeCode(5));
    living.Step("a key over a key there");
    frozen.Check("a key over a key there");
    {
        SdfChangeBlock block;
        for (const double time : {3.0, 5.0, 8.0})
            avar.ClearAtTime(UsdTimeCode(time));
    }
    living.Step("all three cleared at once");
    frozen.Check("all three cleared at once");
    std::printf("layers: %zu of 3 steps compiled\n",
                living.Evaluator().GetBakedProgramBuildCount() - builds);
}

/// An avar whose keys are a value clip's, then keys over them in the stage's
/// own layer: as many are read, from another place.
void
TestClips()
{
    Scene s(Large());
    const UsdAttribute avar = Switch(s);
    const SdfLayerRefPtr clip = SdfLayer::CreateAnonymous("clip.usda");
    {
        const UsdStageRefPtr clips = UsdStage::Open(clip);
        const UsdAttribute keyed =
            clips->OverridePrim(avar.GetPrimPath())
                .CreateAttribute(avar.GetName(), SdfValueTypeNames->Float);
        for (const double time : {1.0, 5.0, 9.0})
            keyed.Set(float(0.08 * time), UsdTimeCode(time));
    }
    // The stage's own value would stand over the clip's.
    avar.Clear();
    UsdClipsAPI api(avar.GetPrim());
    api.SetClipAssetPaths({SdfAssetPath(clip->GetIdentifier())});
    api.SetClipPrimPath(avar.GetPrimPath().GetString());
    api.SetClipActive({GfVec2d(0, 0)});
    api.SetClipTimes({GfVec2d(0, 0), GfVec2d(20, 20)});
    api.SetClipManifestAssetPath(SdfAssetPath(clip->GetIdentifier()));
    CHECK(avar.GetNumTimeSamples() >= 3);
    CHECK(avar.GetResolveInfo(UsdTimeCode(5)).GetSource() ==
          UsdResolveInfoSourceValueClips);
    Living living(&s);
    Frozen frozen(&living);
    frozen.Check("keys of a value clip");
    const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
    {
        SdfChangeBlock block;
        avar.Set(0.7f, UsdTimeCode(3));
        avar.Set(0.1f, UsdTimeCode(5));
    }
    living.Step("two keys at once over the clip's");
    frozen.Check("two keys at once over the clip's");
    CHECK(avar.GetResolveInfo(UsdTimeCode(5)).GetSource() ==
          UsdResolveInfoSourceTimeSamples);
    avar.Set(0.9f, UsdTimeCode(8));
    living.Step("a third over the clip's");
    frozen.Check("a third over the clip's");
    {
        SdfChangeBlock block;
        for (const double time : {3.0, 5.0, 8.0})
            avar.ClearAtTime(UsdTimeCode(time));
    }
    living.Step("the clip's keys again");
    frozen.Check("the clip's keys again");
    std::printf("clips: %zu of 3 steps compiled\n",
                living.Evaluator().GetBakedProgramBuildCount() - builds);
}

} // namespace

int
main(int, char **)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    const std::vector<std::function<void()>> tests = {
        [] { TestKeys(false, false); }, [] { TestKeys(true, false); },
        [] { TestKeys(true, true); }, TestLayers, TestClips};
    for (const auto &test : tests) {
        try {
            test();
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Living::last.c_str(),
                        error.what());
        }
    }
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("OK\n");
    return 0;
}
