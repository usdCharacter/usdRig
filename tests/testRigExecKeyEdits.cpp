// Keys set and removed on the stage: an evaluator that lives through them
// holds the program and the poses of one compiled after each. On a control
// nothing is connected to, and on an avar a shape's weight is connected to,
// whose number of keys the structure digest writes; with none, one, two and
// three keys and back, a key over a key, a key moved between two, the undo
// and redo of each, at rest and beside an avar that is animated already,
// and with keys in a weaker layer under a spec in a stronger.
#include "rigExecSpliceLiving.h"

#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"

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

/// Which steps of a sequence built a program.
struct Built {
    std::vector<std::string> steps;
    size_t count = 0;
};

/// Keys from none to four and back on \p avar, each undone and done again
/// at the end. \p knots: as knots of a spline written whole, which is how an
/// application that edits curves keys; else as time samples.
Built
Keys(Scene &s, Living &living, const UsdAttribute &avar, const char *what,
     bool knots)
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
        ++built.count;
        if (living.Evaluator().GetBakedProgramBuildCount() != builds)
            built.steps.push_back(name);
    };
    const auto set = [&](double time) {
        const VtValue held = value();
        key(time, &held);
    };
    const std::vector<std::pair<const char *, std::function<void()>>> edits = {
        {"a first key", [&] { set(1); }},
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

/// \p animated: another avar holds keys before the first compile.
void
TestKeys(bool animated)
{
    Scene s(Large());
    const UsdAttribute avar = Switch(s);
    if (animated) {
        s.Bend().Set(10.0, UsdTimeCode(1));
        s.Bend().Set(50.0, UsdTimeCode(8));
    }
    Living living(&s);
    const UsdAttribute free =
        s.stage->GetAttributeAtPath(kWrist.AppendProperty(TfToken("avars:rz")));
    CHECK(free);
    for (const bool knots : {true, false}) {
        const std::string at =
            std::string(knots ? ", knots" : ", samples") +
            (animated ? ", beside an animated one" : ", at rest");
        // Nothing is connected to it: a key is a value, taken in place, and
        // the program stays the one it was.
        living.samePrograms = false;
        const Built built =
            Keys(s, living, free, ("a free control" + at).c_str(), knots);
        Print(("a free control" + at).c_str(), built);
        CHECK(built.steps.empty());
        living.samePrograms = true;
        Print(("a connected avar" + at).c_str(),
              Keys(s, living, avar, ("a connected avar" + at).c_str(), knots));
    }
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
}

} // namespace

int
main(int, char **)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    const std::vector<std::function<void()>> tests = {
        [] { TestKeys(false); }, [] { TestKeys(true); }, TestLayers};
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
