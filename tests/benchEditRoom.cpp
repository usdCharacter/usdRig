// benchEditRoom -- what the room a program keeps for edits costs when
// nothing is edited (RigExecRigEvaluator::SetEditRoom): the compile, the
// memory, and a frame of each kind: an avar dragged, a time scrubbed, a
// shape's weight set.
// Prints numbers and asserts nothing, so it is not registered with ctest.
//   benchEditRoom --stage FILE --rig PATH --mesh PATH --avar PROPERTY
//                 --room 0|1 [--rounds N] [--threads N] [--writes 1|knots]
// --writes sets the avar on the stage instead, each way an application may:
// a value or a key, a first or a later one, in the session, the root or an
// animation layer, and as knots of a spline (knots: only those), and says
// which of them compiled the rig, and why.
// One mode a process, so the memory is that mode's alone: run the two in
// turn and hold the lines against each other. A stage whose avar is
// animated compiles at each drag: time the drag on one that is not, and the
// scrub on one that is.
#include "rigExecAuthoring/shapeAuthoring.h"

#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/arch/systemInfo.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/primRange.h"
#include "rigExec/internal/evaluatorTesting.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>

#include <psapi.h>
#endif

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

double
Milliseconds(const std::function<void()> &fn)
{
    const auto start = std::chrono::steady_clock::now();
    fn();
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - start)
        .count();
}

double
Median(std::vector<double> values)
{
    std::sort(values.begin(), values.end());
    return values.empty() ? 0.0 : values[values.size() / 2];
}

/// The megabytes the process alone holds, or 0 where that is not known.
double
PrivateMegabytes()
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS_EX counters;
    if (GetProcessMemoryInfo(
            GetCurrentProcess(),
            reinterpret_cast<PROCESS_MEMORY_COUNTERS *>(&counters),
            sizeof(counters))) {
        return double(counters.PrivateUsage) / (1024.0 * 1024.0);
    }
#endif
    return 0.0;
}

const char *
Name(RigExecNoticeDisposition disposition)
{
    switch (disposition) {
    case RigExecNoticeDisposition::None:
        return "None";
    case RigExecNoticeDisposition::Patched:
        return "Patched";
    case RigExecNoticeDisposition::StampBumped:
        return "StampBumped";
    case RigExecNoticeDisposition::Edited:
        return "Edited";
    case RigExecNoticeDisposition::Stale:
        return "Stale";
    }
    return "?";
}

/// Writes \p avar on the stage each way an application may, and says which
/// of them compiled the rig.
int
Writes(const UsdStageRefPtr &stage, const SdfPath &rig, const SdfPath &avar,
       bool room, int where)
{
    RigExecRigEvaluator evaluator(stage, rig);
    evaluator.SetEditRoom(room);
    const UsdTimeCode rest = UsdTimeCode::Default();
    if (!evaluator.Compile() || !evaluator.Evaluate(rest).valid) {
        return 1;
    }
    const UsdAttribute attribute = stage->GetAttributeAtPath(avar);
    VtValue start;
    attribute.Get(&start);
    double next = 1.0;
    const auto value = [&] {
        next += 1.0;
        return start.IsHolding<float>() ? VtValue(float(next)) : VtValue(next);
    };
    const auto step = [&](const char *name, const std::function<void()> &edit) {
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        edit();
        const RigExecNoticeDisposition said =
            evaluator.GetLastNoticeDisposition();
        double ms = Milliseconds([&] { evaluator.Evaluate(rest); });
        const bool built = evaluator.GetBakedProgramBuildCount() != builds;
        std::printf("%-46s %-9s %-12s %8.1f ms  %s\n", name,
                    built ? "COMPILED" : "patched", Name(said), ms,
                    built ? evaluator.GetSpliceRefusal().c_str() : "");
    };
    const SdfLayerHandle session = stage->GetSessionLayer();
    const SdfLayerHandle root = stage->GetRootLayer();
    const auto in = [&](const SdfLayerHandle &layer, const char *where) {
        stage->SetEditTarget(layer);
        const std::string at = std::string(" (") + where + ")";
        step(("a value, the layer's first for it" + at).c_str(),
             [&] { attribute.Set(value()); });
        step(("a value over that one" + at).c_str(),
             [&] { attribute.Set(value()); });
        step(("two values in one change block" + at).c_str(), [&] {
            SdfChangeBlock block;
            attribute.Set(value());
            attribute.Set(value());
        });
        step(("a first key, on a constant" + at).c_str(),
             [&] { attribute.Set(value(), UsdTimeCode(1.0)); });
        step(("a later key" + at).c_str(),
             [&] { attribute.Set(value(), UsdTimeCode(5.0)); });
        step(("a key over one" + at).c_str(),
             [&] { attribute.Set(value(), UsdTimeCode(5.0)); });
        step(("a third key" + at).c_str(),
             [&] { attribute.Set(value(), UsdTimeCode(9.0)); });
        step(("the third removed" + at).c_str(),
             [&] { attribute.ClearAtTime(UsdTimeCode(9.0)); });
        step(("one key of two removed" + at).c_str(),
             [&] { attribute.ClearAtTime(UsdTimeCode(5.0)); });
        step(("the last key removed" + at).c_str(),
             [&] { attribute.ClearAtTime(UsdTimeCode(1.0)); });
        step(("the value reset: its opinion cleared" + at).c_str(),
             [&] { attribute.ClearDefault(); });
        step(("a value again" + at).c_str(), [&] { attribute.Set(value()); });
    };
    // Keys as knots of a spline, which is how an application that edits
    // curves writes them: the whole spline again with one knot more or less.
    const auto knots = [&](const std::vector<double> &times) {
        UsdAttribute mutableAttribute = attribute;
        const TfType type = attribute.GetTypeName().GetType();
        TsSpline spline(type);
        for (const double time : times) {
            TsKnot knot(type);
            knot.SetTime(time);
            next += 1.0;
            if (start.IsHolding<float>()) {
                knot.SetValue(float(next));
            } else {
                knot.SetValue(next);
            }
            knot.SetNextInterpolation(TsInterpLinear);
            spline.SetKnot(knot);
        }
        mutableAttribute.SetSpline(spline);
    };
    if (where == 3) {
        stage->SetEditTarget(session);
        step("spline: a first knot, on a constant", [&] { knots({1.0}); });
        step("spline: a second knot", [&] { knots({1.0, 5.0}); });
        step("spline: a third knot", [&] { knots({1.0, 5.0, 9.0}); });
        step("spline: a knot over a knot", [&] { knots({1.0, 5.0, 9.0}); });
        step("spline: a knot moved between two",
             [&] { knots({1.0, 7.0, 9.0}); });
        step("spline: down to two knots", [&] { knots({1.0, 9.0}); });
        step("spline: down to one knot", [&] { knots({1.0}); });
        step("spline: the field removed, as the first key's undo does", [&] {
            session->GetAttributeAtPath(avar)->ClearField(TfToken("spline"));
        });
        step("spline: a first knot again", [&] { knots({3.0}); });
        return 0;
    }
    // One layer a stage: an opinion left in a stronger one would hide the
    // next layer's.
    if (where == 0) {
        in(session, "session layer");
    } else if (where == 1) {
        in(root, "root layer");
    } else {
        // A layer of its own for animation, under the session layer.
        const SdfLayerRefPtr animation = SdfLayer::CreateAnonymous("animation");
        step("an empty animation layer added",
             [&] { session->InsertSubLayerPath(animation->GetIdentifier()); });
        in(animation, "animation layer");
    }
    return 0;
}

} // namespace

/// The first opinion the session layer gives each avar under \p under, as
/// a first key writes it, a spline of one knot, and the clearing of it: what
/// the next evaluation costs, against a value over the first. \p sampled:
/// over time samples the root layer holds of each, as baked or imported
/// animation leaves them, and at a time among them. \p asValue: a default
/// in place of the knot, as a drag without a key writes it. The transform
/// channels are told apart from the dials.
int
Firsts(const UsdStageRefPtr &stage, const SdfPath &rig, const SdfPath &under,
       bool room, bool sampled, bool asValue)
{
    const SdfLayerHandle session = stage->GetSessionLayer();
    std::vector<UsdAttribute> avars;
    for (const UsdPrim &prim : UsdPrimRange(stage->GetPrimAtPath(under))) {
        for (const UsdAttribute &a : prim.GetAttributes()) {
            const TfType type = a.GetTypeName().GetType();
            if (TfStringStartsWith(a.GetName().GetString(), "avars:") &&
                (type == TfType::Find<float>() ||
                 type == TfType::Find<double>()) &&
                !session->GetAttributeAtPath(a.GetPath())) {
                avars.push_back(a);
            }
        }
    }
    const auto shifted = [](const UsdAttribute &a, double shift) {
        VtValue held;
        a.Get(&held);
        const double value =
            (held.IsHolding<float>()    ? double(held.UncheckedGet<float>())
             : held.IsHolding<double>() ? held.UncheckedGet<double>()
                                        : 0.0) +
            shift;
        return a.GetTypeName().GetType() == TfType::Find<float>()
                   ? VtValue(float(value))
                   : VtValue(value);
    };
    if (sampled) {
        stage->SetEditTarget(stage->GetRootLayer());
        for (const UsdAttribute &a : avars)
            for (const double time : {1.0, 5.0, 9.0})
                a.Set(shifted(a, 0.0), UsdTimeCode(time));
    }
    RigExecRigEvaluator evaluator(stage, rig);
    evaluator.SetEditRoom(room);
    const UsdTimeCode rest =
        sampled ? UsdTimeCode(5.0) : UsdTimeCode::Default();
    std::vector<std::string> remarks;
    const bool compiles = evaluator.Compile(&remarks);
    const RigExecRigPose posed = evaluator.Evaluate(rest);
    if (!compiles || !posed.valid) {
        std::printf("the rig does not %s:\n", compiles ? "pose" : "compile");
        for (const std::string &line : compiles ? posed.diagnostics : remarks)
            std::printf("  %s\n", line.c_str());
        return 1;
    }
    stage->SetEditTarget(session);
    const auto spline = [](const UsdAttribute &a, double shift) {
        VtValue held;
        a.Get(&held);
        const double value =
            (held.IsHolding<float>()    ? double(held.UncheckedGet<float>())
             : held.IsHolding<double>() ? held.UncheckedGet<double>()
                                        : 0.0) +
            shift;
        const TfType type = a.GetTypeName().GetType();
        TsSpline curve(type);
        TsKnot knot(type);
        knot.SetTime(1.0);
        if (type == TfType::Find<float>())
            knot.SetValue(float(value));
        else
            knot.SetValue(value);
        curve.SetKnot(knot);
        return curve;
    };
    // The transform channels, then the dials.
    size_t slow[2] = {0, 0}, compiled[2] = {0, 0};
    std::vector<double> firsts[2], seconds[2], clears[2];
    const auto dial = [](const UsdAttribute &a) {
        static const char *const channels[] = {"tx", "ty", "tz", "rx", "ry",
                                               "rz", "sx", "sy", "sz"};
        const std::string name = a.GetName().GetString().substr(6);
        return std::find(std::begin(channels), std::end(channels), name) ==
               std::end(channels);
    };
    for (UsdAttribute a : avars) {
        const size_t g = dial(a) ? 1 : 0;
        const auto step = [&](const std::function<void()> &edit,
                              std::string *said) {
            const size_t builds = evaluator.GetBakedProgramBuildCount();
            edit();
            *said = Name(evaluator.GetLastNoticeDisposition());
            if (RigExecEvaluatorTesting::StructureDirty(evaluator))
                *said += " digest";
            const double ms = Milliseconds([&] { evaluator.Evaluate(rest); });
            if (evaluator.GetBakedProgramBuildCount() != builds) {
                *said += " COMPILED (" + evaluator.GetSpliceRefusal() + ")";
                ++compiled[g];
            }
            return ms;
        };
        std::string f, s, c;
        const TsSpline same = spline(a, 0.0), moved = spline(a, 0.01);
        const VtValue one = shifted(a, 0.0), other = shifted(a, 0.01);
        const double first = step(
            [&] {
                if (asValue)
                    a.Set(one);
                else
                    a.SetSpline(same);
            },
            &f);
        const double second = step(
            [&] {
                if (asValue)
                    a.Set(other);
                else
                    a.SetSpline(moved);
            },
            &s);
        const double clear = step(
            [&] {
                session->GetPrimAtPath(a.GetPrimPath())
                    ->RemoveProperty(session->GetAttributeAtPath(a.GetPath()));
            },
            &c);
        firsts[g].push_back(first);
        seconds[g].push_back(second);
        clears[g].push_back(clear);
        if (first > 3.0 * second + 5.0 || clear > 3.0 * second + 5.0) {
            ++slow[g];
            std::printf("%-70s first %7.1f ms %s; over %6.1f ms %s; clear "
                        "%7.1f ms %s\n",
                        a.GetPath().GetText(), first, f.c_str(), second,
                        s.c_str(), clear, c.c_str());
        }
    }
    const auto median = [](std::vector<double> v) {
        if (v.empty())
            return 0.0;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    const auto worst = [](const std::vector<double> &v) {
        return v.empty() ? 0.0 : *std::max_element(v.begin(), v.end());
    };
    for (size_t g = 0; g < 2; ++g)
        std::printf("%zu %s under %s, over %s, a first %s: %zu slow, %zu "
                    "compiles; medians: first %.1f ms, one over it %.1f ms, "
                    "cleared %.1f ms; worst first %.1f ms, cleared %.1f ms\n",
                    firsts[g].size(), g ? "dials" : "transform channels",
                    under.GetText(), sampled ? "time samples" : "a default",
                    asValue ? "value" : "knot", slow[g], compiled[g],
                    median(firsts[g]), median(seconds[g]), median(clears[g]),
                    worst(firsts[g]), worst(clears[g]));
    return 0;
}

/// Everyday keying of one channel, \p avar, in the session layer: a first
/// key, a second at another time, a key changed, and the undo of each, the
/// last one taking the spec away. What the next evaluation costs after
/// each, the median of \p rounds times through, and what the evaluator made
/// of the notice the first time. \p sampled: over time samples the root
/// layer holds of the channel before the first compile.
int
Keying(const UsdStageRefPtr &stage, const SdfPath &rig, const SdfPath &avar,
       bool room, bool sampled, int rounds)
{
    const SdfLayerHandle session = stage->GetSessionLayer();
    UsdAttribute a = stage->GetAttributeAtPath(avar);
    if (!a) {
        std::printf("no attribute %s\n", avar.GetText());
        return 1;
    }
    VtValue held;
    a.Get(&held);
    const TfType type = a.GetTypeName().GetType();
    const double base = held.IsHolding<float>()
                            ? double(held.UncheckedGet<float>())
                        : held.IsHolding<double>() ? held.UncheckedGet<double>()
                                                   : 0.0;
    if (sampled) {
        stage->SetEditTarget(stage->GetRootLayer());
        for (const double time : {1.0, 5.0, 9.0})
            a.Set(held, UsdTimeCode(time));
    }
    RigExecRigEvaluator evaluator(stage, rig);
    evaluator.SetEditRoom(room);
    const UsdTimeCode rest =
        sampled ? UsdTimeCode(5.0) : UsdTimeCode::Default();
    std::vector<std::string> remarks;
    if (!evaluator.Compile(&remarks) || !evaluator.Evaluate(rest).valid) {
        std::printf("the rig does not compile or pose\n");
        return 1;
    }
    stage->SetEditTarget(session);
    const auto curve = [&](const std::vector<std::pair<double, double>> &keys) {
        TsSpline spline(type);
        for (const auto &[time, shift] : keys) {
            TsKnot knot(type);
            knot.SetTime(time);
            if (type == TfType::Find<float>())
                knot.SetValue(float(base + shift));
            else
                knot.SetValue(base + shift);
            spline.SetKnot(knot);
        }
        return spline;
    };
    const TsSpline one = curve({{2.0, 0.0}});
    const TsSpline two = curve({{2.0, 0.0}, {7.0, 0.01}});
    const TsSpline changed = curve({{2.0, 0.0}, {7.0, 0.02}});
    const std::vector<std::pair<const char *, std::function<void()>>> steps = {
        {"a first key", [&] { a.SetSpline(one); }},
        {"a second key", [&] { a.SetSpline(two); }},
        {"a key changed", [&] { a.SetSpline(changed); }},
        {"undo: the key as it was", [&] { a.SetSpline(two); }},
        {"undo: the second key gone", [&] { a.SetSpline(one); }},
        {"undo: the first key gone", [&] {
             session->GetPrimAtPath(a.GetPrimPath())
                 ->RemoveProperty(session->GetAttributeAtPath(a.GetPath()));
         }}};
    std::vector<std::vector<double>> took(steps.size());
    std::vector<std::string> said(steps.size());
    std::vector<size_t> built(steps.size(), 0);
    for (int round = 0; round < rounds; ++round) {
        for (size_t i = 0; i < steps.size(); ++i) {
            const size_t builds = evaluator.GetBakedProgramBuildCount();
            steps[i].second();
            std::string now = Name(evaluator.GetLastNoticeDisposition());
            if (RigExecEvaluatorTesting::StructureDirty(evaluator))
                now += ", digest";
            took[i].push_back(Milliseconds([&] { evaluator.Evaluate(rest); }));
            if (evaluator.GetBakedProgramBuildCount() != builds)
                ++built[i];
            if (round == 0)
                said[i] = now;
        }
    }
    std::printf("%s, over %s, %d rounds\n", avar.GetText(),
                sampled ? "time samples" : "a default", rounds);
    for (size_t i = 0; i < steps.size(); ++i) {
        std::vector<double> sorted = took[i];
        std::sort(sorted.begin(), sorted.end());
        std::printf("  %-28s median %8.1f ms, worst %8.1f ms, first round "
                    "%8.1f ms (%s); a program built in %zu of %d\n",
                    steps[i].first, sorted[sorted.size() / 2], sorted.back(),
                    took[i][0], said[i].c_str(), built[i], rounds);
    }
    return 0;
}

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    std::string file, rig, mesh, avar;
    int rounds = 200, threads = 0;
    bool room = false, writes = false, knotsOnly = false, firsts = false;
    bool keying = false;
    bool sampled = false, asValue = false;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string flag = argv[i], value = argv[i + 1];
        if (flag == "--stage") {
            file = value;
        } else if (flag == "--rig") {
            rig = value;
        } else if (flag == "--mesh") {
            mesh = value;
        } else if (flag == "--avar") {
            avar = value;
        } else if (flag == "--room") {
            room = value != "0";
        } else if (flag == "--writes") {
            writes = value != "0";
            knotsOnly = value == "knots";
            firsts = value == "firsts";
            keying = value == "keying";
        } else if (flag == "--over") {
            sampled = value == "samples";
        } else if (flag == "--first") {
            asValue = value == "value";
        } else if (flag == "--rounds") {
            rounds = std::max(1, std::atoi(value.c_str()));
        } else if (flag == "--threads") {
            threads = std::atoi(value.c_str());
        }
    }
    if (file.empty() || rig.empty() || mesh.empty() || avar.empty()) {
        std::printf("usage: benchEditRoom --stage FILE --rig PATH --mesh PATH "
                    "--avar PROPERTY --room 0|1 [--rounds N] [--threads N]\n");
        return 1;
    }
    if (threads > 0) {
        WorkSetConcurrencyLimit(unsigned(threads));
    }
    if (keying) {
        const UsdStageRefPtr each = UsdStage::Open(file);
        return each ? Keying(each, SdfPath(rig), SdfPath(avar), room, sampled,
                             rounds == 200 ? 7 : rounds)
                    : 1;
    }
    if (firsts) {
        const UsdStageRefPtr each = UsdStage::Open(file);
        return each ? Firsts(each, SdfPath(rig), SdfPath(avar), room, sampled,
                             asValue)
                    : 1;
    }
    if (writes) {
        for (int where = 3; where >= (knotsOnly ? 3 : 0); --where) {
            const UsdStageRefPtr each = UsdStage::Open(file);
            if (!each ||
                Writes(each, SdfPath(rig), SdfPath(avar), room, where)) {
                return 1;
            }
        }
        return 0;
    }
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        return 1;
    }
    stage->SetEditTarget(stage->GetSessionLayer());
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, SdfPath(rig), SdfPath(mesh));
    const std::vector<RigExecShapeInfo> shapes =
        RigExecListShapes(stage, mover);
    const UsdAttribute dragged = stage->GetAttributeAtPath(SdfPath(avar));
    if (shapes.empty() || !dragged) {
        std::printf("needs a shape and the avar\n");
        return 1;
    }
    const UsdAttribute weight = stage->GetAttributeAtPath(
        shapes[0].path.AppendProperty(TfToken("inputs:weight")));
    const UsdTimeCode rest = UsdTimeCode::Default();

    // The compile, three times over, each an evaluator of its own.
    std::vector<double> compile;
    for (int i = 0; i < 3; ++i) {
        RigExecRigEvaluator once(stage, SdfPath(rig));
        once.SetEditRoom(room);
        compile.push_back(Milliseconds([&] { once.Compile(); }));
    }
    const double before = PrivateMegabytes();
    RigExecRigEvaluator evaluator(stage, SdfPath(rig));
    evaluator.SetEditRoom(room);
    bool valid = evaluator.Compile() && evaluator.Evaluate(rest).valid;
    evaluator.Evaluate(rest);
    const double held = PrivateMegabytes() - before;

    std::vector<double> drag, scrub, weigh;
    // A drag is an override of the avar, as a gizmo sends it: no edit of
    // the stage.
    VtValue start;
    dragged.Get(&start);
    const auto drags = [&](double value) {
        RigExecValueOverride drag;
        drag.prim = dragged.GetPrimPath();
        drag.attribute = dragged.GetName();
        drag.value =
            start.IsHolding<float>() ? VtValue(float(value)) : VtValue(value);
        evaluator.SetInteractiveOverrides({drag});
    };
    drags(1.0);
    evaluator.Evaluate(rest);
    const size_t builds = evaluator.GetBakedProgramBuildCount();
    for (int round = 0; round < rounds; ++round) {
        drags(double(round % 40));
        drag.push_back(Milliseconds(
            [&] { valid = evaluator.Evaluate(rest).valid && valid; }));
    }
    evaluator.SetInteractiveOverrides({});
    evaluator.Evaluate(rest);
    const double first = stage->GetStartTimeCode();
    const double span =
        std::max(1.0, stage->GetEndTimeCode() - stage->GetStartTimeCode());
    for (int round = 0; round < rounds; ++round) {
        const UsdTimeCode time(first + std::fmod(double(round), span));
        scrub.push_back(Milliseconds(
            [&] { valid = evaluator.Evaluate(time).valid && valid; }));
    }
    evaluator.Evaluate(rest);
    // A weight's first spec in the layer is an edit of its own: not timed.
    const size_t warm = evaluator.GetBakedProgramBuildCount();
    weight.Set(0.5f);
    evaluator.Evaluate(rest);
    const size_t untimed = evaluator.GetBakedProgramBuildCount() - warm;
    for (int round = 0; round < rounds; ++round) {
        weight.Set(0.01f * float(round % 100));
        weigh.push_back(Milliseconds(
            [&] { valid = evaluator.Evaluate(rest).valid && valid; }));
    }
    std::printf("room %d  compile %8.1f  held MB %8.1f  drag %7.3f  scrub "
                "%7.3f  weight %7.3f  builds while timed %zu%s\n",
                int(room), Median(compile), held, Median(drag), Median(scrub),
                Median(weigh),
                evaluator.GetBakedProgramBuildCount() - builds - untimed,
                valid ? "" : "  INVALID");
    return valid ? 0 : 1;
}
