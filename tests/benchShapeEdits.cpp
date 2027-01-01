// benchShapeEdits -- what sculpting a blend shape costs on a large mesh.
// A grid of --points points with three shapes ahead of a three-joint skin.
// Times one edit and the evaluation that answers it, for each kind of value a
// sculpt or a paint stroke commits, and the parts of a posed sculpt. An edit
// row prints the median over --rounds of the authoring (notices included),
// the evaluation, and whether the program was rebuilt.
// Prints numbers and asserts nothing, so it is not registered with ctest.
//   benchShapeEdits [--points N] [--rounds N] [--threads N] [--no-posed]
//                   [--save FILE]
//   benchShapeEdits --stage FILE --rig PATH --mesh PATH [--rounds N]
//                   [--rows TEXT | --refill]
// --save writes the stage and stops, for benchEditLatency --stage FILE, which
// splits an edit's cost by phase.
// --stage adds shapes, combinations and poses to a rig instead, in the session
// layer, and splits each into opening the private stage it is made on, making
// it there, committing it (what recomposes the stage and tells its listeners),
// the compile it asks for, by region, the evaluation, and the evaluation of a
// sculpt session's own evaluator. It also duplicates, turns off, removes,
// undoes and redoes, turns whole deformers off and on, makes a combination,
// undoes, redoes, changes, turns off, clears and removes it, then sculpts
// with one shape in hand and with five, and edits 20 shapes at once. A stroke
// held on the evaluator is timed first, beside the same one authored. --rows
// keeps the rows whose name holds TEXT, and nothing after them. --refill makes
// the edit room anew beside the evaluator instead (roomRefill.h): what that
// takes, what taking it over costs, and how soon it is given up.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"
#include "rigExecAuthoring/weightAuthoring.h"
#ifndef RIGEXEC_BENCH_NO_POSED
#include "rigExec/api/posedShape.h"
#endif
#include "rigExec/api/rigEvaluator.h"
#ifndef RIGEXEC_BENCH_NO_POSED
#include "rigExec/api/roomRefill.h"
#endif
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <thread>

using namespace rigExec;
using namespace rigExecTest;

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
    return values[values.size() / 2];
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

void
Row(const char *name, RigExecRigEvaluator &evaluator, int rounds,
    const std::function<void(int)> &edit)
{
    const UsdTimeCode time = UsdTimeCode::Default();
    std::vector<double> author, evaluate;
    evaluator.Evaluate(time);
    evaluator.Evaluate(time);
    const size_t builds = evaluator.GetBakedProgramBuildCount();
    RigExecNoticeDisposition disposition = RigExecNoticeDisposition::None;
    bool valid = true;
    for (int round = 0; round < rounds; ++round) {
        author.push_back(Milliseconds([&] { edit(round); }));
        disposition = evaluator.GetLastNoticeDisposition();
        evaluate.push_back(Milliseconds(
            [&] { valid = evaluator.Evaluate(time).valid && valid; }));
    }
    std::printf("%-34s %9.2f %9.2f   %-12s builds %zu%s\n", name,
                Median(author), Median(evaluate), Name(disposition),
                evaluator.GetBakedProgramBuildCount() - builds,
                valid ? "" : "  INVALID");
}

/// A stroke at \p count points of \p sample, held (SetHeldEdits) and then
/// authored: the call, and the evaluation that shows it, beside one that has
/// nothing to do.
void
HeldRows(const UsdStageRefPtr &stage, RigExecRigEvaluator &evaluator,
         const SdfPath &sample, int count, int rounds)
{
    const auto dab = [&](int round) {
        RigExecHeldEdit edit;
        edit.target = sample;
        for (int i = 0; i < count; ++i) {
            edit.points.push_back(i);
            edit.offsets.push_back(GfVec3f(0, 0.01f * float(round + 1), 0));
        }
        return edit;
    };
    const std::string points = std::to_string(count) + " points";
    Row((points + ", held").c_str(), evaluator, rounds,
        [&](int round) { evaluator.SetHeldEdits({dab(round)}); });
    evaluator.SetHeldEdits({});
    Row((points + ", authored").c_str(), evaluator, rounds, [&](int round) {
        const RigExecHeldEdit edit = dab(round);
        RigExecShapeDeltas deltas;
        deltas.indices = edit.points;
        deltas.offsets = edit.offsets;
        RigExecAddShapeDeltas(stage, sample, deltas);
    });
}

/// The same for the first \p count rows of \p mover's joint weights, each
/// moved between the two joints that hold the point most.
void
HeldRowsOfSkin(const UsdStageRefPtr &stage, RigExecRigEvaluator &evaluator,
               const SdfPath &mover, int count, int rounds)
{
    const RigExecSkinWeights skin = RigExecReadSkinWeights(stage, mover);
    const size_t size = size_t(skin.elementSize);
    const auto rows = [&](int round) {
        RigExecHeldEdit edit;
        edit.target = mover;
        for (size_t p = 0; p < size_t(count) && p * size < skin.weights.size();
             ++p) {
            const float *from = skin.weights.cdata() + p * size;
            edit.points.push_back(int(p));
            edit.weights.insert(edit.weights.end(), from, from + size);
            edit.influences.insert(edit.influences.end(),
                                   skin.indices.cdata() + p * size,
                                   skin.indices.cdata() + (p + 1) * size);
            float *row = edit.weights.data() + p * size;
            float *most = std::max_element(row, row + size);
            const float moved = *most * 0.9f * float(round + 1) / float(rounds);
            *most -= moved;
            row[most == row ? size - 1 : 0] += moved;
        }
        return edit;
    };
    const std::string points = std::to_string(count) + " points of a skin";
    Row((points + ", held").c_str(), evaluator, rounds,
        [&](int round) { evaluator.SetHeldEdits({rows(round)}); });
    for (const std::string &why : evaluator.GetHeldEditRefusals())
        if (!why.empty())
            std::printf("  refused: %s\n", why.c_str());
    evaluator.SetHeldEdits({});
    Row((points + ", authored").c_str(), evaluator, rounds, [&](int round) {
        const RigExecHeldEdit edit = rows(round);
        RigExecSkinWeights next = skin;
        std::copy(edit.weights.begin(), edit.weights.end(),
                  next.weights.begin());
        RigExecWriteSkinWeights(stage, mover, next);
    });
    RigExecWriteSkinWeights(stage, mover, skin);
}

#ifndef RIGEXEC_BENCH_NO_POSED
/// Uses up most of the room for poses of a joint, makes it anew beside, and
/// gives that up at moments spread over the time it takes, for --refill.
int
RefillRoom(const std::string &file, const SdfPath &rig, const SdfPath &mesh,
           int rounds)
{
    const UsdStageRefPtr stage = UsdStage::Open(file);
    stage->SetEditTarget(stage->GetSessionLayer());
    const SdfPath mover = RigExecEnsureBlendShapeMover(stage, rig, mesh);
    SdfPathVector driver;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (driver.empty() && prim.GetTypeName() == "RigExecPoseInterpolator") {
            prim.GetRelationship(TfToken("rigExec:driver")).GetTargets(&driver);
        }
    }
    const UsdTimeCode time = UsdTimeCode::Default();
    RigExecRigEvaluator evaluator(stage, rig);
    evaluator.SetEditRoom(true);
    if (driver.empty() || !evaluator.Evaluate(time).valid) {
        return 1;
    }
    int made = 0;
    const auto use = [&] {
        while (!evaluator.IsEditRoomLow()) {
            RigExecNewPose pose;
            pose.driver = driver[0];
            const float half = 0.05f + 0.04f * float(made);
            pose.rotation = GfQuatf(std::cos(half), 0.0f, 0.0f, std::sin(half));
            pose.name = "RefillPose" + std::to_string(made++);
            RigExecAddPose(stage, rig, pose, mover);
            evaluator.Evaluate(time);
        }
    };
    RigExecRoomRefill refill(evaluator);
    const auto wait = [&] {
        while (!refill.Take()) {
            if (!refill.IsRunning()) {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return true;
    };
    use();
    const size_t builds = evaluator.GetBakedProgramBuildCount();
    std::vector<double> begin, whole, take, first, beside;
    for (int round = 0; round < 3; ++round) {
        bool taken = false;
        evaluator.Evaluate(time);
        whole.push_back(Milliseconds([&] {
            begin.push_back(Milliseconds([&] { refill.Begin(time); }));
            while (refill.IsRunning() && !taken) {
                beside.push_back(
                    Milliseconds([&] { evaluator.Evaluate(time); }));
                take.push_back(Milliseconds([&] { taken = refill.Take(); }));
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }));
        first.push_back(Milliseconds([&] { evaluator.Evaluate(time); }));
        std::printf("taken %d, low %d\n", taken, evaluator.IsEditRoomLow());
        use();
    }
    std::printf("%d poses, builds %zu\nbegin %.1f  whole %.1f  take %.2f  "
                "first evaluation after %.1f  evaluation beside %.1f, at "
                "most %.1f  (ms)\n",
                made, evaluator.GetBakedProgramBuildCount() - builds,
                Median(begin), Median(whole),
                *std::max_element(take.begin(), take.end()), Median(first),
                Median(beside),
                *std::max_element(beside.begin(), beside.end()));
    const int moments = rounds * 20;
    std::vector<std::pair<double, double>> stops;
    for (int k = 0; k < moments; ++k) {
        const double at = Median(whole) * double(k) / double(moments);
        // Not while the last one is still being cleared away.
        while (!refill.Begin(time)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::this_thread::sleep_for(
            std::chrono::duration<double, std::milli>(at));
        stops.emplace_back(Milliseconds([&] { refill.Stop(); }), at);
    }
    std::sort(stops.begin(), stops.end());
    std::printf("given up in %.1f, 90%% within %.1f; the longest:\n",
                stops[stops.size() / 2].first,
                stops[stops.size() * 9 / 10].first);
    for (size_t k = stops.size() - std::min<size_t>(12, stops.size());
         k < stops.size(); ++k) {
        std::printf("    %8.1f at %8.1f\n", stops[k].first, stops[k].second);
    }
    return wait() ? 1 : 0;
}
#endif

/// Adds to the rig of a stage, for --stage.
int
AddToRig(const std::string &file, const SdfPath &rig, const SdfPath &mesh,
         int rounds, const std::string &rows)
{
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        return 1;
    }
    stage->SetEditTarget(stage->GetSessionLayer());
    const SdfPath mover = RigExecEnsureBlendShapeMover(stage, rig, mesh);
    const std::vector<RigExecShapeInfo> shapes =
        RigExecListShapes(stage, mover);
    // A joint the rig reads poses of already, so a pose joins its reader.
    SdfPath driver, skin;
    std::set<SdfPath> read;
    for (const UsdPrim &prim : stage->Traverse()) {
        SdfPathVector joints, moved;
        if (prim.GetTypeName() == "RigExecSkinMover" &&
            prim.GetRelationship(TfToken("rigExec:moves")).GetTargets(&moved) &&
            !moved.empty() && moved[0].GetPrimPath() == mesh) {
            skin = prim.GetPath();
        }
        if (prim.GetTypeName() == "RigExecPoseInterpolator" &&
            prim.GetRelationship(TfToken("rigExec:driver"))
                .GetTargets(&joints) &&
            !joints.empty()) {
            read.insert(joints[0]);
            if (driver.IsEmpty()) {
                driver = joints[0];
            }
        }
    }
    // And one it reads none of.
    SdfPath apart;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (apart.IsEmpty() && prim.GetTypeName() == "RigExecJoint" &&
            prim.GetPath().HasPrefix(rig) && !read.count(prim.GetPath())) {
            apart = prim.GetPath();
        }
    }
    if (shapes.size() < 2 || driver.IsEmpty()) {
        std::printf("needs two shapes and a pose of a joint\n");
        return 1;
    }
    if (rows.empty() ||
        std::string("find joint controls").find(rows) != std::string::npos) {
        // What an application asks before it makes a pose of a joint.
        std::vector<double> find;
        for (int round = 0; round < std::max(rounds, 5); ++round) {
            find.push_back(Milliseconds(
                [&] { RigExecFindJointControls(stage, rig, driver); }));
        }
        std::printf("find joint controls %8.1f  (median, ms)\n", Median(find));
    }
    RigExecRigEvaluator evaluator(stage, rig);
    // As an application that edits the rig has it: with room for what the
    // edits make.
    evaluator.SetEditRoom(true);
    const UsdTimeCode time = UsdTimeCode::Default();
    if (!evaluator.Compile() || !evaluator.Evaluate(time).valid) {
        std::printf("the rig does not evaluate\n");
        return 1;
    }
    if (rows.empty() || std::string("held").find(rows) != std::string::npos) {
        std::printf("a stroke of one shape (medians, ms)\n%-34s %9s %9s\n", "",
                    "edit", "evaluate");
        Row("nothing", evaluator, rounds, [](int) {});
        for (const RigExecShapeInfo &shape : shapes) {
            const RigExecShapeSampleInfo &last = shape.samples.back();
            if (!last.source.IsPrimPath()) {
                continue;
            }
            for (const int count : {1, 100, 1000, 5000}) {
                HeldRows(stage, evaluator, last.path, count, rounds);
            }
            break;
        }
        const SdfPath points = mesh.AppendProperty(TfToken("points"));
        for (const UsdPrim &prim : UsdPrimRange(stage->GetPrimAtPath(rig),
                                                UsdTraverseInstanceProxies())) {
            SdfPathVector moved;
            if (prim.GetTypeName() != "RigExecSkinMover" ||
                !prim.GetRelationship(TfToken("rigExec:moves"))
                     .GetTargets(&moved) ||
                std::find(moved.begin(), moved.end(), points) == moved.end()) {
                continue;
            }
            for (const int count : {500, 5000}) {
                HeldRowsOfSkin(stage, evaluator, prim.GetPath(), count, rounds);
            }
            break;
        }
    }
    evaluator.SetProfilingEnabled(true);
#ifndef RIGEXEC_BENCH_NO_POSED
    std::string refused;
    const auto beside = RigExecSculptSession::Open(stage, rig, &refused);
    if (!beside) {
        std::printf("%s\n", refused.c_str());
        return 1;
    }
#endif
    RigExecKeptEdit kept(stage);
    // The layer before and after each new shape, for undo and redo.
    std::vector<SdfLayerRefPtr> history;
    const auto keep = [&] {
        history.push_back(SdfLayer::CreateAnonymous());
        history.back()->TransferContent(stage->GetEditTarget().GetLayer());
    };
    const auto restore = [&](const UsdStagePtr &on, int at) {
        on->GetEditTarget().GetLayer()->TransferContent(history[size_t(at)]);
    };
    std::vector<SdfLayerRefPtr> posed;
    const auto pose = [&](const UsdStagePtr &on, const SdfPath &joint,
                          int round) {
        posed.push_back(SdfLayer::CreateAnonymous());
        posed.back()->TransferContent(on->GetEditTarget().GetLayer());
        RigExecNewPose pose;
        const float half = 0.3f + 0.05f * float(round);
        pose.driver = joint;
        pose.rotation =
            GfQuatf(std::cos(half), GfVec3f(0.6f, 0.0f, 0.8f) * std::sin(half));
        pose.name = "BenchPose" + std::to_string(round);
        RigExecAddPose(on, rig, pose, mover);
    };
    const auto unpose = [&](const UsdStagePtr &on, int) {
        on->GetEditTarget().GetLayer()->TransferContent(posed.back());
        posed.pop_back();
    };
    // Off and on in turn, on in the end.
    const auto last = [&](int round) { return (rounds - round) % 2 != 0; };
    const auto enable = [&](const UsdStagePtr &on, const SdfPath &mover,
                            int round) {
        if (const UsdPrim prim = on->GetPrimAtPath(mover)) {
            prim.CreateAttribute(TfToken("inputs:enabled"),
                                 SdfValueTypeNames->Bool)
                .Set(last(round));
        }
    };
    SdfPath plain = shapes[0].path, driven = shapes[0].path;
    for (const RigExecShapeInfo &shape : shapes) {
        (shape.weightSource.IsEmpty() ? plain : driven) = shape.path;
    }
    const auto mix = [&](int round) {
        return plain.GetParentPath().AppendChild(
            TfToken("BenchMix" + std::to_string(round)));
    };
    const std::vector<
        std::pair<const char *, std::function<void(const UsdStagePtr &, int)>>>
        edits = {
            {"shape",
             [&](const UsdStagePtr &on, int round) {
                 RigExecCreateShape(on, mover,
                                    "BenchShape" + std::to_string(round));
             }},
            {"undo", [&](const UsdStagePtr &on,
                         int round) { restore(on, rounds - 1 - round); }},
            {"redo",
             [&](const UsdStagePtr &on, int round) { restore(on, round + 1); }},
            {"duplicate",
             [&](const UsdStagePtr &on, int round) {
                 RigExecDuplicateShape(on, plain,
                                       "BenchTwin" + std::to_string(round));
             }},
            {"remove",
             [&](const UsdStagePtr &on, int round) {
                 RigExecRemoveShape(
                     on, plain.GetParentPath().AppendChild(
                             TfToken("BenchTwin" + std::to_string(round))));
             }},
            {"off, on",
             [&](const UsdStagePtr &on, int round) {
                 RigExecSetShapesOn(on, {plain}, last(round));
             }},
            {"pose off, on",
             [&](const UsdStagePtr &on, int round) {
                 RigExecSetShapesOn(on, {driven}, last(round));
             }},
            {"skin off, on", [&](const UsdStagePtr &on,
                                 int round) { enable(on, skin, round); }},
            {"mover off, on", [&](const UsdStagePtr &on,
                                  int round) { enable(on, mover, round); }},
            {"combination",
             [&](const UsdStagePtr &on, int round) {
                 RigExecCombineShapes(
                     on,
                     RigExecCreateShape(on, mover,
                                        "BenchMix" + std::to_string(round)),
                     {shapes[0].path, shapes[1].path},
                     RigExecShapeCombine::Product);
             }},
            {"comb. undo", [&](const UsdStagePtr &on,
                               int round) { restore(on, rounds - 1 - round); }},
            {"comb. redo",
             [&](const UsdStagePtr &on, int round) { restore(on, round + 1); }},
            {"comb. change",
             [&](const UsdStagePtr &on, int round) {
                 RigExecCombineShapes(on, mix(round),
                                      {shapes[1].path, shapes[0].path, plain},
                                      RigExecShapeCombine::Minimum);
             }},
            {"comb. off, on",
             [&](const UsdStagePtr &on, int round) {
                 RigExecSetShapesOn(on, {mix(0)}, last(round));
             }},
            {"comb. clear",
             [&](const UsdStagePtr &on, int round) {
                 RigExecDriveShape(on, mix(round), SdfPath());
             }},
            {"comb. remove",
             [&](const UsdStagePtr &on, int round) {
                 RigExecRemoveShape(on, mix(round));
             }},
            {"pose", [&](const UsdStagePtr &on,
                         int round) { pose(on, driver, round); }},
            {"pose undone", unpose},
            {"first pose",
             [&](const UsdStagePtr &on, int round) { pose(on, apart, round); }},
            {"first undone", unpose}};
    std::printf("%zu shapes, concurrency %u\n%-13s %8s %8s %8s %8s %8s %8s "
                "%8s %8s  (medians, ms)\n",
                shapes.size(), WorkGetConcurrencyLimit(), "add", "open",
                "author", "commit", "compile", "evaluate", "total", "session",
                "builds");
    for (const auto &[name, edit] : edits) {
        if (std::string(name).find(rows) == std::string::npos) {
            continue;
        }
        std::vector<double> open, author, commit, compile, evaluate, total,
            session;
        std::map<std::string, std::vector<double>> regions;
        // Why the rounds that compiled did, as the evaluator says.
        std::set<std::string> compiled;
        size_t builds = evaluator.GetBakedProgramBuildCount();
        bool valid = true;
        // The rows after these two undo and redo them.
        const bool creates =
            !std::strcmp(name, "shape") || !std::strcmp(name, "combination");
        if (creates) {
            history.clear();
            keep();
        }
        for (int round = 0; round < rounds; ++round) {
            evaluator.ClearProfile();
            std::unique_ptr<RigExecOneEdit> once;
            open.push_back(Milliseconds(
                [&] { once = std::make_unique<RigExecOneEdit>(stage); }));
            author.push_back(
                Milliseconds([&] { edit(once->GetStage(), round); }));
            commit.push_back(Milliseconds([&] {
                once->Commit();
                once.reset();
            }));
            const size_t builtBefore = evaluator.GetBakedProgramBuildCount();
            const double next = Milliseconds(
                [&] { valid = evaluator.Evaluate(time).valid && valid; });
            if (evaluator.GetBakedProgramBuildCount() != builtBefore) {
                // Stale, with no reason, when the notice itself replaced
                // the program: an undo that takes a scope's last spec away.
                compiled.insert(evaluator.GetLastNoticeDisposition() ==
                                        RigExecNoticeDisposition::Stale
                                    ? "the notice made the program stale"
                                    : evaluator.GetSpliceRefusal());
            }
            double built = 0.0;
            for (const RigExecProfileSummaryRow &row :
                 evaluator.GetProfiler().Summarize()) {
                const double ms = double(row.totalUs) / 1000.0;
                if (row.category == "compile") {
                    regions[row.name].push_back(ms);
                }
                if (row.name == "Compile") {
                    built = ms;
                }
            }
            compile.push_back(built);
            evaluate.push_back(next - built);
            total.push_back(open.back() + author.back() + commit.back() + next);
#ifndef RIGEXEC_BENCH_NO_POSED
            session.push_back(
                Milliseconds([&] { valid = beside->Prepare() && valid; }));
#else
            session.push_back(0.0);
#endif
            if (creates) {
                keep();
            }
        }
        builds = evaluator.GetBakedProgramBuildCount() - builds;
        std::printf("%-13s %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f %8zu%s\n",
                    name, Median(open), Median(author), Median(commit),
                    Median(compile), Median(evaluate), Median(total),
                    Median(session), builds, valid ? "" : "  INVALID");
        // Medians hide what the first edit of a program allocates.
        std::printf("    %-52s %8.1f\n", "the first of them, in all", total[0]);
        for (const std::string &why : compiled) {
            std::printf("    compiled: %s\n", why.c_str());
        }
        for (const auto &[region, ms] : regions) {
            if (Median(ms) >= 50.0 || TfStringStartsWith(region, "Settle.")) {
                std::printf("    %-52s %8.1f\n", region.c_str(), Median(ms));
            }
        }
    }
    if (shapes.size() < 20 || !rows.empty()) {
        return 0;
    }
    evaluator.SetProfilingEnabled(false);
    SdfPathVector many, samples;
    for (size_t k = 0; k < 20; ++k) {
        many.push_back(shapes[k].path);
        samples.push_back(shapes[k].samples.back().path);
        stage
            ->GetAttributeAtPath(
                many[k].AppendProperty(TfToken("inputs:weight")))
            .Set(1.0f);
    }
#ifndef RIGEXEC_BENCH_NO_POSED
    // The shapes' own drivers decide; the first of them that is on leads.
    std::string reason;
    const auto session = RigExecSculptSession::Open(stage, rig, &reason);
    size_t lead = samples.size();
    for (size_t k = 0; session && k < samples.size(); ++k) {
        const SdfPath pose = shapes[k].weightSource.GetPrimPath();
        if (pose.IsEmpty()) {
            continue;
        }
        try {
            RigExecGoToPose(stage, pose);
        } catch (const std::exception &) {
            continue;
        }
        if (RigExecPosedShape::Open(session, samples[k], &reason)
                ->Measure({})
                .ok) {
            lead = k;
            break;
        }
    }
    if (lead == samples.size()) {
        std::printf("no shape fires at its pose\n");
        return 1;
    }
    std::swap(samples[0], samples[lead]);
    std::swap(many[0], many[lead]);
    std::printf("sculpt (medians, ms)\n%-12s %8s %8s %8s %8s %8s\n", "shapes",
                "open", "measure", "refine", "author", "update");
    for (const size_t n : {size_t(1), size_t(5), size_t(1), size_t(5)}) {
        const SdfPathVector held(samples.begin(), samples.begin() + n);
        std::vector<double> open, measure, refine, author, update;
        for (int round = 0; round < rounds; ++round) {
            std::unique_ptr<RigExecPosedShape> edit;
            open.push_back(Milliseconds([&] {
                edit = RigExecPosedShape::Open(session, held, &reason);
            }));
            RigExecPosedMeasure measured;
            measure.push_back(
                Milliseconds([&] { measured = edit->Measure({}); }));
            RigExecPointOffsets moves;
            const size_t count = edit->GetPosedPoints().size();
            for (size_t i = 0; i < std::min(count, size_t(5000)); ++i) {
                moves.indices.push_back(int(i));
                moves.offsets.push_back(GfVec3f(0, 0.01f, 0));
            }
            RigExecPosedResidual residual;
            refine.push_back(
                Milliseconds([&] { residual = edit->Refine(moves); }));
            if (!measured.ok || !residual.ok) {
                std::printf("%s%s\n", measured.reason.c_str(),
                            residual.reason.c_str());
                return 1;
            }
            author.push_back(Milliseconds([&] {
                RigExecAddShapeDeltas(
                    stage, held,
                    RigExecShapeDeltas{residual.offsets.indices,
                                       residual.offsets.offsets});
            }));
            update.push_back(Milliseconds([&] { edit->Update(); }));
        }
        std::printf("%-12zu %8.2f %8.2f %8.2f %8.2f %8.2f\n", n, Median(open),
                    Median(measure), Median(refine), Median(author),
                    Median(update));
    }
#endif
    VtVec3fArray rest;
    stage->GetAttributeAtPath(mesh.AppendProperty(TfToken("points")))
        .Get(&rest);
    std::vector<int> all(rest.size()), other(rest.size(), -1);
    for (size_t i = 0; i < all.size(); ++i) {
        all[i] = int(i);
        other[i] = int(i ^ 1) < int(all.size()) ? int(i ^ 1) : -1;
    }
    std::vector<RigExecShapeMirrorPair> pairs;
    for (const SdfPath &sample : samples) {
        pairs.push_back({sample, SdfPath()});
    }
    std::printf("20 shapes (medians, ms)\n%-34s %9s %9s\n", "act", "author",
                "evaluate");
    Row("scale", evaluator, rounds,
        [&](int) { RigExecScaleShapeDeltas(stage, samples, 1.01f); });
    Row("prune", evaluator, rounds,
        [&](int) { RigExecPruneShapeDeltas(stage, samples, 1e-5f); });
    Row("erase", evaluator, rounds, [&](int) {
        RigExecEraseShapeDeltas(stage, samples, all,
                                std::vector<float>(all.size(), 0.01f));
    });
    Row("mirror", evaluator, rounds, [&](int) {
        RigExecMirrorShapeDeltas(stage, pairs, other, 0,
                                 RigExecShapeMirror::Flip);
    });
    Row("off, on", evaluator, rounds,
        [&](int round) { RigExecSetShapesOn(stage, many, round % 2); });
    RigExecSetShapesOn(stage, many, true);
    std::vector<std::vector<std::pair<SdfPath, std::string>>> copies;
    for (int round = 0; round < rounds; ++round) {
        copies.emplace_back();
        for (size_t k = 0; k < many.size(); ++k) {
            copies.back().push_back(
                {many[k], TfStringPrintf("BenchCopy%d_%zu", round, k)});
        }
    }
    std::vector<SdfPathVector> made(copies.size());
    Row("duplicate", evaluator, rounds, [&](int round) {
        for (const RigExecShapeEdit &edit :
             RigExecDuplicateShapes(stage, copies[size_t(round)])) {
            made[size_t(round)].push_back(edit.made);
        }
    });
    Row("remove", evaluator, rounds, [&](int round) {
        for (const RigExecShapeEdit &edit :
             RigExecRemoveShapes(stage, made[size_t(round)])) {
            if (!edit.IsDone()) {
                std::printf("%s\n", edit.reason.c_str());
            }
        }
    });
    Row("clear", evaluator, rounds,
        [&](int) { RigExecScaleShapeDeltas(stage, samples, 0.0f); });
    return 0;
}

} // namespace

int
main(int argc, char **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    int points = 100000, rounds = 9, threads = 0;
    bool posed = true, refill = false;
    std::string save, file, rig, mesh, rows;
    for (int i = 1; i < argc; ++i) {
        const auto value = [&](const char *flag) {
            return !std::strcmp(argv[i], flag) && i + 1 < argc;
        };
        if (value("--points")) {
            points = std::atoi(argv[++i]);
        } else if (value("--rounds")) {
            rounds = std::max(1, std::atoi(argv[++i]));
        } else if (value("--threads")) {
            threads = std::atoi(argv[++i]);
        } else if (value("--stage")) {
            file = argv[++i];
        } else if (value("--rig")) {
            rig = argv[++i];
        } else if (value("--mesh")) {
            mesh = argv[++i];
        } else if (value("--rows")) {
            rows = argv[++i];
        } else if (value("--save")) {
            save = argv[++i];
        } else if (!std::strcmp(argv[i], "--refill")) {
            refill = true;
        } else if (!std::strcmp(argv[i], "--no-posed")) {
            posed = false;
        } else {
            std::printf("usage: benchShapeEdits [--points N] [--rounds N] "
                        "[--threads N] [--no-posed] [--save FILE]\n");
            return 2;
        }
    }
    if (threads > 0) {
        WorkSetConcurrencyLimit(unsigned(threads));
    }
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
#ifndef RIGEXEC_BENCH_NO_POSED
    if (refill) {
        return RefillRoom(file, SdfPath(rig), SdfPath(mesh), rounds);
    }
#endif
    if (!file.empty()) {
        return AddToRig(file, SdfPath(rig), SdfPath(mesh), rounds, rows);
    }

    ShapeStageOptions options;
    options.columns = std::max(33, int(std::sqrt(double(points) * 4.0)));
    options.rows = std::max(9, points / options.columns);
    const int columns = options.columns;
    const int count = columns * options.rows;
    const UsdStageRefPtr stage = ShapeStage(options);
    PoseShapeStage(stage, 60.0, 30.0);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    std::vector<SdfPath> shapes, samples;
    for (const char *name : {"A", "B", "C"}) {
        shapes.push_back(RigExecCreateShape(stage, mover, name));
        samples.push_back(shapes.back().AppendChild(TfToken("Full")));
        RigExecShapeDeltas deltas;
        for (int i = int(shapes.size()) * count / 8; i < count / 2; ++i) {
            deltas.indices.push_back(i);
            deltas.offsets.push_back(GfVec3f(0, 0.05f, 0));
        }
        RigExecAddShapeDeltas(stage, samples.back(), deltas);
        stage
            ->GetAttributeAtPath(
                shapes.back().AppendProperty(TfToken("inputs:weight")))
            .Set(1.0f);
    }
    // A dense shape in the same mover.
    const SdfPath target("/Char/Targets/D.points");
    VtVec3fArray rest;
    stage->GetAttributeAtPath(kShapeMeshPoints).Get(&rest);
    const UsdAttribute targetPoints =
        stage->DefinePrim(target.GetPrimPath(), TfToken("Points"))
            .GetAttribute(TfToken("points"));
    targetPoints.Set(rest);
    RigExecBlendInputHandle dense =
        RigExecBlendShapeMoverHandle(stage, mover).AddBlendInput("D", 1.0f);
    dense.AddSample("Full", 1.0f).SetTargetPoints(target);

    // A brush of about 5000 points, somewhere else every round.
    const auto dab = [&](int round) {
        const int width = std::min(columns, 100), height = 50;
        RigExecShapeDeltas deltas;
        for (int r = 0; r < std::min(height, options.rows); ++r) {
            for (int c = 0; c < width; ++c) {
                deltas.indices.push_back(((round * 7 + r) % options.rows) *
                                             columns +
                                         (round * 31 + c) % columns);
                deltas.offsets.push_back(GfVec3f(0, 0.001f, 0));
            }
        }
        return deltas;
    };

    // A painted envelope on the blend shape mover.
    const auto addMask = [&] {
        const SdfPath path =
            RigExecRigBuilder::Create(stage, kShapeRig)
                .AddStaticWeight("Mask", kShapeMeshPoints,
                                 std::vector<float>(size_t(count), 1.0f))
                .GetPath();
        RigExecBlendShapeMoverHandle(stage, mover).SetWeightObject(path);
        return path;
    };
    if (!save.empty()) {
        addMask();
        return stage->GetRootLayer()->Export(save) ? 0 : 1;
    }
    std::printf("%d points, three sparse shapes and a dense one, skin of 3 "
                "joints, concurrency %u\n",
                count, WorkGetConcurrencyLimit());
    std::printf("%-34s %9s %9s\n", "edit (medians, ms)", "author", "evaluate");
    RigExecRigEvaluator evaluator(stage, kShapeRig);
    if (!evaluator.Compile()) {
        std::printf("the rig does not compile\n");
        return 1;
    }
    Row("nothing", evaluator, rounds, [](int) {});
    Row("shape weight", evaluator, rounds, [&](int round) {
        stage
            ->GetAttributeAtPath(
                shapes[0].AppendProperty(TfToken("inputs:weight")))
            .Set(0.5f + 0.01f * float(round));
    });
    Row("sparse: offsets, same points", evaluator, rounds, [&](int round) {
        RigExecScaleShapeDeltas(stage, samples[0], 1.0f + 0.01f * float(round));
    });
    Row("sparse: 5k dab, points grow", evaluator, rounds, [&](int round) {
        RigExecAddShapeDeltas(stage, samples[2], dab(round));
    });
    Row("sparse: 5k dab, held", evaluator, rounds, [&](int round) {
        const RigExecShapeDeltas deltas = dab(round);
        evaluator.SetHeldEdits({{samples[2], deltas.indices, deltas.offsets}});
    });
    evaluator.SetHeldEdits({});
    Row("dense: 5k dab in target points", evaluator, rounds, [&](int round) {
        const RigExecShapeDeltas deltas = dab(round);
        VtVec3fArray next;
        targetPoints.Get(&next);
        for (size_t k = 0; k < deltas.indices.size(); ++k) {
            next[size_t(deltas.indices[k])] += deltas.offsets[k];
        }
        targetPoints.Set(next);
    });
    const UsdAttribute jointWeights = stage->GetAttributeAtPath(
        SdfPath("/Char/Rig/Movers/Body/Skin.rigExec:jointWeights"));
    Row("skin: 5k joint weight rows", evaluator, rounds, [&](int round) {
        VtFloatArray next;
        jointWeights.Get(&next);
        for (int point : dab(round).indices) {
            std::swap(next[size_t(point) * 3], next[size_t(point) * 3 + 1]);
        }
        jointWeights.Set(next);
    });
    const UsdPrim mask = stage->GetPrimAtPath(addMask());
    const UsdAttribute values = mask.GetAttribute(TfToken("rigExec:values"));
    Row("static weight: 5k values", evaluator, rounds, [&](int round) {
        VtFloatArray next;
        values.Get(&next);
        for (int point : dab(round).indices) {
            next[size_t(point)] *= 0.99f;
        }
        values.Set(next);
    });

#ifndef RIGEXEC_BENCH_NO_POSED
    if (!posed) {
        return 0;
    }
    std::string reason;
    std::unique_ptr<RigExecPosedShape> edit;
    std::printf("posed sculpt (medians, ms)\n");
    std::printf("  open       %8.2f\n", Milliseconds([&] {
                    edit = RigExecPosedShape::Open(stage, kShapeRig, samples[1],
                                                   &reason);
                }));
    if (!edit) {
        std::printf("%s\n", reason.c_str());
        return 1;
    }
    std::vector<double> measure, solve, refine, update;
    RigExecPosedMeasure measured;
    RigExecPosedResidual residual;
    for (int round = 0; round < rounds; ++round) {
        measure.push_back(Milliseconds([&] { measured = edit->Measure({}); }));
        if (!measured.ok) {
            std::printf("%s\n", measured.reason.c_str());
            return 1;
        }
        const RigExecShapeDeltas shape = dab(round);
        const RigExecPointOffsets moves{shape.indices, shape.offsets};
        RigExecPointOffsets solved;
        solve.push_back(Milliseconds([&] { solved = edit->Solve(moves); }));
        refine.push_back(Milliseconds([&] { residual = edit->Refine(moves); }));
        RigExecAddShapeDeltas(
            stage, samples[1],
            {residual.offsets.indices, residual.offsets.offsets});
        update.push_back(Milliseconds([&] { edit->Update(); }));
    }
    std::printf("  measure    %8.2f\n  solve 5k   %8.3f\n"
                "  refine     %8.2f  (%d evaluations, max %.2e, rms %.2e)\n"
                "  update     %8.2f\n  memory     %8.1f bytes a point\n",
                Median(measure), Median(solve), Median(refine),
                residual.evaluations, residual.maxError, residual.rmsError,
                Median(update), double(measured.bytes) / double(count));
#endif
    return 0;
}
