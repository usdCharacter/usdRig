// benchShapeEdits -- what sculpting a blend shape costs on a large mesh.
// A grid of --points points with three shapes ahead of a three-joint skin.
// Times one edit and the evaluation that answers it, for each kind of value a
// sculpt or a paint stroke commits, and the parts of a posed sculpt. An edit
// row prints the median over --rounds of the authoring (notices included),
// the evaluation, and whether the program was rebuilt.
// Prints numbers and asserts nothing, so it is not registered with ctest.
//   benchShapeEdits [--points N] [--rounds N] [--threads N] [--no-posed]
//                   [--save FILE]
// --save writes the stage and stops, for benchEditLatency --stage FILE, which
// splits an edit's cost by phase.
#include "rigExecAuthoring/shapeAuthoring.h"
#ifndef RIGEXEC_BENCH_NO_POSED
#include "rigExec/api/posedShape.h"
#endif
#include "rigExec/api/rigEvaluator.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/work/threadLimits.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>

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

} // namespace

int
main(int argc, char **argv)
{
    int points = 100000, rounds = 9, threads = 0;
    bool posed = true;
    std::string save;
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
        } else if (value("--save")) {
            save = argv[++i];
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
