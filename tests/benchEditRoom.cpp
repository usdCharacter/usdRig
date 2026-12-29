// benchEditRoom -- what the room a program keeps for edits costs when
// nothing is edited (RigExecRigEvaluator::SetEditRoom): the compile, the
// memory, and a frame of each kind: an avar dragged, a time scrubbed, a
// shape's weight set.
// Prints numbers and asserts nothing, so it is not registered with ctest.
//   benchEditRoom --stage FILE --rig PATH --mesh PATH --avar PROPERTY
//                 --room 0|1 [--rounds N] [--threads N]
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
#include "pxr/usd/usd/attribute.h"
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

} // namespace

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    std::string file, rig, mesh, avar;
    int rounds = 200, threads = 0;
    bool room = false;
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
