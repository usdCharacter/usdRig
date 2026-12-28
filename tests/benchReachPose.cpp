// benchReachPose -- what going to the poses of a rig costs, and how near the
// controls get.
//   benchReachPose FILE [--pose NAME] [--profile] [--threads N]
// Reaches every RigExecPose of FILE that records controls, from the rig as it
// stands, and prints a line each: the weight at the recorded values and at the
// ones found, the evaluations, the time, and the values. Comparing two
// builds' lines says what a change to the search did.
// Prints numbers and asserts nothing, so it is not registered with ctest.
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecScene/poseDriver.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/usd/usd/primRange.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

double
Now()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void
PrintProfile(RigExecRigEvaluator &evaluator, int count)
{
    std::vector<RigExecProfileSummaryRow> rows =
        evaluator.GetProfiler().Summarize();
    std::sort(rows.begin(), rows.end(), [](const auto &a, const auto &b) {
        return a.totalUs > b.totalUs;
    });
    for (size_t i = 0; i < rows.size() && i < 40; ++i) {
        std::printf("    %8.3f ms %6zu  %s\n",
                    double(rows[i].totalUs) / 1000.0 / count, rows[i].count,
                    rows[i].name.c_str());
    }
    evaluator.ClearProfile();
}

} // namespace

int
main(int argc, char **argv)
{
    std::string file, only;
    bool profile = false;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--pose") && i + 1 < argc) {
            only = argv[++i];
        } else if (!std::strcmp(argv[i], "--threads") && i + 1 < argc) {
            WorkSetConcurrencyLimit(unsigned(std::atoi(argv[++i])));
        } else if (!std::strcmp(argv[i], "--profile")) {
            profile = true;
        } else {
            file = argv[i];
        }
    }
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        std::printf("cannot open %s\n", file.c_str());
        return 1;
    }
    SdfPath rig;
    std::vector<SdfPath> poses;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot" && rig.IsEmpty()) {
            rig = prim.GetPath();
        } else if (prim.GetTypeName() == "RigExecPose" &&
                   (only.empty() || prim.GetName() == only)) {
            poses.push_back(prim.GetPath());
        }
    }
    RigExecRigEvaluator evaluator(stage, rig);
    double start = Now();
    if (!evaluator.Compile() || !evaluator.Evaluate(1.0).valid) {
        std::printf("the rig does not evaluate\n");
        return 1;
    }
    std::printf("compiled and evaluated in %.0f ms\n", Now() - start);
    evaluator.SetProfilingEnabled(profile);
    std::vector<double> times;
    int reached = 0, evaluations = 0;
    for (const SdfPath &pose : poses) {
        std::vector<std::pair<SdfPath, double>> values;
        try {
            const RigExecPoseGoal goal = RigExecReadPoseGoal(stage, pose);
            if (!goal.refused.empty()) {
                continue;
            }
            for (const RigExecControlValue &one : goal.values) {
                values.emplace_back(one.property, one.value);
            }
        } catch (const std::exception &) {
            continue;
        }
        RigExecSculptPose at;
        at.time = 1.0;
        start = Now();
        const RigExecPoseReach reach =
            RigExecReachPose(evaluator, stage, pose, values, at);
        times.push_back(Now() - start);
        reached += reach.weight >= 0.95f;
        evaluations += reach.evaluations;
        std::printf("%s %.4f %.4f %d %.1f", pose.GetText(), reach.givenWeight,
                    reach.weight, reach.evaluations, times.back());
        for (const auto &[path, value] : reach.values) {
            std::printf(" %s.%s=%.3f", path.GetPrimPath().GetName().c_str(),
                        path.GetName().c_str(), value);
        }
        std::printf("\n");
        if (profile) {
            PrintProfile(evaluator, std::max(1, reach.evaluations));
        }
    }
    if (times.empty()) {
        return 1;
    }
    std::sort(times.begin(), times.end());
    std::printf("%zu poses, %d reach 0.95, %d evaluations; ms: median %.1f, "
                "p95 %.1f, worst %.1f\n",
                times.size(), reached, evaluations, times[times.size() / 2],
                times[times.size() * 95 / 100], times.back());
    return 0;
}
