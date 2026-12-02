
#include "rigExecRuntimeDrive.h"

#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/matrix4f.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/setenv.h"
#include "pxr/base/work/dispatcher.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

int gFailures = 0;

template <class T>
bool
SameBytes(const VtValue &a, const VtValue &b, bool *known)
{
    if (!a.IsHolding<T>())
        return false;
    *known = true;
    if (!b.IsHolding<T>())
        return false;
    const T &x = a.UncheckedGet<T>();
    const T &y = b.UncheckedGet<T>();
    return std::memcmp(&x, &y, sizeof(T)) == 0;
}

template <class T>
bool
SameArrayBytes(const VtValue &a, const VtValue &b, bool *known)
{
    if (!a.IsHolding<VtArray<T>>())
        return false;
    *known = true;
    if (!b.IsHolding<VtArray<T>>())
        return false;
    const VtArray<T> &x = a.UncheckedGet<VtArray<T>>();
    const VtArray<T> &y = b.UncheckedGet<VtArray<T>>();
    return x.size() == y.size() &&
           (x.empty() ||
            std::memcmp(x.cdata(), y.cdata(), x.size() * sizeof(T)) == 0);
}

// Byte equality for the value types a pose carries; operator== elsewhere.
bool
Identical(const VtValue &a, const VtValue &b)
{
    bool known = false;
    const bool same =
        SameArrayBytes<GfVec3f>(a, b, &known) ||
        SameArrayBytes<GfVec3d>(a, b, &known) ||
        SameArrayBytes<float>(a, b, &known) ||
        SameArrayBytes<double>(a, b, &known) ||
        SameArrayBytes<GfMatrix4d>(a, b, &known) ||
        SameArrayBytes<GfMatrix4f>(a, b, &known) ||
        SameBytes<GfMatrix4d>(a, b, &known) ||
        SameBytes<GfMatrix4f>(a, b, &known) ||
        SameBytes<GfVec3f>(a, b, &known) || SameBytes<GfVec3d>(a, b, &known) ||
        SameBytes<float>(a, b, &known) || SameBytes<double>(a, b, &known);
    return known ? same : a == b;
}

SdfPath
FindRig(const UsdStageRefPtr &stage)
{
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot")
            return prim.GetPath();
    }
    return SdfPath();
}

using Frames = std::vector<RigExecFrameEntries<VtValue>>;

bool
Run(const UsdStageRefPtr &stage, const SdfPath &rig,
    const std::vector<double> &times, Frames *out,
    std::vector<RigExecRigPose> *poses = nullptr)
{
    RigExecRigEvaluator evaluator(stage, rig);
    std::vector<std::string> errors;
    if (!evaluator.Compile(&errors)) {
        std::fprintf(stderr, "  compile failed: %s\n",
                     errors.empty() ? "" : errors.front().c_str());
        return false;
    }
    for (const double t : times) {
        RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(t));
        if (!pose.valid) {
            std::fprintf(stderr, "  frame %g invalid\n", t);
            return false;
        }
        out->push_back(pose.movedProperties);
        if (poses)
            poses->push_back(std::move(pose));
    }
    return true;
}

const unsigned kBatchSizes[] = {1u, 3u, 64u};

void
SetBatchSize(unsigned size)
{
    if (size)
        TfSetenv("RIGEXEC_BAKED_BATCH_NODES", std::to_string(size));
    else
        TfUnsetenv("RIGEXEC_BAKED_BATCH_NODES");
}

std::string
GetEnv(const char *name)
{
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
    const char *value = std::getenv(name);
#ifdef _MSC_VER
#pragma warning(pop)
#endif
    return value ? value : "";
}

void
SetEnv(const char *name, const std::string &value)
{
#ifdef _WIN32
    _putenv_s(name, value.c_str());
#else
    if (value.empty()) {
        unsetenv(name);
    } else {
        setenv(name, value.c_str(), 1);
    }
#endif
}

bool
Play(const UsdStageRefPtr &stage, const SdfPath &rig,
     const std::vector<double> &times,
     const std::vector<RigExecRigPose> &reference, bool parallel,
     const std::string &what, const char *simd = nullptr,
     size_t *differing = nullptr)
{
    RigExecRigEvaluator bakeEvaluator(stage, rig);
    std::vector<std::string> errors;
    std::vector<uint8_t> bytes;
    std::string error;
    RigExecTestPlayer player;
    const std::string setting = GetEnv("RIGEXEC_ENABLE_SIMD");
    const bool baked =
        bakeEvaluator.Compile(&errors) &&
        RigExecTestBakeAt(bakeEvaluator, times.front(), &bytes, &error);
    if (simd)
        SetEnv("RIGEXEC_ENABLE_SIMD", simd);
    const bool opened = baked && player.Open(bytes, stage, &error);
    if (simd)
        SetEnv("RIGEXEC_ENABLE_SIMD", setting);
    if (opened && simd &&
        player->GetSimdEnabledForTesting() != (simd[0] == '1')) {
        std::fprintf(stderr, "FAIL %s: the reader did not take SIMD %s\n",
                     what.c_str(), simd);
        return false;
    }
    if (!opened) {
        std::fprintf(stderr, "FAIL %s: no runtime: %s\n", what.c_str(),
                     error.empty() && !errors.empty() ? errors.front().c_str()
                                                      : error.c_str());
        return false;
    }
    WorkDispatcher dispatcher;
    if (parallel)
        player->SetTaskDispatch(
            [&](std::function<void()> task) {
                dispatcher.Run(std::move(task));
            },
            [&] { dispatcher.Wait(); });
    for (size_t f = 0; f < times.size(); ++f) {
        std::vector<std::string> diffs;
        if (differing && player.Play(times[f], &error)) {
            if (!RigExecCompareRuntimeOutputs(reference[f], player.Reader(),
                                              &diffs)) {
                if (!*differing)
                    std::printf("%s: frame %g: %s\n", what.c_str(), times[f],
                                diffs.front().c_str());
                *differing += diffs.size();
            }
            continue;
        }
        if (!player.Play(times[f], &error) ||
            !RigExecCompareRuntimeOutputs(reference[f], player.Reader(),
                                          &diffs)) {
            std::fprintf(stderr, "FAIL %s: frame %g: %s\n", what.c_str(),
                         times[f],
                         diffs.empty() ? error.c_str() : diffs.front().c_str());
            return false;
        }
    }
    return true;
}

void
Check(const std::string &stagePath)
{
    const UsdStageRefPtr stage = UsdStage::Open(stagePath);
    const SdfPath rig = stage ? FindRig(stage) : SdfPath();
    if (rig.IsEmpty()) {
        std::fprintf(stderr, "FAIL %s: no rig\n", stagePath.c_str());
        ++gFailures;
        return;
    }
    std::vector<double> times;
    double start = 1.0, end = 12.0;
    if (stage->HasAuthoredTimeCodeRange() &&
        stage->GetEndTimeCode() > stage->GetStartTimeCode()) {
        start = stage->GetStartTimeCode();
        end = std::min(stage->GetEndTimeCode(), start + 23.0);
    }
    for (double t = start; t <= end; t += 1.0)
        times.push_back(t);

    const unsigned hardware = WorkGetPhysicalConcurrencyLimit();
    const unsigned restore = WorkGetConcurrencyLimit();
    Frames reference;
    std::vector<RigExecRigPose> poses;
    SetBatchSize(1);
    WorkSetConcurrencyLimit(1);
    const bool ran = Run(stage, rig, times, &reference, &poses);
    if (!ran) {
        WorkSetConcurrencyLimit(restore);
        SetBatchSize(0);
        std::fprintf(stderr, "FAIL %s: single-threaded run\n",
                     stagePath.c_str());
        ++gFailures;
        return;
    }
    for (const unsigned batch : kBatchSizes) {
        SetBatchSize(batch);
        for (const unsigned threads : {1u, 2u, 3u, hardware}) {
            if ((threads == 1 && batch == 1) || threads > hardware)
                continue;
            WorkSetConcurrencyLimit(threads);
            Frames frames;
            if (!Run(stage, rig, times, &frames)) {
                std::fprintf(stderr, "FAIL %s: %u threads, batch %u\n",
                             stagePath.c_str(), threads, batch);
                ++gFailures;
                continue;
            }
            for (size_t f = 0; f < times.size(); ++f) {
                const auto &a = reference[f];
                const auto &b = frames[f];
                bool same = a.size() == b.size();
                for (auto i = a.begin(), j = b.begin(); same && i != a.end();
                     ++i, ++j) {
                    if (i->first != j->first ||
                        !Identical(i->second, j->second)) {
                        std::fprintf(stderr,
                                     "FAIL %s: %s differs at frame %g with %u "
                                     "threads, batch %u\n",
                                     stagePath.c_str(), i->first.GetText(),
                                     times[f], threads, batch);
                        same = false;
                    }
                }
                if (!same) {
                    ++gFailures;
                    break;
                }
            }
        }
        WorkSetConcurrencyLimit(hardware);
        for (const bool parallel : {false, true}) {
            const std::string what = TfGetBaseName(stagePath) + " runtime" +
                                     (parallel ? " on a pool" : "") +
                                     ", batch " + std::to_string(batch);
            if (!Play(stage, rig, times, poses, parallel, what))
                ++gFailures;
        }
    }
    SetBatchSize(0);
    const bool nativeSimd = TfGetenvBool("RIGEXEC_ENABLE_SIMD", true);
    for (const bool parallel : {false, true}) {
        size_t differing = 0;
        const std::string what =
            TfGetBaseName(stagePath) + " runtime with SIMD " +
            (nativeSimd ? "off" : "on") + (parallel ? " on a pool" : "");
        if (!Play(stage, rig, times, poses, parallel, what,
                  nativeSimd ? "0" : "1", &differing))
            ++gFailures;
        std::printf("%s: %zu value(s) differ from the native SIMD %s pose\n",
                    what.c_str(), differing, nativeSimd ? "on" : "off");
    }
    WorkSetConcurrencyLimit(restore);
    std::printf("checked %s (%zu frames)\n", TfGetBaseName(stagePath).c_str(),
                times.size());
}

} // namespace

int
main(int argc, char **argv)
{
#ifdef RIGEXEC_SCHEMA_RESOURCE_DIR
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
#endif
    for (int i = 1; i < argc; ++i)
        Check(argv[i]);
    if (gFailures) {
        std::fprintf(stderr, "testRigExecDeterminism: %d failure(s)\n",
                     gFailures);
        return 1;
    }
    std::printf("testRigExecDeterminism: ok\n");
    return 0;
}
