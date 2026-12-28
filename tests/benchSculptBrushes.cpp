// Times the brushes: topology, stroke begin and dabs of about 5000 points on
// meshes of 10k, 100k and 1M points, at one thread, four, and all, and what
// they hold in memory. Each stroke is played several times and the quickest
// counts, since other work on the machine only ever adds. With a file, replays
// the stroke recorded in it on each mesh instead of the built-in ones; with a
// number, only the mesh of about that many points.
#include "rigExec/api/taskRanges.h"
#include "rigExecMath/strokeRecord.h"
#include "rigExecSculptMeshes.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <sstream>
#include <thread>

using namespace rigExec;
using namespace rigExecSculptMeshes;

namespace {
double
Ms(const std::function<void()> &body)
{
    const auto start = std::chrono::steady_clock::now();
    body();
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - start)
        .count();
}
struct Times {
    std::vector<double> ms;
    double At(double share)
    {
        if (ms.empty())
            return 0.0;
        std::sort(ms.begin(), ms.end());
        return ms[std::min(ms.size() - 1, size_t(share * double(ms.size())))];
    }
};
} // namespace

int
main(int argc, char **argv)
{
    RigExecStrokeRecord given;
    const long only = argc > 1 ? std::atol(argv[1]) : 0;
    const bool replay = argc > 1 && only <= 0;
    if (replay) {
        std::ifstream in(argv[1]);
        std::stringstream text;
        text << in.rdbuf();
        std::string error;
        if (!in || !RigExecReadStrokeRecord(text.str(), &given, &error)) {
            std::printf("%s: %s\n", argv[1],
                        error.empty() ? "cannot be read" : error.c_str());
            return 1;
        }
    }
    const size_t all = std::min<size_t>(
        std::max<size_t>(std::thread::hardware_concurrency(), 1), 16);
    const auto four = RigExecCreateThreadTaskSystem(4);
    const auto many = RigExecCreateThreadTaskSystem(all);
    struct Runner {
        const char *name;
        RigExecRangeRunner ranges;
    };
    const std::vector<Runner> runners{
        {"1 thread", {}},
        {"4 threads", RigExecMakeRangeRunner(four.get(), 4)},
        {"all threads", RigExecMakeRangeRunner(many.get(), all)}};
    std::printf("all threads: %zu\n", all);
    for (int side : {41, 129, 408}) {
        if (only > 0 && std::abs(6L * side * side - only) > only / 5)
            continue;
        const Mesh mesh = MakeSphere(side);
        const size_t n = mesh.points.size();
        // A cap of the sphere that holds about 5000 points.
        const float radius =
            std::min(2.5f * std::sqrt(5000.0f / float(n)), 1.2f);
        std::vector<RrVec3f> relief = mesh.points;
        for (size_t p = 0; p < n; ++p)
            relief[p] *= 1.0f + 0.05f * radius * Noise(int(p));
        const auto mirror = RigExecSculptMirrorMap::Build(mesh.points.data(),
                                                          mesh.points.size());
        std::printf("\n%zu points, %zu faces, radius %.3g\n", n,
                    mesh.counts.size(), double(radius));
        for (const Runner &runner : runners) {
            RigExecSculptTopology::Ptr topology;
            double build = 1e9, index = 1e9, pose = 1e9;
            std::unique_ptr<RigExecSculptSurface> made;
            for (int pass = 0; pass < (n > 500000 ? 2 : 5); ++pass) {
                build = std::min(build, Ms([&] {
                                     topology = mesh.Topology(&runner.ranges);
                                 }));
                index =
                    std::min(index, Ms([&] {
                                 made = std::make_unique<RigExecSculptSurface>(
                                     topology, relief.data(), runner.ranges);
                             }));
                pose =
                    std::min(pose, Ms([&] { made->SetPoints(relief.data()); }));
            }
            RigExecSculptSurface &surface = *made;
            std::printf("%s: topology %.1f ms, surface %.1f ms, new pose "
                        "%.2f ms\n",
                        runner.name, build, index, pose);
            if (&runner == &runners[0])
                std::printf("  bytes per point: topology %.0f, surface %.0f\n",
                            double(topology->Bytes()) / double(n),
                            double(surface.Bytes()) / double(n));
            // Six radii of path at 240 samples a second, four to a call.
            const auto path =
                StrokeOnSphere(RrVec3f(0.3f, 0, 1),
                               RrVec3f(0.3f + std::min(3.0f * radius, 1.0f),
                                       std::min(3.0f * radius, 1.0f), 1),
                               120);
            // Back and forth over it so fast that a call of four samples lays
            // about four dabs.
            std::vector<RigExecSculptSample> fast;
            for (int sweep = 0; sweep < 4; ++sweep) {
                for (size_t i = 0; i < 10; ++i) {
                    const size_t at = i * (path.size() - 1) / 9;
                    fast.push_back(path[sweep % 2 ? path.size() - 1 - at : at]);
                    fast.back().time = double(fast.size()) / 480.0;
                }
            }
            const auto row = [&](const char *name, double begin, Times *dabs,
                                 double end, const RigExecStrokeReport &report,
                                 size_t first, size_t bytes) {
                std::printf("  %-12s begin %.3f, a dab median %.2f p95 %.2f, "
                            "cancel %.2f ms; %zu dabs, %zu points in the "
                            "first, %zu in all, "
                            "%.1f B/point\n",
                            name, begin, dabs->At(0.5), dabs->At(0.95), end,
                            report.dabs, first, report.reached,
                            double(bytes) / double(n));
            };
            const auto play = [&](const char *name, auto &stroke,
                                  const std::vector<RigExecSculptSample> &s,
                                  const std::function<bool()> &start) {
                double bestBegin = 1e9, bestEnd = 1e9;
                Times best, bestCalls;
                RigExecStrokeReport did;
                size_t first = 0;
                for (int pass = 0; pass < 15; ++pass) {
                    bool ok = false;
                    const double begin = Ms([&] { ok = start(); });
                    if (!ok) {
                        std::printf("  %s cannot begin\n", name);
                        return;
                    }
                    Times dabs, calls;
                    for (size_t i = 0; i < s.size(); i += 4) {
                        const size_t before = stroke.Report().dabs;
                        const double ms = Ms([&] {
                            stroke.Dab(s.data() + i,
                                       std::min<size_t>(4, s.size() - i));
                        });
                        const size_t laid = stroke.Report().dabs - before;
                        if (i == 0)
                            first = stroke.Report().reached;
                        calls.ms.push_back(ms);
                        for (size_t k = 0; k < laid; ++k)
                            dabs.ms.push_back(ms / double(laid));
                    }
                    const RigExecStrokeReport report = stroke.Report();
                    bestEnd = std::min(bestEnd, Ms([&] { stroke.Cancel(); }));
                    bestBegin = std::min(bestBegin, begin);
                    if (best.ms.empty() || dabs.At(0.5) < best.At(0.5)) {
                        best = dabs;
                        bestCalls = calls;
                        did = report;
                    }
                }
                if (s.size() == fast.size()) {
                    std::printf("  %-12s fast: a call median %.2f p95 %.2f ms; "
                                "%.1f dabs a call\n",
                                name, bestCalls.At(0.5), bestCalls.At(0.95),
                                double(did.dabs) / double(bestCalls.ms.size()));
                    return;
                }
                row(name, bestBegin, &best, bestEnd, did, first,
                    stroke.Bytes());
            };
            RigExecPointStroke points;
            RigExecWeightStroke weights;
            RigExecSkinTable skin;
            skin.influenceCount = 8;
            skin.elementSize = 4;
            for (size_t p = 0; p < n; ++p)
                for (int k = 0; k < 4; ++k) {
                    skin.indices.push_back(int((p / 97 + size_t(k)) % 8));
                    skin.weights.push_back(0.25f);
                }
            std::vector<float> field(n, 0.5f);
            const auto playPoints = [&](RigExecPointBrush brush,
                                        const char *name, bool symmetric,
                                        const auto &samples) {
                RigExecPointStrokeInputs inputs;
                inputs.base = inputs.source = mesh.points.data();
                if (symmetric)
                    inputs.mirror = mirror;
                surface.SetPoints(relief.data());
                play(name, points, samples,
                     [&] { return points.Begin(&surface, brush, inputs); });
            };
            const auto playWeights = [&](const RigExecWeightBrush &brush,
                                         const char *name,
                                         const std::vector<int> &influences,
                                         const auto &samples) {
                play(name, weights, samples, [&] {
                    return influences.empty()
                               ? weights.Begin(&surface, field.data(), brush)
                               : weights.Begin(&surface, &skin, influences,
                                               brush);
                });
            };
            if (replay) {
                if (given.paintsWeights)
                    playWeights(given.weightBrush, "recorded",
                                !given.influences.empty() ? given.influences
                                : given.influence < 0
                                    ? std::vector<int>{}
                                    : std::vector<int>{given.influence},
                                given.samples);
                else
                    playPoints(given.pointBrush, "recorded", false,
                               given.samples);
                continue;
            }
            for (auto kind :
                 {RigExecPointBrushKind::Grab, RigExecPointBrushKind::SnakeHook,
                  RigExecPointBrushKind::Draw, RigExecPointBrushKind::Clay,
                  RigExecPointBrushKind::Smooth, RigExecPointBrushKind::Relax,
                  RigExecPointBrushKind::EraseDelta})
                playPoints(RigExecMakePointBrush(kind, radius),
                           RigExecGetPointBrushInfo(kind).name, false, path);
            RigExecPointBrush draw =
                RigExecMakePointBrush(RigExecPointBrushKind::Draw, radius);
            playPoints(draw, "draw mirror", true, path);
            draw.tip.distance = RigExecSculptDistance::Volume;
            playPoints(draw, "draw volume", false, path);
            RigExecWeightBrush paint;
            paint.tip.radius = radius;
            playWeights(paint, "field add", {}, path);
            playWeights(paint, "skin add", {3}, path);
            const std::vector<int> five{3, 1, 4, 0, 6};
            playWeights(paint, "5 influences", five, path);
            paint.kind = RigExecWeightBrushKind::Smooth;
            playWeights(paint, "skin smooth", {3}, path);
            paint.allInfluences = false;
            playWeights(paint, "smooth 1", {3}, path);
            playWeights(paint, "smooth 5", five, path);
            paint.allInfluences = true;
            for (auto kind :
                 {RigExecPointBrushKind::Grab, RigExecPointBrushKind::Draw,
                  RigExecPointBrushKind::Clay, RigExecPointBrushKind::Smooth,
                  RigExecPointBrushKind::Relax})
                playPoints(RigExecMakePointBrush(kind, radius),
                           RigExecGetPointBrushInfo(kind).name, false, fast);
            draw.tip.distance = RigExecSculptDistance::Connected;
            playPoints(draw, "draw linked", false, fast);
            draw.tip.distance = RigExecSculptDistance::Volume;
            playPoints(draw, "draw volume", false, fast);
            playWeights(paint, "skin smooth", {3}, fast);
            paint.kind = RigExecWeightBrushKind::Add;
            playWeights(paint, "skin add", {3}, fast);
        }
    }
    return 0;
}
