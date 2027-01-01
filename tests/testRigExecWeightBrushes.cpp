// Weight brushes and whole-field operations: values stay in range, rows of a
// skin table keep their sum and their locks, and strokes keep the promises
// point strokes do.
#include "opAllocationCount.h"
#include "rigExec/api/taskRanges.h"
#include "rigExecMath/strokeRecord.h"
#include "rigExecMath/weightOps.h"
#include "rigExecSculptMeshes.h"

#include <algorithm>
#include <cstdio>
#include <limits>

using namespace rigExec;
using namespace rigExecSculptMeshes;
using Kind = RigExecWeightBrushKind;

static int failures = 0;
static const char *context = "";
#define CHECK(x)                                                               \
    do {                                                                       \
        if (!(x)) {                                                            \
            std::printf("FAILED line %d (%s): %s\n", __LINE__, context, #x);   \
            ++failures;                                                        \
        }                                                                      \
    } while (0)

static const float kNaN = std::numeric_limits<float>::quiet_NaN();
static bool
Near(double a, double b, double within = 1e-5)
{
    return std::abs(a - b) <= within;
}

static const int kSide = 33;
static const int kMiddle = 16 * kSide + 16;

/// A grid, a field, and a table of five influences: 0 in the middle, 1 and 2
/// at the left and right, 3 and 4 above and below.
struct Scene {
    Mesh mesh;
    RigExecSculptTopology::Ptr topology = mesh.Topology();
    RigExecSculptMirrorMap::Ptr mirror =
        RigExecSculptMirrorMap::Build(mesh.points.data(), mesh.points.size());
    std::vector<int> across{0, 2, 1, 3, 4};
    std::vector<float> field, source;
    RigExecSkinTable skin, other;

    explicit Scene(int elementSize = 5, int side = kSide) : mesh(MakeGrid(side))
    {
        skin.influenceCount = 5;
        skin.elementSize = elementSize;
        for (size_t p = 0; p < mesh.points.size(); ++p) {
            const float x = mesh.points[p][0], y = mesh.points[p][1];
            field.push_back(0.5f + 0.4f * std::cos(3.0f * x) * y);
            source.push_back(0.5f - 0.5f * y);
            const float raw[5] = {1.2f - std::abs(x), std::max(-x, 0.0f),
                                  std::max(x, 0.0f), std::max(y, 0.0f),
                                  std::max(-y, 0.0f)};
            std::vector<std::pair<float, int>> row;
            for (int k = 0; k < 5; ++k)
                row.push_back({raw[k], k});
            std::stable_sort(
                row.begin(), row.end(),
                [](const auto &a, const auto &b) { return a.first > b.first; });
            row.resize(size_t(elementSize));
            float sum = 0.0f;
            for (const auto &e : row)
                sum += e.first;
            for (const auto &e : row) {
                skin.indices.push_back(e.first > 0.0f ? e.second : 0);
                skin.weights.push_back(e.first / sum);
            }
        }
        other = skin;
        for (int &i : other.indices)
            i = across[size_t(i)];
    }
};

static double
Sum(const RigExecSkinTable &skin, size_t p)
{
    double sum = 0.0;
    for (int k = 0; k < skin.elementSize; ++k)
        sum += double(skin.weights[p * size_t(skin.elementSize) + size_t(k)]);
    return sum;
}
static bool
RowsSumToOne(const RigExecSkinTable &skin)
{
    for (size_t p = 0; p < skin.PointCount(); ++p)
        if (!Near(Sum(skin, p), 1.0))
            return false;
    return std::all_of(skin.weights.begin(), skin.weights.end(),
                       [](float w) { return w >= 0.0f && w <= 1.0f; });
}
static bool
SameTable(const RigExecSkinTable &a, const RigExecSkinTable &b)
{
    return a.elementSize == b.elementSize && SameBits(a.indices, b.indices) &&
           SameBits(a.weights, b.weights);
}

static RigExecWeightBrush
Brush(Kind kind, float value = 1.0f, float radius = 0.5f)
{
    RigExecWeightBrush brush;
    brush.kind = kind;
    brush.value = value;
    brush.tip.radius = radius;
    return brush;
}
static RigExecWeightBrush
FullBrush(Kind kind, float value)
{
    RigExecWeightBrush brush = Brush(kind, value);
    brush.tip.strength = 1.0f;
    brush.tip.profile = RigExecFalloffProfile::Constant;
    return brush;
}
static const std::vector<RigExecSculptSample> kPoke =
    StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 1);
static const std::vector<RigExecSculptSample> kAcross =
    StrokeOnGrid(RrVec3f(-0.4f, 0, 0), RrVec3f(0.5f, 0.2f, 0), 13);

template <class Body>
static void
EachBrush(const Body &body)
{
    for (int k = 0; k < kRigExecWeightBrushKindCount; ++k) {
        context = RigExecWeightBrushName(Kind(k));
        body(Kind(k));
    }
    context = "";
}

static void
TestFields()
{
    const Scene scene;
    RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
    RigExecWeightStroke stroke;
    const auto paint = [&](std::vector<float> *field,
                           const RigExecWeightBrush &brush,
                           const std::vector<RigExecSculptSample> &samples) {
        RigExecWeightStrokeInputs inputs;
        inputs.sourceField = scene.source.data();
        CHECK(stroke.Begin(&surface, field->data(), brush, inputs));
        stroke.Dab(samples.data(), samples.size());
        stroke.End();
        return (*field)[size_t(kMiddle)];
    };
    const std::vector<float> even(scene.field.size(), 0.5f);
    const auto once = [&](const RigExecWeightBrush &brush) {
        std::vector<float> field = even;
        return double(paint(&field, brush, kPoke));
    };
    CHECK(Near(once(FullBrush(Kind::Add, 0.25f)), 0.75));
    CHECK(Near(once(FullBrush(Kind::Add, 0.75f)), 1.0));
    CHECK(Near(once(FullBrush(Kind::Subtract, 0.125f)), 0.375));
    CHECK(Near(once(FullBrush(Kind::Replace, 0.9f)), 0.9));
    CHECK(Near(once(FullBrush(Kind::Scale, 0.5f)), 0.25));
    RigExecWeightBrush inverted = FullBrush(Kind::Add, 0.25f);
    inverted.tip.invert = true;
    CHECK(Near(once(inverted), 0.25));
    // Back and forth in one stroke is still one coat, unless it accumulates.
    auto back = kAcross;
    back.insert(back.end(), kAcross.rbegin(), kAcross.rend());
    for (size_t i = 0; i < back.size(); ++i)
        back[i].time = double(i);
    RigExecWeightBrush coat = FullBrush(Kind::Add, 0.2f);
    std::vector<float> field = even;
    CHECK(Near(paint(&field, coat, back), 0.7));
    coat.accumulate = true;
    field = even;
    CHECK(paint(&field, coat, back) > 0.75f);
    // Average meets in the middle; Smooth evens out; Sharpen does not.
    const auto spread = [&](Kind kind) {
        std::vector<float> f;
        for (size_t p = 0; p < even.size(); ++p)
            f.push_back(0.5f + 0.3f * Noise(int(p)));
        RigExecWeightBrush brush = FullBrush(kind, 1.0f);
        brush.tip.strength = 0.5f;
        paint(&f, brush, kAcross);
        double sum = 0.0;
        for (int d : {-2, -1, 1, 2, kSide, -kSide})
            sum +=
                double(std::abs(f[size_t(kMiddle + d)] - f[size_t(kMiddle)]));
        return sum;
    };
    const double smooth = spread(Kind::Smooth), sharp = spread(Kind::Sharpen);
    CHECK(smooth < 0.7 * sharp && spread(Kind::Average) < sharp);
    // A gradient runs from its first sample to its last, wherever between.
    field = even;
    RigExecWeightBrush ramp = FullBrush(Kind::Gradient, 0.0f);
    ramp.endValue = 1.0f;
    paint(&field, ramp,
          StrokeOnGrid(RrVec3f(-0.5f, 0, 0), RrVec3f(0.5f, 0, 0), 5));
    for (int i = 9; i < 24; ++i)
        CHECK(Near(field[size_t(16 * kSide + i)], i / 16.0 - 0.5, 1e-5));
    field = scene.field;
    CHECK(Near(paint(&field, FullBrush(Kind::Clone, 1.0f), kPoke),
               scene.source[size_t(kMiddle)]));
}

/// What every brush promises on a table: rows that sum to one, locks that
/// hold, changes that are the whole change, undo data and a true cancel.
static void
TestEveryBrush()
{
    for (int elementSize : {5, 3})
        for (int lock : {-1, 0, 2})
            for (bool symmetric : {false, true})
                for (bool all : {true, false}) {
                    Scene scene(elementSize);
                    if (lock >= 0) {
                        scene.skin.locked.assign(5, 0);
                        scene.skin.locked[size_t(lock)] = 1;
                    }
                    RigExecSculptSurface surface(scene.topology,
                                                 scene.mesh.points.data());
                    RigExecWeightStroke stroke;
                    EachBrush([&](Kind kind) {
                        RigExecSkinTable skin = scene.skin;
                        RigExecSkinTable follow = skin;
                        RigExecWeightStrokeInputs inputs;
                        inputs.sourceSkin = &scene.other;
                        if (symmetric) {
                            inputs.mirror = scene.mirror;
                            inputs.mirrorInfluence = &scene.across;
                        }
                        RigExecWeightBrush brush = Brush(kind, 0.4f);
                        brush.allInfluences = all;
                        const size_t size = size_t(elementSize);
                        const auto apply = [&](const RigExecWeightChange &c) {
                            for (size_t i = 0; i < c.indices.size(); ++i) {
                                const size_t first =
                                    size_t(c.indices[i]) * size;
                                std::copy_n(c.weights.begin() + i * size, size,
                                            follow.weights.begin() +
                                                ptrdiff_t(first));
                                std::copy_n(
                                    c.skinIndices.begin() + i * size, size,
                                    follow.indices.begin() + ptrdiff_t(first));
                            }
                        };
                        std::string error;
                        CHECK(stroke.Begin(&surface, &skin, 1, brush, inputs,
                                           &error));
                        for (const RigExecSculptSample &s : kAcross) {
                            apply(stroke.Dab(s));
                            CHECK(SameTable(follow, skin));
                        }
                        const RigExecWeightChange done = stroke.End();
                        CHECK(done.indices.size() > 0);
                        CHECK(stroke.Report().changed == done.indices.size());
                        CHECK(stroke.Report().unnormalized == 0);
                        CHECK(RowsSumToOne(skin));
                        if (lock >= 0)
                            for (size_t p = 0; p < skin.PointCount(); ++p)
                                CHECK(skin.Weight(p, lock) ==
                                      scene.skin.Weight(p, lock));
                        if (symmetric && elementSize == 5 && lock != 2)
                            for (size_t p = 0; p < skin.PointCount(); ++p)
                                for (int k = 0; k < 5; ++k)
                                    CHECK(Near(
                                        skin.Weight(p, k),
                                        skin.Weight(
                                            size_t(scene.mirror->partner[p]),
                                            scene.across[size_t(k)]),
                                        2e-5));
                        // The old values undo it.
                        RigExecSkinTable undo = skin;
                        for (size_t i = 0; i < done.indices.size(); ++i)
                            for (size_t k = 0; k < size; ++k) {
                                const size_t at =
                                    size_t(done.indices[i]) * size + k;
                                undo.weights[at] =
                                    done.oldWeights[i * size + k];
                                undo.indices[at] =
                                    done.oldSkinIndices[i * size + k];
                            }
                        CHECK(SameTable(undo, scene.skin));

                        skin = follow = scene.skin;
                        CHECK(stroke.Begin(&surface, &skin, 1, brush, inputs));
                        apply(stroke.Dab(kAcross.data(), kAcross.size()));
                        apply(stroke.Cancel());
                        CHECK(SameTable(skin, scene.skin));
                        CHECK(SameTable(follow, scene.skin));
                    });
                }
}

/// One row, one influence, by hand.
static void
TestRowRules()
{
    const Mesh grid = MakeGrid(3);
    RigExecSculptSurface surface(grid.Topology(), grid.points.data());
    RigExecWeightStroke stroke;
    struct Row {
        std::vector<int> indices;
        std::vector<float> weights;
        RigExecStrokeReport report;
        float Of(int k) const
        {
            float sum = 0.0f;
            for (size_t i = 0; i < indices.size(); ++i)
                sum += indices[i] == k ? weights[i] : 0.0f;
            return sum;
        }
    };
    const auto replace =
        [&](std::vector<int> indices, std::vector<float> weights,
            std::vector<uint8_t> locked, int influence, float value) {
            RigExecSkinTable skin;
            skin.influenceCount = 6;
            skin.elementSize = int(indices.size());
            if (!locked.empty())
                locked.resize(6, 0);
            skin.locked = std::move(locked);
            for (size_t p = 0; p < grid.points.size(); ++p) {
                skin.indices.insert(skin.indices.end(), indices.begin(),
                                    indices.end());
                skin.weights.insert(skin.weights.end(), weights.begin(),
                                    weights.end());
            }
            CHECK(stroke.Begin(&surface, &skin, influence,
                               FullBrush(Kind::Replace, value)));
            stroke.Dab(kPoke.data(), 1);
            stroke.End();
            const ptrdiff_t first = 4 * ptrdiff_t(indices.size());
            Row row;
            row.report = stroke.Report();
            row.indices.assign(skin.indices.begin() + first,
                               skin.indices.begin() + first +
                                   ptrdiff_t(indices.size()));
            row.weights.assign(skin.weights.begin() + first,
                               skin.weights.begin() + first +
                                   ptrdiff_t(indices.size()));
            return row;
        };
    // The others give and take in proportion.
    Row row = replace({0, 1, 2}, {0.2f, 0.6f, 0.2f}, {}, 0, 0.6f);
    CHECK(Near(row.Of(0), 0.6) && Near(row.Of(1), 0.3) && Near(row.Of(2), 0.1));
    // Nothing to give it to: it keeps what it has.
    row = replace({0, 0}, {1.0f, 0.0f}, {}, 0, 0.25f);
    CHECK(Near(row.Of(0), 1.0));
    // A lock holds its weight, and stops the rest at what it leaves.
    row = replace({0, 1, 2}, {0.25f, 0.5f, 0.25f}, {0, 1}, 0, 1.0f);
    CHECK(row.Of(1) == 0.5f && Near(row.Of(0), 0.5) && row.Of(2) == 0.0f);
    CHECK(row.report.locked == 1 && row.report.unnormalized == 0);
    row = replace({0, 1, 2}, {0.25f, 0.5f, 0.25f}, {1}, 0, 1.0f);
    CHECK(row.Of(0) == 0.25f && row.Of(1) == 0.5f && row.report.locked == 1);
    CHECK(row.report.changed == 0);
    // Locks past one stay past one, and the report says so.
    row = replace({0, 1, 2}, {0.2f, 0.7f, 0.6f}, {0, 1, 1}, 0, 1.0f);
    CHECK(row.Of(1) == 0.7f && row.Of(2) == 0.6f && row.Of(0) == 0.0f);
    CHECK(row.report.unnormalized == 1);
    // A full row gives up its smallest weight to a new influence.
    row = replace({0, 1, 2}, {0.5f, 0.3f, 0.2f}, {}, 4, 0.6f);
    CHECK(Near(row.Of(4), 0.6, 0.08) && row.Of(2) == 0.0f);
    CHECK(Near(row.Of(0) + row.Of(1) + row.Of(4), 1.0));
    // An influence listed twice is one influence.
    row = replace({0, 1, 0}, {0.3f, 0.4f, 0.3f}, {}, 0, 0.2f);
    CHECK(Near(row.Of(0), 0.2) && Near(row.Of(1), 0.8));
    // Broken weights are taken for none.
    row = replace({0, 1, 2}, {kNaN, 0.5f, -1.0f}, {}, 0, 0.5f);
    CHECK(Near(row.Of(0), 0.5) && Near(row.Of(1), 0.5));
}

static void
TestStrokes()
{
    // Large enough that the loops are divided.
    const Scene scene(5, 129);
    const int middle = 64 * 129 + 64;
    std::atomic<size_t> splits{0};
    const auto tasks = RigExecCreateThreadTaskSystem(8);
    RigExecWeightStroke stroke;
    EachBrush([&](Kind kind) {
        for (bool onSkin : {false, true}) {
            struct Result {
                std::vector<float> field;
                RigExecSkinTable skin;
            };
            RigExecStrokeRecord record;
            const auto run = [&](size_t threads, int count, size_t batch,
                                 RigExecStrokeRecord *into,
                                 const RigExecStrokeRecord *from) {
                RigExecSculptSurface surface(
                    scene.topology, scene.mesh.points.data(),
                    threads ? CountSplits(
                                  RigExecMakeRangeRunner(tasks.get(), threads),
                                  &splits)
                            : RigExecRangeRunner());
                splits = 0;
                Result result{scene.field, scene.skin};
                RigExecWeightStrokeInputs inputs;
                inputs.sourceField = scene.source.data();
                inputs.sourceSkin = &scene.other;
                inputs.mirror = scene.mirror;
                inputs.mirrorInfluence = &scene.across;
                inputs.record = into;
                RigExecWeightBrush brush = Brush(kind, 0.7f, 0.6f);
                brush.accumulate = true;
                brush.tip.curve = {0.0f, 0.4f, 0.8f, 1.0f};
                const auto samples = StrokeOnGrid(
                    RrVec3f(-0.3f, 0, 0), RrVec3f(0.5f, 0.2f, 0), count);
                if (from) {
                    CHECK(onSkin ? RigExecReplayStroke(*from, &stroke, &surface,
                                                       &result.skin, inputs)
                                 : RigExecReplayStroke(*from, &stroke, &surface,
                                                       result.field.data(),
                                                       inputs));
                } else {
                    CHECK(onSkin ? stroke.Begin(&surface, &result.skin, 2,
                                                brush, inputs)
                                 : stroke.Begin(&surface, result.field.data(),
                                                brush, inputs));
                    for (size_t i = 0; i < samples.size(); i += batch)
                        stroke.Dab(samples.data() + i,
                                   std::min(batch, samples.size() - i));
                }
                CHECK((splits > 0) == (threads > 0));
                stroke.End();
                return result;
            };
            const auto same = [](const Result &a, const Result &b) {
                return SameBits(a.field, b.field) && SameTable(a.skin, b.skin);
            };
            const Result one = run(0, 40, 1, &record, nullptr);
            CHECK(same(one, run(1, 40, 1, nullptr, nullptr)));
            CHECK(same(one, run(3, 40, 9, nullptr, nullptr)));
            CHECK(same(one, run(8, 40, 40, nullptr, nullptr)));
            RigExecStrokeRecord read;
            CHECK(RigExecReadStrokeRecord(RigExecWriteStrokeRecord(record),
                                          &read));
            CHECK(same(one, run(8, 0, 1, nullptr, &read)));
            const Result few = run(0, 3, 1, nullptr, nullptr);
            for (size_t p = 0; p < one.field.size(); ++p) {
                CHECK(Near(one.field[p], few.field[p], 1e-3));
                for (int k = 0; k < 5; ++k)
                    CHECK(Near(one.skin.Weight(p, k), few.skin.Weight(p, k),
                               1e-3));
            }
            CHECK(!SameBits(onSkin ? one.skin.weights : one.field,
                            onSkin ? scene.skin.weights : scene.field));
        }
    });
    // Warm, a stroke allocates nothing.
    EachBrush([&](Kind kind) {
        RigExecSculptSurface surface(
            scene.topology, scene.mesh.points.data(),
            CountSplits(RigExecMakeRangeRunner(tasks.get(), 4), &splits));
        splits = 0;
        RigExecSkinTable skin = scene.skin;
        RigExecWeightStrokeInputs inputs;
        inputs.sourceSkin = &scene.other;
        inputs.mirror = scene.mirror;
        inputs.mirrorInfluence = &scene.across;
        const RigExecWeightBrush brush = Brush(kind, 1.0f, 0.6f);
        const auto warm =
            StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0.1f, 0, 0), 3);
        const auto play = [&] {
            stroke.Begin(&surface, &skin, 1, brush, inputs);
            for (const RigExecSculptSample &s : warm)
                stroke.Dab(s);
            stroke.Cancel();
        };
        // Each pool thread warms its own rows, whichever slices it gets.
        for (int i = 0; i < 40; ++i)
            play();
        const size_t made = opAllocationCount::Count(play);
        if (made)
            std::printf("%s allocates %zu times\n", context, made);
        CHECK(opAllocationCount::AtMost(made, 4));
        CHECK(splits > 0);
    });
    // Broken input is refused or left alone.
    RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
    RigExecSkinTable skin = scene.skin;
    std::string error;
    CHECK(!stroke.Begin(&surface, &skin, 5, Brush(Kind::Add), {}, &error));
    CHECK(!error.empty());
    CHECK(!stroke.Begin(&surface, &skin, 0, Brush(Kind::Clone)));
    CHECK(!stroke.Begin(&surface, static_cast<float *>(nullptr),
                        Brush(Kind::Add)));
    CHECK(!stroke.Begin(&surface, &skin, 0, Brush(Kind::Add, kNaN)));
    skin.indices[3] = 9;
    CHECK(!stroke.Begin(&surface, &skin, 0, Brush(Kind::Add)));
    std::vector<float> field = scene.field;
    field[size_t(middle)] = kNaN;
    EachBrush([&](Kind kind) {
        RigExecWeightStrokeInputs inputs;
        inputs.sourceField = field.data();
        std::vector<float> f = field;
        CHECK(stroke.Begin(&surface, f.data(), Brush(kind), inputs));
        stroke.Dab(kAcross.data(), kAcross.size());
        stroke.End();
        for (size_t p = 0; p < f.size(); ++p)
            CHECK(int(p) == middle || (f[p] >= 0.0f && f[p] <= 1.0f));
    });
    // A mask protects both sides of a mirrored stroke, each its own.
    skin = scene.skin;
    std::vector<float> mask;
    for (const RrVec3f &p : scene.mesh.points)
        mask.push_back(p[0] < 0.0f ? 1.0f : 0.0f);
    EachBrush([&](Kind kind) {
        for (float x : {-0.4f, 0.4f}) {
            RigExecWeightStrokeInputs inputs;
            inputs.sourceField = scene.source.data();
            inputs.sourceSkin = &scene.other;
            inputs.mirror = scene.mirror;
            inputs.mirrorInfluence = &scene.across;
            const auto poke =
                StrokeOnGrid(RrVec3f(x, 0, 0), RrVec3f(x, 0.2f, 0), 3);
            const auto play = [&](const float *protect, RigExecSkinTable *t) {
                std::vector<float> f = scene.field;
                *t = scene.skin;
                inputs.mask = protect;
                RigExecWeightBrush brush = Brush(kind, 0.3f, 0.3f);
                brush.allInfluences = false;
                CHECK(stroke.Begin(&surface, f.data(), brush, inputs));
                stroke.Dab(poke.data(), poke.size());
                stroke.End();
                CHECK(stroke.Begin(&surface, t, x < 0 ? 1 : 2, brush, inputs));
                stroke.Dab(poke.data(), poke.size());
                CHECK(!protect || stroke.Report().masked > 0);
                stroke.End();
                return f;
            };
            RigExecSkinTable held, open;
            const auto f = play(mask.data(), &held), g = play(nullptr, &open);
            size_t painted = 0;
            for (size_t p = 0; p < f.size(); ++p) {
                painted += f[p] != scene.field[p] ? 1 : 0;
                if (mask[p] > 0.0f)
                    CHECK(f[p] == scene.field[p]);
                // Beside the plane, smoothing reads the other side.
                else if (scene.mesh.points[p][0] > 0.1f)
                    CHECK(Near(f[p], g[p], 1e-6));
                for (int k = 0; k < 5; ++k) {
                    if (mask[p] > 0.0f)
                        CHECK(held.Weight(p, k) == scene.skin.Weight(p, k));
                    else if (scene.mesh.points[p][0] > 0.1f)
                        CHECK(Near(held.Weight(p, k), open.Weight(p, k), 1e-6));
                }
            }
            CHECK(painted > 100);
        }
    });
    // A curve drawn past 1 is held to it, and no pressure changes no row, not
    // even one that does not sum to 1.
    EachBrush([&](Kind kind) {
        RigExecWeightStrokeInputs inputs;
        inputs.sourceSkin = &scene.other;
        RigExecWeightBrush brush = Brush(kind, 0.7f);
        brush.tip.strength = 1.0f;
        brush.tip.curve = {0.0f, 2.0f};
        skin = scene.skin;
        CHECK(stroke.Begin(&surface, &skin, 1, brush, inputs));
        stroke.Dab(kAcross.data(), kAcross.size());
        stroke.End();
        CHECK(RowsSumToOne(skin) && stroke.Report().unnormalized == 0);
        brush.tip.curve.clear();
        brush.tip.pressureToStrength = 1.0f;
        for (bool all : {false, true}) {
            brush.allInfluences = all;
            skin = scene.skin;
            std::vector<float> loose = scene.field;
            for (float &w : skin.weights)
                w *= 0.5f;
            for (float &v : loose)
                v += 1.0f;
            const RigExecSkinTable was = skin;
            const std::vector<float> looseWas = loose;
            auto samples = kAcross;
            for (RigExecSculptSample &s : samples)
                s.pressure = 0.0f;
            inputs.sourceField = scene.source.data();
            CHECK(stroke.Begin(&surface, &skin, 1, brush, inputs));
            stroke.Dab(samples.data(), samples.size());
            stroke.End();
            CHECK(SameTable(skin, was) && stroke.Report().changed == 0);
            CHECK(stroke.Begin(&surface, loose.data(), brush, inputs));
            stroke.Dab(samples.data(), samples.size());
            stroke.End();
            CHECK(SameBits(loose, looseWas));
        }
    });
    RigExecStrokeRecord record, back;
    RigExecWeightStrokeInputs recorded;
    recorded.record = &record;
    CHECK(stroke.Begin(&surface, field.data(), Brush(Kind::Add), recorded));
    auto broken = kAcross;
    broken[2].position[1] = kNaN;
    stroke.Dab(broken.data(), broken.size());
    stroke.End();
    CHECK(record.samples.size() + 1 == broken.size());
    CHECK(RigExecReadStrokeRecord(RigExecWriteStrokeRecord(record), &back));
    const Mesh none;
    RigExecSculptSurface empty(none.Topology(), nullptr);
    CHECK(stroke.Begin(&empty, nullptr, Brush(Kind::Add)));
    CHECK(stroke.Dab(kPoke.data(), 1).indices.empty());
    stroke.End();
}

static void
TestOps()
{
    const Scene scene;
    const RigExecSculptTopology &topology = *scene.topology;
    const auto &rest = scene.mesh.points;
    // Fields.
    std::vector<float> field = scene.field;
    CHECK(RigExecFloodWeights(topology, field.data(),
                              FullBrush(Kind::Replace, 0.25f)));
    CHECK(std::all_of(field.begin(), field.end(),
                      [](float v) { return Near(v, 0.25); }));
    field = scene.field;
    std::vector<float> amounts(field.size(), 0.0f);
    amounts[7] = 1.0f;
    CHECK(RigExecFloodWeights(topology, field.data(),
                              FullBrush(Kind::Replace, 0.25f), amounts.data()));
    CHECK(field[8] == scene.field[8] && Near(field[7], 0.25));
    for (size_t p = 0; p < field.size(); ++p)
        field[p] = rest[p][0] < 0.0f ? 0.2f : 0.8f;
    RigExecMirrorWeights(*scene.mirror, rest.data(),
                         RigExecMirrorSide::PositiveToNegative, field.data());
    CHECK(std::all_of(field.begin(), field.end(),
                      [](float v) { return v == 0.8f; }));
    field[3] = 0.4f;
    field[4] = 0.001f;
    RigExecPruneWeights(field.data(), field.size(), 0.01f);
    CHECK(field[4] == 0.0f && field[3] == 0.4f);
    for (float bad : {kNaN, std::numeric_limits<float>::infinity()}) {
        const std::vector<float> was = field;
        CHECK(!RigExecPruneWeights(field.data(), field.size(), bad));
        CHECK(SameBits(field, was));
    }
    // A map may pair two points of one side; neither copies from the other.
    {
        RigExecSculptMirrorMap map;
        map.partner = {1, 0, 3, 2};
        const RrVec3f places[] = {
            {-0.0005f, 0, 0}, {-0.00001f, 0, 0}, {1, 0, 0}, {-1, 0, 0}};
        std::vector<float> v{0.2f, 0.9f, 1.0f, 0.0f};
        RigExecMirrorWeights(map, places, RigExecMirrorSide::PositiveToNegative,
                             v.data());
        CHECK(v == std::vector<float>({0.2f, 0.9f, 1.0f, 1.0f}));
        RigExecSkinTable t;
        t.influenceCount = 2;
        t.elementSize = 2;
        t.indices = {0, 1, 0, 1, 0, 1, 0, 1};
        t.weights = {0.25f, 0.75f, 0.5f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f};
        CHECK(RigExecMirrorWeights(
            map, places, RigExecMirrorSide::PositiveToNegative, {0, 1}, &t));
        CHECK(t.Weight(0, 0) == 0.25f && t.Weight(1, 0) == 0.5f);
        CHECK(t.Weight(3, 0) == 1.0f);
    }
    RigExecNormalizeWeights(field.data(), field.size());
    CHECK(Near(field[3], 0.5) && field[9] == 1.0f);
    field.assign(field.size(), 0.5f);
    std::vector<int> spikes{kMiddle, kMiddle + 1, kMiddle + 2, kMiddle + kSide};
    for (int p : spikes)
        field[size_t(p)] = 1.0f;
    RigExecHammerWeights(topology, spikes.data(), spikes.size(), field.data());
    CHECK(std::all_of(field.begin(), field.end(),
                      [](float v) { return Near(v, 0.5); }));

    // Tables, one influence locked throughout.
    RigExecSkinTable skin = scene.skin;
    skin.locked = {0, 0, 0, 1, 0};
    const auto kept = [&] {
        for (size_t p = 0; p < skin.PointCount(); ++p)
            if (skin.Weight(p, 3) != scene.skin.Weight(p, 3))
                return false;
        return RowsSumToOne(skin);
    };
    RigExecSkinReport report;
    EachBrush([&](Kind kind) {
        CHECK(RigExecFloodWeights(topology, &skin, 1, Brush(kind, 0.3f),
                                  nullptr, &report));
        CHECK(kept() && report.unnormalized == 0);
        CHECK((report.changed > 0) ==
              (kind != Kind::Gradient && kind != Kind::Clone));
    });
    CHECK(RigExecMirrorWeights(*scene.mirror, rest.data(),
                               RigExecMirrorSide::NegativeToPositive,
                               scene.across, &skin, &report));
    CHECK(kept());
    for (size_t p = 0; p < skin.PointCount(); ++p)
        CHECK(scene.mirror->partner[p] == int(p) ||
              Near(skin.Weight(p, 1),
                   skin.Weight(size_t(scene.mirror->partner[p]), 2)));
    CHECK(RigExecPruneWeights(&skin, 0.1f) && kept());
    for (size_t i = 0; i < skin.weights.size(); ++i)
        CHECK(skin.weights[i] == 0.0f || skin.weights[i] >= 0.1f ||
              skin.indices[i] == 3);
    skin = scene.skin;
    CHECK(RigExecLimitInfluences(&skin, 2, &report));
    CHECK(RowsSumToOne(skin) && report.changed > 0);
    for (size_t p = 0; p < skin.PointCount(); ++p)
        CHECK(std::count_if(skin.weights.begin() + ptrdiff_t(5 * p),
                            skin.weights.begin() + ptrdiff_t(5 * p + 5),
                            [](float w) { return w > 0.0f; }) <= 2);
    CHECK(skin.SetElementSize(2) && RowsSumToOne(skin));
    CHECK(skin.elementSize == 2 && skin.SetElementSize(4));
    CHECK(RowsSumToOne(skin));
    for (float &w : skin.weights)
        w *= 0.5f;
    CHECK(RigExecNormalizeWeights(&skin) && RowsSumToOne(skin));
    for (int p : spikes)
        for (int k = 0; k < 4; ++k) {
            skin.indices[size_t(4 * p + k)] = 4;
            skin.weights[size_t(4 * p + k)] = k ? 0.0f : 1.0f;
        }
    CHECK(RigExecHammerWeights(topology, spikes.data(), spikes.size(), &skin,
                               &report));
    CHECK(RowsSumToOne(skin) && report.changed == spikes.size());
    CHECK(skin.Weight(size_t(kMiddle), 0) > 0.5f);

    // Setting weights: a full row grows, as an editor's table does.
    RigExecSkinTable small;
    small.influenceCount = 3;
    small.elementSize = 1;
    small.indices = {0, 0, 1};
    small.weights = {1.0f, 0.0f, 1.0f};
    const int points[] = {0, 1};
    const float weights[] = {0.25f, 0.5f};
    CHECK(RigExecSetSkinWeights(&small, 2, points, weights, 2));
    CHECK(small.elementSize == 2);
    CHECK(Near(small.Weight(0, 2), 0.25) && Near(small.Weight(0, 0), 0.75));
    // Nothing else to share with: it takes the point whole.
    CHECK(small.Weight(1, 2) == 1.0f && small.Weight(2, 1) == 1.0f);
    CHECK(RigExecSetSkinWeights(&small, 2, points, weights, 1, true, false,
                                &report));
    CHECK(small.elementSize == 2 && report.unnormalized == 0);
    const float half = 0.5f;
    CHECK(RigExecSetSkinWeights(&small, 2, points, &half, 1, true, false,
                                &report));
    CHECK(report.unnormalized == 1 && Near(Sum(small, 0), 1.25));
    // A full row that may not grow drops its smallest; the rest stay.
    RigExecSkinTable full;
    full.influenceCount = 4;
    full.elementSize = 2;
    full.indices = {0, 1};
    full.weights = {0.6f, 0.4f};
    const int first = 0;
    CHECK(RigExecSetSkinWeights(&full, 2, &first, &half, 1, false, false,
                                &report));
    CHECK(full.elementSize == 2 && full.Weight(0, 0) == 0.6f);
    CHECK(full.Weight(0, 2) == 0.5f && full.Weight(0, 1) == 0.0f);
    CHECK(report.unnormalized == 1);
    const int beyond = 3;
    CHECK(!RigExecSetSkinWeights(&small, 2, &beyond, &half, 1));
}

/// A brush smaller than the faces under it paints the nearest corner.
static void
TestTinyBrush()
{
    Scene scene(5, 5);
    for (float &w : scene.skin.weights)
        w += 0.0f; // Not -0, which a rewritten row does not keep.
    const int corner = 2 * 5 + 3, partner = 2 * 5 + 1;
    const RrVec3f near(0.6f, 0.08f, 0);
    const auto samples = StrokeOnGrid(near, near + RrVec3f(0.004f, 0, 0), 2);
    RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
    RigExecWeightStroke stroke;
    std::vector<float> mask(scene.field.size(), 0.0f);
    mask[size_t(corner)] = 1.0f;
    EachBrush([&](Kind kind) {
        for (auto distance :
             {RigExecSculptDistance::Surface, RigExecSculptDistance::Connected,
              RigExecSculptDistance::Volume})
            for (bool mirrored : {false, true})
                for (bool masked : {false, true}) {
                    RigExecWeightBrush brush = Brush(kind, 0.3f, 0.02f);
                    brush.endValue = 0.2f;
                    brush.tip.strength = 1.0f;
                    brush.tip.distance = distance;
                    RigExecWeightStrokeInputs inputs;
                    inputs.sourceField = scene.source.data();
                    inputs.sourceSkin = &scene.other;
                    inputs.mask = masked ? mask.data() : nullptr;
                    if (mirrored) {
                        inputs.mirror = scene.mirror;
                        inputs.mirrorInfluence = &scene.across;
                    }
                    std::vector<int> want;
                    // The mean of one point is itself.
                    if (kind != Kind::Average) {
                        if (mirrored)
                            want.push_back(partner);
                        if (!masked)
                            want.push_back(corner);
                    }
                    const auto changed = [&] {
                        stroke.Dab(samples.data(), samples.size());
                        const auto done = stroke.End();
                        std::vector<int> out(done.indices.begin(),
                                             done.indices.end());
                        std::sort(out.begin(), out.end());
                        return out;
                    };
                    std::vector<float> field;
                    for (size_t p = 0; p < scene.field.size(); ++p)
                        field.push_back(0.5f + 0.3f * Noise(int(p)));
                    CHECK(stroke.Begin(&surface, field.data(), brush, inputs));
                    CHECK(changed() == want);
                    RigExecSkinTable skin = scene.skin;
                    CHECK(stroke.Begin(&surface, &skin, 2, brush, inputs));
                    CHECK(changed() == want);
                    CHECK(RowsSumToOne(skin));
                    // A locked influence keeps its weight here too.
                    skin = scene.skin;
                    skin.locked = {false, false, true, false, false};
                    brush.allInfluences = false;
                    CHECK(stroke.Begin(&surface, &skin, 2, brush, inputs));
                    changed();
                    CHECK(skin.Weight(size_t(corner), 2) ==
                          scene.skin.Weight(size_t(corner), 2));
                }
    });
}

int
main()
{
    TestFields();
    TestEveryBrush();
    TestRowRules();
    TestStrokes();
    TestTinyBrush();
    TestOps();
    std::printf("testRigExecWeightBrushes: %s\n",
                failures ? "FAILED" : "PASSED");
    return failures ? 1 : 0;
}
