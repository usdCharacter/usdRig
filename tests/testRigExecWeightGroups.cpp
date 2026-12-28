// Several influences painted as one: what a lock holds, sums, undo and
// symmetry over random tables.
#include "opAllocationCount.h"
#include "rigExec/api/taskRanges.h"
#include "rigExecMath/strokeRecord.h"
#include "rigExecSculptMeshes.h"

#include <algorithm>
#include <cstdio>
#include <random>

using namespace rigExec;
using namespace rigExecSculptMeshes;
using Kind = RigExecWeightBrushKind;

static int failures = 0;
static int round_ = 0;
#define CHECK(x)                                                               \
    do {                                                                       \
        if (!(x)) {                                                            \
            if (++failures <= 40)                                              \
                std::printf("FAILED line %d (round %d): %s\n", __LINE__,       \
                            round_, #x);                                       \
        }                                                                      \
    } while (0)

static bool
Near(double a, double b, double within = 1e-5)
{
    return std::abs(a - b) <= within;
}

static const int kSide = 21;
static const int kInfluences = 9;
/// 0 is its own partner, 8 has none.
static const std::vector<int> kAcross{0, 2, 1, 4, 3, 6, 5, 7, -1};

struct Random {
    std::mt19937 made{11};

    int Below(int n)
    {
        return int(made() % uint32_t(n));
    }
    float Unit()
    {
        return float(Below(100001)) / 100000.0f;
    }
    RigExecSkinTable Table(size_t points, int elementSize)
    {
        RigExecSkinTable skin;
        skin.influenceCount = kInfluences;
        skin.elementSize = elementSize;
        for (size_t p = 0; p < points; ++p) {
            const int first = Below(kInfluences);
            const size_t row = skin.weights.size();
            float sum = 0.0f;
            for (int k = 0; k < elementSize; ++k) {
                const float w = k > 0 && Below(3) == 0 ? 0.0f : 0.01f + Unit();
                skin.indices.push_back((first + k) % kInfluences);
                skin.weights.push_back(w);
                sum += w;
            }
            for (int k = 0; k < elementSize; ++k)
                skin.weights[row + size_t(k)] /= sum;
        }
        return skin;
    }
    std::vector<int> Group()
    {
        std::vector<int> group;
        for (int k = 1 + Below(5); k > 0; --k)
            group.push_back(Below(kInfluences));
        return group;
    }
    void Lock(RigExecSkinTable *skin)
    {
        skin->locked.assign(kInfluences, 0);
        for (uint8_t &lock : skin->locked)
            lock = Below(4) == 0 ? 1 : 0;
    }
};

static bool
Holds(const std::vector<int> &group, int influence)
{
    return std::find(group.begin(), group.end(), influence) != group.end();
}
static double
Total(const RigExecSkinTable &skin, size_t p, const std::vector<int> &group)
{
    double sum = 0.0;
    for (int k = 0; k < skin.influenceCount; ++k)
        sum += Holds(group, k) ? double(skin.Weight(p, k)) : 0.0;
    return sum;
}
static bool
SameTable(const RigExecSkinTable &a, const RigExecSkinTable &b)
{
    return a.elementSize == b.elementSize && SameBits(a.indices, b.indices) &&
           SameBits(a.weights, b.weights);
}
/// Sums of 1, nothing negative, and locks kept to the bit.
static void
CheckRules(const RigExecSkinTable &was, const RigExecSkinTable &now)
{
    CHECK(now.IsValid() && now.elementSize == was.elementSize);
    for (size_t p = 0; p < now.PointCount(); ++p) {
        double sum = 0.0;
        for (int k = 0; k < now.elementSize; ++k) {
            const float w =
                now.weights[p * size_t(now.elementSize) + size_t(k)];
            CHECK(w >= 0.0f && w <= 1.0f + 1e-6f);
            sum += double(w);
        }
        CHECK(Near(sum, 1.0));
        for (int k = 0; k < now.influenceCount; ++k)
            CHECK(!was.IsLocked(k) || now.Weight(p, k) == was.Weight(p, k));
    }
}

/// Puts the rows \p change says were there back in \p skin.
template <class Indices, class Skin, class Weights>
static void
PutBack(const Indices &points, const Skin &indices, const Weights &weights,
        RigExecSkinTable *skin)
{
    const size_t size = size_t(skin->elementSize);
    CHECK(indices.size() == points.size() * size &&
          weights.size() == indices.size());
    for (size_t i = 0; i < points.size(); ++i) {
        std::copy_n(indices.data() + i * size, size,
                    skin->indices.begin() +
                        ptrdiff_t(size_t(points[i]) * size));
        std::copy_n(weights.data() + i * size, size,
                    skin->weights.begin() +
                        ptrdiff_t(size_t(points[i]) * size));
    }
}

static RigExecWeightBrush
Brush(Kind kind, float value, float radius, float strength = 1.0f)
{
    RigExecWeightBrush brush;
    brush.kind = kind;
    brush.value = value;
    brush.tip.radius = radius;
    brush.tip.strength = strength;
    return brush;
}
/// Every point at full strength.
static RigExecWeightBrush
Everywhere(Kind kind, float value)
{
    RigExecWeightBrush brush = Brush(kind, value, 10.0f);
    brush.tip.profile = RigExecFalloffProfile::Constant;
    brush.allInfluences = false;
    return brush;
}
static const std::vector<RigExecSculptSample> kPoke =
    StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 1);

static void
TestStrokes()
{
    const Mesh mesh = MakeGrid(kSide);
    const auto topology = mesh.Topology();
    const auto mirror =
        RigExecSculptMirrorMap::Build(mesh.points.data(), mesh.points.size());
    const size_t count = mesh.points.size();
    RigExecSculptSurface surface(topology, mesh.points.data());
    RigExecWeightStroke stroke, single;
    Random random;
    for (round_ = 0; round_ < 1500; ++round_) {
        RigExecSkinTable skin = random.Table(count, 1 + random.Below(7));
        if (random.Below(2))
            random.Lock(&skin);
        const RigExecSkinTable was = skin;
        const RigExecSkinTable source =
            random.Table(count, 1 + random.Below(4));
        RigExecWeightBrush brush =
            Brush(Kind(round_ % kRigExecWeightBrushKindCount), random.Unit(),
                  0.1f + 0.6f * random.Unit(), random.Unit());
        brush.endValue = random.Unit();
        brush.accumulate = random.Below(2) != 0;
        brush.allInfluences = random.Below(2) != 0;
        brush.tip.invert = random.Below(4) == 0;
        RigExecWeightStrokeInputs inputs;
        inputs.sourceSkin = &source;
        RigExecStrokeRecord record, read;
        inputs.record = &record;
        if (random.Below(2)) {
            inputs.mirror = mirror;
            inputs.mirrorInfluence = &kAcross;
        }
        std::vector<int> group = random.Group();
        if (inputs.mirror && !Holds(group, 0))
            group.push_back(0);
        const RrVec3f from(random.Unit() - 0.5f, random.Unit() - 0.5f, 0);
        const auto samples =
            StrokeOnGrid(from, from + RrVec3f(0.3f, 0.1f, 0), 4);
        CHECK(stroke.Begin(&surface, &skin, group, brush, inputs));
        for (const RigExecSculptSample &sample : samples)
            stroke.Dab(sample);
        CheckRules(was, skin);
        const RigExecSkinTable done = skin;
        const RigExecWeightChange change = stroke.End();
        CHECK(stroke.Report().changed == change.indices.size());
        CHECK(stroke.Report().unnormalized == 0);
        PutBack(change.indices, change.oldSkinIndices, change.oldWeights,
                &skin);
        CHECK(SameTable(skin, was));

        // The record plays again to the same bits, through text too.
        CHECK(RigExecReadStrokeRecord(RigExecWriteStrokeRecord(record), &read));
        CHECK(read.influences == record.influences &&
              read.influence == group[0]);
        inputs.record = nullptr;
        CHECK(RigExecReplayStroke(read, &stroke, &surface, &skin, inputs));
        CHECK(SameTable(skin, done));
        stroke.Cancel();
        CHECK(SameTable(skin, was));

        // One influence is one, whichever way it is given.
        RigExecSkinTable other = was;
        CHECK(stroke.Begin(&surface, &skin, std::vector<int>{0, 0}, brush,
                           inputs) &&
              single.Begin(&surface, &other, 0, brush, inputs));
        stroke.Dab(samples.data(), samples.size());
        single.Dab(samples.data(), samples.size());
        stroke.End();
        single.End();
        CHECK(SameTable(skin, other));
    }
    round_ = 0;
}

/// The total moves as one influence's weight would, and is shared as it was.
static void
TestShares()
{
    const Mesh mesh = MakeGrid(kSide);
    const auto topology = mesh.Topology();
    RigExecSculptSurface surface(topology, mesh.points.data());
    RigExecWeightStroke stroke;
    Random random;
    size_t judged = 0, entered = 0;
    for (round_ = 0; round_ < 400; ++round_) {
        const RigExecSkinTable was = [&] {
            RigExecSkinTable made =
                random.Table(mesh.points.size(), kInfluences);
            // A run of points where the first influences have nothing.
            for (size_t p = 0; p < 40; ++p)
                for (int k = 0; k < kInfluences; ++k) {
                    const size_t slot = p * size_t(kInfluences) + size_t(k);
                    made.indices[slot] = k;
                    made.weights[slot] = k == 7 ? 0.25f : k == 8 ? 0.75f : 0.0f;
                }
            if (random.Below(2))
                random.Lock(&made);
            return made;
        }();
        RigExecSkinTable skin = was;
        std::vector<int> group = random.Group();
        const Kind kinds[] = {Kind::Add, Kind::Subtract, Kind::Replace,
                              Kind::Scale};
        const Kind kind = kinds[round_ % 4];
        const float value = random.Unit();
        CHECK(stroke.Begin(&surface, &skin, group, Everywhere(kind, value)));
        stroke.Dab(kPoke.data(), 1);
        stroke.End();
        for (size_t p = 0; p < skin.PointCount(); ++p) {
            const double before = Total(was, p, group);
            double free = 0.0, held = 0.0, outside = 0.0, locked = 0.0;
            int open = 0;
            for (int k = 0; k < kInfluences; ++k) {
                const double w = double(was.Weight(p, k));
                locked += was.IsLocked(k) ? w : 0.0;
                if (!Holds(group, k)) {
                    outside += was.IsLocked(k) ? 0.0 : w;
                } else if (was.IsLocked(k)) {
                    held += w;
                } else {
                    free += w;
                    ++open;
                }
            }
            double want = kind == Kind::Add        ? before + double(value)
                          : kind == Kind::Subtract ? before - double(value)
                          : kind == Kind::Replace  ? double(value)
                                                   : before * double(value);
            // What the locks and the lack of others leave possible.
            want = std::min(std::max(want, held), 1.0 - (locked - held));
            if (open == 0 || (free == 0.0 && !(want > held + 1e-9)))
                want = before;
            else if (!(outside > 1e-5))
                want = held + 1.0 - locked;
            CHECK(Near(Total(skin, p, group), want, 2e-5));
            ++judged;
            const double now = Total(skin, p, group) - held;
            for (int k = 0; k < kInfluences; ++k) {
                if (!Holds(group, k) || was.IsLocked(k))
                    continue;
                const double share = free > 0.0
                                         ? double(was.Weight(p, k)) / free
                                         : 1.0 / double(open);
                CHECK(Near(skin.Weight(p, k), share * now, 2e-5));
                entered += free == 0.0 && now > 0.0 ? 1 : 0;
            }
        }
    }
    round_ = 0;
    CHECK(judged > 100000 && entered > 1000);

    // Too few pairs: the first of the group get in, and the total holds.
    RigExecSkinTable full;
    full.influenceCount = 6;
    full.elementSize = 4;
    for (size_t p = 0; p < mesh.points.size(); ++p) {
        full.indices.insert(full.indices.end(), {4, 5, 0, 0});
        full.weights.insert(full.weights.end(), {0.5f, 0.5f, 0.0f, 0.0f});
    }
    CHECK(stroke.Begin(&surface, &full, std::vector<int>{3, 1, 2},
                       Everywhere(Kind::Replace, 0.6f)));
    stroke.Dab(kPoke.data(), 1);
    stroke.End();
    for (int k : {1, 3})
        CHECK(Near(full.Weight(0, k), 0.3));
    CHECK(full.Weight(0, 2) == 0.0f && Near(full.Weight(0, 4), 0.2));
    // Taking the whole row, the pairs of the others are free too.
    for (size_t p = 0; p < mesh.points.size(); ++p) {
        std::copy_n(std::vector<int>{4, 5, 0, 0}.begin(), 4,
                    full.indices.begin() + ptrdiff_t(p * 4));
        std::copy_n(std::vector<float>{0.5f, 0.5f, 0.0f, 0.0f}.begin(), 4,
                    full.weights.begin() + ptrdiff_t(p * 4));
    }
    RigExecSkinTable halves = full;
    CHECK(stroke.Begin(&surface, &full, std::vector<int>{3, 1, 2, 0},
                       Everywhere(Kind::Replace, 1.0f)));
    stroke.Dab(kPoke.data(), 1);
    stroke.End();
    for (int k : {0, 1, 2, 3})
        CHECK(Near(full.Weight(0, k), 0.25));
    // Two sides that do not both fit get half of the pairs each.
    const std::vector<int> across{2, 3, 0, 1, 4, 5};
    RigExecWeightStrokeInputs inputs;
    inputs.mirror =
        RigExecSculptMirrorMap::Build(mesh.points.data(), mesh.points.size());
    inputs.mirrorInfluence = &across;
    CHECK(stroke.Begin(&surface, &halves, std::vector<int>{0, 1},
                       Everywhere(Kind::Replace, 0.3f), inputs));
    stroke.Dab(kPoke.data(), 1);
    stroke.End();
    for (int k : {0, 2})
        CHECK(Near(halves.Weight(0, k), 0.3));
}

/// \p skin, made the same on both sides of the plane.
static void
MakeSymmetric(const RigExecSculptMirrorMap &mirror, RigExecSkinTable *skin)
{
    const size_t size = size_t(skin->elementSize);
    for (size_t p = 0; p < skin->PointCount(); ++p) {
        const size_t q = size_t(mirror.partner[p]);
        for (size_t k = 0; k < size; ++k) {
            int &index = skin->indices[p * size + k];
            index = int(k);
            if (k == 8)
                skin->weights[p * size + k] = 0.0f;
        }
        float *const mine = skin->weights.data() + p * size;
        if (q < p) {
            for (size_t k = 0; k < 8; ++k)
                mine[size_t(kAcross[k])] = skin->weights[q * size + k];
            continue;
        }
        if (q == p)
            for (size_t k = 0; k < 8; ++k)
                mine[size_t(kAcross[k])] = mine[k];
        float sum = 0.0f;
        for (size_t k = 0; k < 8; ++k)
            sum += mine[k];
        for (size_t k = 0; k < 8; ++k)
            mine[k] = sum > 0.0f ? mine[k] / sum : k == 0 ? 1.0f : 0.0f;
    }
}
static void
CheckSymmetric(const RigExecSculptMirrorMap &mirror,
               const RigExecSkinTable &skin)
{
    for (size_t p = 0; p < skin.PointCount(); ++p)
        for (int k = 0; k < 8; ++k)
            CHECK(
                Near(skin.Weight(p, k),
                     skin.Weight(size_t(mirror.partner[p]), kAcross[size_t(k)]),
                     3e-5));
}

static void
TestSymmetry()
{
    const Mesh mesh = MakeGrid(kSide);
    const auto topology = mesh.Topology();
    const auto mirror =
        RigExecSculptMirrorMap::Build(mesh.points.data(), mesh.points.size());
    RigExecSculptSurface surface(topology, mesh.points.data());
    RigExecWeightStroke stroke;
    RigExecWeightStrokeInputs inputs;
    inputs.mirror = mirror;
    inputs.mirrorInfluence = &kAcross;
    Random random;
    size_t changed = 0;
    for (round_ = 0; round_ < 600; ++round_) {
        RigExecSkinTable skin = random.Table(mesh.points.size(), kInfluences);
        MakeSymmetric(*mirror, &skin);
        std::vector<int> group;
        for (int k = 1 + random.Below(4); k > 0; --k)
            group.push_back(random.Below(8));
        const Kind kind = Kind(round_ % (kRigExecWeightBrushKindCount - 1));
        RigExecWeightBrush brush = Brush(kind, random.Unit(), 0.5f, 0.7f);
        brush.allInfluences = false;
        CHECK(stroke.Begin(&surface, &skin, group, brush, inputs));
        const RrVec3f from(0.6f * random.Unit() - 0.3f, 0, 0);
        for (const RigExecSculptSample &sample :
             StrokeOnGrid(from, from + RrVec3f(0.2f, 0.1f, 0), 3))
            stroke.Dab(sample);
        changed += stroke.End().indices.size();
        CheckSymmetric(*mirror, skin);
    }
    round_ = 0;
    CHECK(changed > 10000);

    // A member without a partner paints its own side only.
    RigExecSkinTable skin = random.Table(mesh.points.size(), kInfluences);
    const RigExecSkinTable was = skin;
    std::string error;
    CHECK(!stroke.Begin(&surface, &skin, std::vector<int>{8},
                        Brush(Kind::Add, 1, 0.2f), inputs, &error));
    CHECK(!error.empty());
    CHECK(stroke.Begin(&surface, &skin, std::vector<int>{8, 1},
                       Brush(Kind::Add, 1, 0.2f), inputs));
    stroke.Dab(StrokeOnGrid(RrVec3f(0.5f, 0, 0), RrVec3f(0.5f, 0, 0), 1)[0]);
    stroke.End();
    for (size_t p = 0; p < skin.PointCount(); ++p)
        if (mesh.points[p][0] < 0.0f)
            CHECK(skin.Weight(p, 8) <= was.Weight(p, 8) + 1e-6f);

    CHECK(!stroke.Begin(&surface, &skin, std::vector<int>{}, {}));
    CHECK(!stroke.Begin(&surface, &skin, std::vector<int>{1, 9}, {}));
    CHECK(!stroke.Begin(&surface, &skin, std::vector<int>{1, -1}, {}));
}

/// The same to the bit on any threads, and warm it allocates nothing.
static void
TestThreads()
{
    const Mesh mesh = MakeGrid(129);
    const auto topology = mesh.Topology();
    const auto mirror =
        RigExecSculptMirrorMap::Build(mesh.points.data(), mesh.points.size());
    const auto tasks = RigExecCreateThreadTaskSystem(8);
    std::atomic<size_t> splits{0};
    Random random;
    const RigExecSkinTable was = random.Table(mesh.points.size(), 6);
    RigExecWeightStrokeInputs inputs;
    inputs.sourceSkin = &was;
    inputs.mirror = mirror;
    inputs.mirrorInfluence = &kAcross;
    const std::vector<int> group{1, 0, 2, 5, 8};
    const auto samples = StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0.1f, 0, 0), 3);
    RigExecWeightStroke stroke;
    for (int k = 0; k < kRigExecWeightBrushKindCount; ++k) {
        round_ = k;
        RigExecWeightBrush brush = Brush(Kind(k), 0.5f, 0.6f);
        brush.allInfluences = false;
        RigExecSkinTable one = was, many = was;
        RigExecSculptSurface alone(topology, mesh.points.data());
        RigExecSculptSurface shared(
            topology, mesh.points.data(),
            CountSplits(RigExecMakeRangeRunner(tasks.get(), 4), &splits));
        splits = 0;
        const auto play = [&](RigExecSculptSurface *surface,
                              RigExecSkinTable *skin, bool keep) {
            CHECK(stroke.Begin(surface, skin, group, brush, inputs));
            for (const RigExecSculptSample &sample : samples)
                stroke.Dab(sample);
            keep ? stroke.End() : stroke.Cancel();
        };
        for (int i = 0; i < 40; ++i)
            play(&shared, &many, false);
        CHECK(SameTable(many, was));
        CHECK(opAllocationCount::AtMost(
            opAllocationCount::Count([&] { play(&shared, &many, false); }), 4));
        play(&alone, &one, true);
        play(&shared, &many, true);
        CHECK(splits > 0 && SameTable(one, many));
    }
    round_ = 0;
}

int
main()
{
    TestStrokes();
    TestShares();
    TestSymmetry();
    TestThreads();
    std::printf("testRigExecWeightGroups: %s\n",
                failures ? "FAILED" : "PASSED");
    return failures ? 1 : 0;
}
