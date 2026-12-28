// Point brushes: what each promises, and what every stroke promises whatever
// its brush: symmetry, event-rate and thread independence, a true cancel, a
// replay to the same bits, and no allocation once warm.
#include "opAllocationCount.h"
#include "rigExec/api/taskRanges.h"
#include "rigExecMath/pointStroke.h"
#include "rigExecMath/strokeRecord.h"
#include "rigExecSculptMeshes.h"

#include <cstdio>
#include <functional>
#include <limits>
#include <set>

using namespace rigExec;
using namespace rigExecSculptMeshes;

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

static std::vector<RrVec3f>
PointsOf(const RigExecSculptSurface &surface)
{
    return {surface.Points(), surface.Points() + surface.PointCount()};
}
static float
Furthest(const std::vector<RrVec3f> &a, const std::vector<RrVec3f> &b)
{
    float most = 0.0f;
    for (size_t i = 0; i < a.size(); ++i)
        most = std::max(most, (a[i] - b[i]).GetLength());
    return most;
}
template <class Body>
static void
EachBrush(const Body &body)
{
    for (int k = 0; k < kRigExecPointBrushKindCount; ++k) {
        const RigExecPointBrushKind kind = RigExecPointBrushKind(k);
        context = RigExecGetPointBrushInfo(kind).name;
        body(kind);
    }
    context = "";
}

/// A sphere with relief, its smooth base, and a source to clone.
struct Scene {
    Mesh mesh;
    std::vector<RrVec3f> base, source;
    std::vector<float> mask;
    RigExecSculptTopology::Ptr topology;
    RigExecSculptMirrorMap::Ptr mirror;

    explicit Scene(int side = 24)
        : mesh(MakeSphere(side)), base(mesh.points), source(mesh.points),
          topology(mesh.Topology())
    {
        for (size_t i = 0; i < base.size(); ++i) {
            const RrVec3f &p = base[i];
            // Even in x, so the relief is symmetric too.
            const float bump =
                0.02f * std::sin(9.0f * p[1]) * std::cos(7.0f * p[0] * p[0]);
            mesh.points[i] = p * (1.0f + bump);
            source[i] = p * 1.1f;
            mask.push_back(0.3f + 0.3f * p[1]);
        }
        mirror = RigExecSculptMirrorMap::Build(base.data(), base.size());
    }
    RigExecPointStrokeInputs Inputs(bool symmetric = false) const
    {
        RigExecPointStrokeInputs inputs;
        inputs.base = base.data();
        inputs.source = source.data();
        if (symmetric)
            inputs.mirror = mirror;
        return inputs;
    }
};

static void
TestTopology()
{
    std::string error;
    const int bad[] = {0, 1, 7}, three = 3, minus = -1;
    CHECK(!RigExecSculptTopology::Create(3, &three, 1, bad, 3, &error));
    CHECK(!error.empty());
    CHECK(!RigExecSculptTopology::Create(3, &minus, 1, bad, 3));
    CHECK(!RigExecSculptTopology::Create(3, &three, 1, bad, 2));
    const auto topology = MakeGrid(4).Topology();
    const auto ring = topology->Neighbors(5);
    const std::vector<int> want{1, 4, 6, 9};
    CHECK(std::vector<int>(ring.begin(), ring.end()) == want);
    CHECK(topology->Faces(5).size() == 4);
    CHECK(topology->IsBoundary(0) && !topology->IsBoundary(5));
    CHECK(topology->IsBoundaryEdge(0, 1) && !topology->IsBoundaryEdge(1, 5));
    const auto sphere = MakeSphere(4);
    CHECK(sphere.points.size() == 6 * 16 + 2);
    CHECK(sphere.Topology()->Neighbors(0).size() == 3);
}

static void
TestIndex()
{
    Scene scene;
    RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
    const auto agree = [&] {
        for (int i = 0; i < 40; ++i) {
            const RrVec3f center(Noise(i), Noise(i + 100), Noise(i + 200));
            const float radius = 0.1f + 0.4f * std::abs(Noise(i + 300));
            std::vector<int> found;
            surface.PointsInRadius(center, radius, &found);
            const std::set<int> once(found.begin(), found.end());
            CHECK(once.size() == found.size());
            size_t want = 0;
            for (size_t p = 0; p < surface.PointCount(); ++p)
                if ((surface.Points()[p] - center).GetLengthSq() <=
                    radius * radius) {
                    ++want;
                    CHECK(once.count(int(p)));
                }
            CHECK(want == found.size());
            // A ray toward the middle always meets the closed surface.
            RigExecSculptRay ray;
            ray.origin = center * (3.0f / center.GetLength());
            ray.direction = -center;
            const RigExecSculptHit hit = surface.Raycast(ray);
            CHECK(hit && hit.distance > 1.8f && hit.distance < 2.1f);
            CHECK(hit.normal * ray.direction < 0.0f);
        }
    };
    agree();
    // The index follows points that move, far beyond where they were.
    std::vector<int> moved;
    std::vector<RrVec3f> to;
    for (int p = 0; p < int(surface.PointCount()); p += 3) {
        moved.push_back(p);
        to.push_back(surface.Points()[p] * 1.02f);
    }
    surface.MovePoints(moved.data(), to.data(), moved.size());
    agree();
    surface.Rebuild();
    agree();

    // Along the flat surface the distance is the straight one.
    const Mesh grid = MakeGrid(41);
    RigExecSculptSurface flat(grid.Topology(), grid.points.data());
    std::vector<int> points;
    std::vector<float> distances;
    flat.PointsAlong(RrVec3f(0, 0, 0), -1, 0.7f, &points, &distances);
    CHECK(points.size() > 500);
    float off = 0.0f;
    for (size_t i = 0; i < points.size(); ++i)
        off =
            std::max(off, std::abs(grid.points[size_t(points[i])].GetLength() -
                                   distances[i]));
    if (off > 1e-3f)
        std::printf("surface distance is off by %g\n", double(off));
    CHECK(off < 1e-3f);
    const int source = 0;
    flat.PointsAlong(&source, 1, 0.5f, &points, &distances);
    CHECK(!points.empty() && points[0] == 0 && distances[0] == 0.0f);
}

static void
TestMirrorMap()
{
    // Columns closer together than the default tolerance.
    const int side = 1201;
    Mesh strip;
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < side; ++i)
            strip.points.push_back(RrVec3f(
                float(2 * i - (side - 1)) / float(side - 1), 0.1f * j, 0));
    const auto map =
        RigExecSculptMirrorMap::Build(strip.points.data(), strip.points.size());
    CHECK(map->seamCount == 2 && map->unmatchedCount == 0);
    for (int i = 0; i < side; ++i)
        CHECK(map->partner[size_t(i)] == side - 1 - i);
    // Off centre: the plane through the middle pairs what the origin cannot.
    for (RrVec3f &p : strip.points)
        p[0] += 5.0f;
    CHECK(
        RigExecSculptMirrorMap::Build(strip.points.data(), strip.points.size())
            ->unmatchedCount == strip.points.size());
    const auto centred = RigExecSculptMirrorMap::BuildCentred(
        strip.points.data(), strip.points.size());
    CHECK(centred->unmatchedCount == 0 && centred->plane == 5.0f);
    CHECK(!RigExecSculptMirrorMap::Build(nullptr, 0, 3));
    // Points stacked in one place pair in order, in no time to speak of.
    std::vector<RrVec3f> stacked;
    const int deep = 20000;
    for (int i = 0; i < 2 * deep + 1; ++i)
        stacked.push_back(RrVec3f(i < deep ? 1.0f : -1.0f, 0, 0));
    for (int i = 0; i < 3; ++i)
        stacked.push_back(RrVec3f(i ? 0.0f : -0.0f, 1, 0));
    const auto pairs =
        RigExecSculptMirrorMap::Build(stacked.data(), stacked.size());
    for (int i = 0; i < deep; ++i)
        CHECK(pairs->partner[size_t(i)] == deep + i &&
              pairs->partner[size_t(deep + i)] == i);
    CHECK(pairs->partner[size_t(2 * deep)] == -1);
    CHECK(pairs->unmatchedCount == 1 && pairs->seamCount == 3);
    // Two points beside the plane on one side are not each other's image.
    const RrVec3f beside[] = {
        {-0.0005f, 0, 0}, {-0.00001f, 0, 0}, {1, 0, 0}, {-1, 0, 0}};
    const auto near = RigExecSculptMirrorMap::Build(beside, 4);
    CHECK(near->partner == std::vector<int>({0, 1, 3, 2}));
}

static void
TestInfluencePairs()
{
    struct Joint {
        const char *name;
        RrVec3f at;
        int partner;
    };
    const auto check = [](const char *what, const std::vector<Joint> &joints,
                          float plane = 0.0f, float tolerance = 0.0f) {
        std::vector<RrVec3f> at;
        std::vector<std::string> names;
        std::vector<int> want;
        for (const Joint &j : joints) {
            at.push_back(j.at + RrVec3f(plane, 0, 0));
            names.push_back(j.name);
            want.push_back(j.partner);
        }
        RigExecInfluencePairs pairs;
        CHECK(RigExecPairInfluences(at.data(), names.data(), at.size(), &pairs,
                                    0, plane, tolerance));
        size_t central = 0, alone = 0;
        for (size_t i = 0; i < at.size(); ++i) {
            if (pairs.partner[i] != want[i])
                std::printf("%s: %s has %d\n", what, names[i].c_str(),
                            pairs.partner[i]);
            central += want[i] == int(i) ? 1 : 0;
            alone += want[i] < 0 ? 1 : 0;
        }
        CHECK(pairs.partner == want);
        CHECK(pairs.centralCount == central && pairs.unmatchedCount == alone);
    };
    const RrVec3f l(5, 10, 0), r(-5, 10, 0), top(0, 20, 0), root(0, 0, 0);
    check("twists", {{"root", root, 0},
                     {"arm_l_def", l, 4},
                     {"arm_l_twist_def", l, 5},
                     {"arm_l_swing_def", l, 6},
                     {"arm_r_def", r, 1},
                     {"arm_r_twist_def", r, 2},
                     {"arm_r_swing_def", r, 3},
                     {"head", top, 7}});
    check("markers", {{"L_arm", l, 1},
                      {"R_arm", r, 0},
                      {"armLeft", l, 3},
                      {"armRight", r, 2},
                      {"root/left_hip/left_leg", l, 5},
                      {"root/right_hip/right_leg", r, 4},
                      {"top", top, 6}});
    // Central joints in one place, some to a hair beside the plane; two sided
    // ones there are still each other's.
    check("central", {{"spine", root, 0},
                      {"spine_def", RrVec3f(1e-6f, 0, 0), 1},
                      {"spine_twist", RrVec3f(-1e-6f, 0, 0), 2},
                      {"jaw_l", top, 4},
                      {"jaw_r", top, 3},
                      {"tail_l", top, 5}});
    check("extra", {{"arm_l", l, 1},
                    {"arm_r", r, 0},
                    {"pouch_l", RrVec3f(3, 5, 0), -1},
                    {"root", root, 3}});
    // Position alone is enough, whatever the names; not so in a shared place.
    check("one-sided", {{"arm_l", l, 1}, {"arm", r, 0}, {"tail_l", top, 2}});
    check("shared", {{"arm_l", l, 2},
                     {"cuff_l", l, -1},
                     {"arm_r", r, 0},
                     {"cuff", r, -1},
                     {"top", top, 4}});
    check("ties", {{"a", l, -1}, {"b", l, -1}, {"c", r, -1}, {"d", r, -1}});
    check("same names", {{"arm_l", l, -1}, {"arm_l", l, -1}, {"arm_r", r, -1}});
    // A namesake elsewhere is none; nor is one on the same side.
    check("elsewhere", {{"arm_l", l, -1},
                        {"arm_r", RrVec3f(-5, 12, 0), -1},
                        {"leg_l", RrVec3f(4, 2, 0), -1},
                        {"leg_r", RrVec3f(4, 2, 0), -1},
                        {"near_l", RrVec3f(0.004f, 5, 0), 4},
                        {"near_r", RrVec3f(0.004f, 5, 0), 5},
                        {"top", top, 6}});
    // A slightly uneven skeleton, off the origin, and one too uneven unless
    // the tolerance says otherwise.
    const std::vector<Joint> uneven{
        {"arm_l", l, 2},
        {"arm_l_twist", l, 3},
        {"arm_r", r + RrVec3f(0.006f, 0.004f, 0), 0},
        {"arm_r_twist", r + RrVec3f(0, 0.005f, 0), 1},
        {"hand_l", l + RrVec3f(2, 0, 0), 5},
        {"hand_r", r - RrVec3f(2.01f, 0, 0), 4},
        {"root", RrVec3f(0.005f, 0, 0), 6},
        {"top", top, 7}};
    check("uneven", uneven, 3.0f);
    const std::vector<Joint> loose{{"arm_l", l, 1},
                                   {"arm_r", r + RrVec3f(0.5f, 0, 0), 0},
                                   {"top", top, 2}};
    check("loose", loose, 0.0f, 0.05f);
    auto tight = loose;
    tight[0].partner = tight[1].partner = -1;
    check("tight", tight);
    check("broken", {{"arm_l", l, -1}, {"arm_r", RrVec3f(kNaN, 0, 0), -1}});
    check("none", {});
    RigExecInfluencePairs pairs;
    const RrVec3f two[] = {l, r};
    CHECK(RigExecPairInfluences(two, nullptr, 2, &pairs));
    CHECK(pairs.partner == std::vector<int>({1, 0}));
    CHECK(RigExecPairInfluences(nullptr, nullptr, 0, &pairs));
    CHECK(!RigExecPairInfluences(two, nullptr, 2, &pairs, 3));
    CHECK(!RigExecPairInfluences(two, nullptr, 2, &pairs, 0, kNaN));
}

static void
TestQueries()
{
    // A ray along an axis, however its zeros are signed, down the columns.
    const Mesh grid = MakeGrid(41);
    const RigExecSculptSurface surface(grid.Topology(), grid.points.data());
    for (float zero : {0.0f, -0.0f})
        for (int i = 0; i < 41; ++i)
            for (int axis : {0, 1}) {
                RigExecSculptRay ray;
                ray.origin = RrVec3f(0.012f, 0.012f, 5);
                ray.origin[axis] = grid.points[size_t(i)][0];
                ray.direction = RrVec3f(zero, zero, -1);
                CHECK(surface.Raycast(ray));
                ray.origin[axis] += 3.0f;
                CHECK(!surface.Raycast(ray));
            }
    // A face without area still has a nearest place.
    for (const std::vector<int> &order :
         {std::vector<int>{0, 1, 2}, {0, 2, 1}, {2, 0, 1}, {1, 1, 2}}) {
        Mesh line;
        line.points = {{0, 0, 0}, {1, 0, 0}, {5, 0, 0}};
        line.Face({order[0], order[1], order[2]});
        const RigExecSculptSurface thin(line.Topology(), line.points.data());
        const auto hit = thin.ClosestPoint(RrVec3f(4, 1, 0));
        CHECK(hit && hit.position == RrVec3f(4, 0, 0));
        CHECK(std::abs(hit.distance - 1.0f) < 1e-6f);
    }
}

/// What every brush promises: a change list that is the whole change, deltas
/// that add up, a report that counts them, and a cancel that leaves no trace.
static void
TestEveryBrush()
{
    const Scene scene;
    RigExecPointStroke stroke;
    const auto samples =
        StrokeOnSphere(RrVec3f(0.5f, 0.1f, 1), RrVec3f(0.1f, 0.5f, 1), 9);
    EachBrush([&](RigExecPointBrushKind kind) {
        RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
        surface.SetMask(scene.mask.data());
        const RigExecPointBrushInfo &info = RigExecGetPointBrushInfo(kind);
        const RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.35f);
        const std::vector<RrVec3f> start = PointsOf(surface);
        const std::vector<float> startMask = surface.Mask();
        std::vector<RrVec3f> follow = start;
        std::vector<float> followMask = startMask;
        std::string error;
        CHECK(stroke.Begin(&surface, brush, scene.Inputs(), &error));
        CHECK(!stroke.Begin(&surface, brush, scene.Inputs()));
        const auto apply = [&](const RigExecSculptChange &change) {
            CHECK(info.paintsMask ? change.points.empty()
                                  : change.mask.empty());
            for (size_t i = 0; i < change.indices.size(); ++i) {
                const size_t p = size_t(change.indices[i]);
                if (info.paintsMask)
                    followMask[p] = change.mask[i];
                else
                    follow[p] = change.points[i];
            }
        };
        for (const RigExecSculptSample &s : samples) {
            apply(stroke.Dab(s));
            CHECK(SameBits(follow, PointsOf(surface)));
            CHECK(SameBits(followMask, surface.Mask()));
        }
        const RigExecStrokeReport during = stroke.Report();
        CHECK(during.changed > 0 && during.reached >= during.changed);
        CHECK(during.dabs > 0 && during.seconds > 0.0);
        CHECK(info.paintsMask ? during.masked == 0 : during.masked > 0);
        const RigExecSculptDeltas deltas = stroke.End();
        CHECK(!stroke.IsActive() && deltas.indices.size() > 0);
        CHECK(stroke.Report().changed == deltas.indices.size());
        std::vector<RrVec3f> sum = start;
        std::vector<char> listed(start.size(), 0);
        for (size_t i = 0; i < deltas.indices.size(); ++i) {
            const size_t p = size_t(deltas.indices[i]);
            CHECK(i == 0 || deltas.indices[i - 1] < deltas.indices[i]);
            listed[p] = 1;
            if (info.paintsMask)
                CHECK(std::abs(startMask[p] + deltas.maskDeltas[i] -
                               surface.Mask()[p]) < 1e-6f);
            else
                sum[p] += deltas.deltas[i];
        }
        CHECK(Furthest(sum, PointsOf(surface)) < 1e-6f);
        for (size_t p = 0; p < start.size(); ++p) {
            CHECK(RrVec3f(surface.Points()[p]).GetLengthSq() < 10.0f);
            if (!listed[p])
                CHECK(surface.Points()[p] == start[p] &&
                      surface.Mask()[p] == startMask[p]);
        }

        surface.SetPoints(start.data());
        surface.SetMask(startMask.data());
        follow = start;
        followMask = startMask;
        CHECK(stroke.Begin(&surface, brush, scene.Inputs()));
        apply(stroke.Dab(samples.data(), samples.size()));
        apply(stroke.Cancel());
        CHECK(SameBits(start, PointsOf(surface)));
        CHECK(SameBits(startMask, surface.Mask()));
        CHECK(SameBits(follow, start) && SameBits(followMask, startMask));
        CHECK(stroke.Report().changed == 0);
    });
}

static void
TestPromises()
{
    RigExecPointStroke stroke;
    // Grab at an even falloff carries what it holds, and nothing else.
    {
        const Mesh grid = MakeGrid(33);
        RigExecSculptSurface surface(grid.Topology(), grid.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::Grab, 0.5f);
        brush.tip.profile = RigExecFalloffProfile::Constant;
        brush.tip.strength = 1.0f;
        CHECK(stroke.Begin(&surface, brush));
        const RrVec3f by(0.25f, 0.125f, 0.5f);
        stroke.Dab(StrokeOnGrid(RrVec3f(0, 0, 0), by, 7).data(), 7);
        stroke.End();
        for (size_t p = 0; p < grid.points.size(); ++p) {
            const float r = grid.points[p].GetLength();
            if (r < 0.47f)
                CHECK((surface.Points()[p] - grid.points[p] - by).GetLength() <
                      1e-6f);
            else if (r > 0.53f)
                CHECK(surface.Points()[p] == grid.points[p]);
        }
    }
    const auto over = [&](RigExecSculptSurface *surface,
                          const RigExecPointBrush &brush,
                          const std::vector<RigExecSculptSample> &samples,
                          const RigExecPointStrokeInputs &inputs = {}) {
        CHECK(stroke.Begin(surface, brush, inputs));
        stroke.Dab(samples.data(), samples.size());
        stroke.End();
    };
    const auto across =
        StrokeOnGrid(RrVec3f(-0.5f, 0, 0), RrVec3f(0.5f, 0, 0), 11);
    const auto roughness = [](const RigExecSculptSurface &surface) {
        double sum = 0.0;
        for (int p = 0; p < int(surface.PointCount()); ++p) {
            if (surface.Topology().IsBoundary(p))
                continue;
            RrVec3f mean(0, 0, 0);
            const auto ring = surface.Topology().Neighbors(p);
            for (int n : ring)
                mean += surface.Points()[n];
            sum += double((mean / float(ring.size()) - surface.Points()[p])
                              .GetLengthSq());
        }
        return sum;
    };
    // Smooth lowers curvature; Sharpen raises it.
    {
        Mesh rough = MakeGrid(41);
        for (size_t p = 0; p < rough.points.size(); ++p)
            rough.points[p][2] = 0.01f * Noise(int(p));
        for (auto kind :
             {RigExecPointBrushKind::Smooth, RigExecPointBrushKind::Sharpen}) {
            RigExecSculptSurface surface(rough.Topology(), rough.points.data());
            const double before = roughness(surface);
            over(&surface, RigExecMakePointBrush(kind, 0.4f), across);
            if (kind == RigExecPointBrushKind::Smooth)
                CHECK(roughness(surface) < 0.8 * before);
            else
                CHECK(roughness(surface) > 1.05 * before);
        }
    }
    // Smoothing a ball shrinks it, and hardly so when it keeps its volume.
    {
        const Mesh ball = MakeSphere(12);
        const auto shrink = [&](bool preserve) {
            RigExecSculptSurface surface(ball.Topology(), ball.points.data());
            RigExecPointBrush brush =
                RigExecMakePointBrush(RigExecPointBrushKind::Smooth, 4.0f);
            brush.tip.strength = 1.0f;
            brush.preserveVolume = preserve;
            for (int i = 0; i < 6; ++i)
                over(&surface, brush,
                     StrokeOnSphere(RrVec3f(0, 0, 1), RrVec3f(0, 0, 1), 1));
            double sum = 0.0;
            for (const RrVec3f &p : PointsOf(surface))
                sum += 1.0 - double(p.GetLength());
            return sum / double(surface.PointCount());
        };
        CHECK(shrink(false) > 0.01);
        CHECK(std::abs(shrink(true)) < 0.25 * shrink(false));
    }
    // Relax evens out the points and leaves the surface where it is.
    {
        const auto hill = [](float x, float y) {
            return 0.2f * std::cos(2.0f * x) * std::cos(2.0f * y);
        };
        Mesh uneven = MakeGrid(41, hill);
        RigExecSculptTopology::Ptr topology = uneven.Topology();
        for (int p = 0; p < int(uneven.points.size()); ++p) {
            RrVec3f &q = uneven.points[size_t(p)];
            if (topology->IsBoundary(p))
                continue;
            q[0] += 0.015f * Noise(p);
            q[1] += 0.015f * Noise(p + 7777);
            q[2] = hill(q[0], q[1]);
        }
        RigExecSculptSurface surface(topology, uneven.points.data());
        const RigExecSculptSurface before = surface;
        const auto spread = [](const RigExecSculptSurface &s) {
            double sum = 0.0, squares = 0.0, n = 0.0;
            for (int p = 0; p < int(s.PointCount()); ++p)
                for (int q : s.Topology().Neighbors(p)) {
                    const double d =
                        double((s.Points()[p] - s.Points()[q]).GetLength());
                    sum += d;
                    squares += d * d;
                    n += 1.0;
                }
            return squares / n - (sum / n) * (sum / n);
        };
        for (int i = 0; i < 3; ++i)
            over(&surface,
                 RigExecMakePointBrush(RigExecPointBrushKind::Relax, 0.6f),
                 across);
        CHECK(spread(surface) < 0.8 * spread(before));
        float off = 0.0f;
        for (const RrVec3f &p : PointsOf(surface))
            off = std::max(off, before.ClosestPoint(p).distance);
        if (off > 1e-5f)
            std::printf("relax left the surface by %g\n", double(off));
        CHECK(off < 2e-4f);
    }
    // On a border the points even out along it, and corners stay.
    {
        const int side = 21;
        Mesh uneven = MakeGrid(side);
        for (size_t p = 0; p < uneven.points.size(); ++p) {
            const int i = int(p) % side;
            if (i > 0 && i + 1 < side)
                uneven.points[p][0] += i % 2 ? 0.03f : -0.03f;
        }
        RigExecSculptSurface surface(uneven.Topology(), uneven.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::Relax, 0.6f);
        brush.iterations = 8;
        for (int i = 0; i < 10; ++i)
            over(&surface, brush,
                 StrokeOnGrid(RrVec3f(0, -1, 0), RrVec3f(0, -1, 0), 1));
        float least = 1.0f, most = 0.0f;
        for (int i = 0; i + 1 < side; ++i) {
            CHECK(surface.Points()[i][1] == -1.0f);
            const float edge =
                surface.Points()[i + 1][0] - surface.Points()[i][0];
            if (i > 6 && i < 13) {
                least = std::min(least, edge);
                most = std::max(most, edge);
            }
        }
        // 0.04 to 0.16 before.
        CHECK(least > 0.08f && most < 0.12f);
        CHECK(surface.Points()[0] == uneven.points[0]);
    }
    // Erase goes back to the base and stops exactly on it.
    {
        const Scene scene;
        RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::EraseDelta, 0.8f);
        brush.tip.strength = 1.0f;
        brush.tip.hardness = 0.6f;
        for (int i = 0; i < 40; ++i)
            over(&surface, brush,
                 StrokeOnSphere(RrVec3f(0, 0, 1), RrVec3f(0.2f, 0, 1), 5),
                 scene.Inputs());
        size_t home = 0;
        for (size_t p = 0; p < surface.PointCount(); ++p)
            if ((scene.base[p] - RrVec3f(0, 0, 1)).GetLength() < 0.4f) {
                ++home;
                CHECK(surface.Points()[p] == scene.base[p]);
            }
        CHECK(home > 50);
    }
    // Each raising brush raises, and lowers when inverted.
    for (auto kind :
         {RigExecPointBrushKind::Draw, RigExecPointBrushKind::Layer,
          RigExecPointBrushKind::Clay, RigExecPointBrushKind::Inflate,
          RigExecPointBrushKind::Blob}) {
        context = RigExecGetPointBrushInfo(kind).name;
        for (bool invert : {false, true}) {
            const Mesh grid = MakeGrid(33);
            RigExecSculptSurface surface(grid.Topology(), grid.points.data());
            RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.4f);
            brush.tip.invert = invert;
            over(&surface, brush, across);
            const float middle = surface.Points()[16 * 33 + 16][2];
            CHECK(invert ? middle < -1e-3f : middle > 1e-3f);
        }
    }
    context = "";
    // Fill only raises, Scrape only lowers, Flatten does both.
    for (auto kind :
         {RigExecPointBrushKind::Fill, RigExecPointBrushKind::Scrape,
          RigExecPointBrushKind::Flatten}) {
        context = RigExecGetPointBrushInfo(kind).name;
        const Mesh waves = MakeGrid(
            41, [](float x, float) { return 0.03f * std::sin(20.0f * x); });
        RigExecSculptSurface surface(waves.Topology(), waves.points.data());
        over(&surface, RigExecMakePointBrush(kind, 0.4f), across);
        float up = 0.0f, down = 0.0f;
        for (size_t p = 0; p < waves.points.size(); ++p) {
            const float d = surface.Points()[p][2] - waves.points[p][2];
            up = std::max(up, d);
            down = std::max(down, -d);
        }
        const bool raises = kind != RigExecPointBrushKind::Scrape;
        const bool lowers = kind != RigExecPointBrushKind::Fill;
        CHECK(raises ? up > 1e-3f : up < 1e-3f);
        CHECK(lowers ? down > 1e-3f : down < 1e-3f);
    }
    context = "";
    // Pinch draws points in along the surface.
    {
        const Mesh grid = MakeGrid(41);
        RigExecSculptSurface surface(grid.Topology(), grid.points.data());
        over(&surface,
             RigExecMakePointBrush(RigExecPointBrushKind::Pinch, 0.4f),
             StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 1));
        for (size_t p = 0; p < grid.points.size(); ++p) {
            CHECK(std::abs(surface.Points()[p][2]) < 1e-5f);
            CHECK(surface.Points()[p].GetLength() <=
                  grid.points[p].GetLength() + 1e-5f);
        }
    }
    // Twist turns by the amount, Scale resizes by it.
    {
        const Mesh grid = MakeGrid(33);
        for (auto kind :
             {RigExecPointBrushKind::Twist, RigExecPointBrushKind::Scale}) {
            context = RigExecGetPointBrushInfo(kind).name;
            RigExecSculptSurface surface(grid.Topology(), grid.points.data());
            RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.5f);
            brush.tip.profile = RigExecFalloffProfile::Constant;
            brush.tip.strength = 1.0f;
            auto samples = StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 2);
            over(&surface, brush, samples);
            const RrVec3f was = grid.points[16 * 33 + 20];
            const RrVec3f now = surface.Points()[16 * 33 + 20];
            const float r = was[0];
            const RrVec3f want =
                kind == RigExecPointBrushKind::Scale
                    ? was * 1.5f
                    : RrVec3f(r * std::cos(0.5f), r * std::sin(0.5f), 0);
            CHECK((now - want).GetLength() < 1e-5f);
        }
        context = "";
    }
}

static void
TestSymmetry()
{
    const Scene scene;
    CHECK(scene.mirror->unmatchedCount == 0 && scene.mirror->seamCount > 40);
    RigExecPointStroke stroke;
    // One stroke that runs over the seam and one that stays off it.
    const std::vector<std::vector<RigExecSculptSample>> strokes{
        StrokeOnSphere(RrVec3f(-0.1f, 0, 1), RrVec3f(0.4f, 0.4f, 1), 15),
        StrokeOnSphere(RrVec3f(0.9f, 0, 1), RrVec3f(0.9f, 0.4f, 1), 15)};
    EachBrush([&](RigExecPointBrushKind kind) {
        for (const auto &samples : strokes) {
            RigExecSculptSurface surface(scene.topology,
                                         scene.mesh.points.data());
            CHECK(stroke.Begin(&surface, RigExecMakePointBrush(kind, 0.35f),
                               scene.Inputs(true)));
            stroke.Dab(samples.data(), samples.size());
            stroke.End();
            float most = 0.0f;
            for (size_t p = 0; p < surface.PointCount(); ++p) {
                const size_t q = size_t(scene.mirror->partner[p]);
                RrVec3f image = surface.Points()[q];
                image[0] = -image[0];
                most =
                    std::max(most, (image - surface.Points()[p]).GetLength());
                if (!surface.Mask().empty())
                    most = std::max(
                        most, std::abs(surface.Mask()[p] - surface.Mask()[q]));
            }
            if (most > 5e-5f)
                std::printf("%s is off by %g\n", context, double(most));
            CHECK(most <= 5e-5f);
        }
    });
}

static void
TestEventRate()
{
    const Mesh rough = MakeGrid(41, [](float x, float y) {
        return 0.02f * std::sin(9.0f * x + 4.0f * y);
    });
    std::vector<RrVec3f> base = MakeGrid(41).points, source = base;
    const auto topology = rough.Topology();
    RigExecPointStroke stroke;
    EachBrush([&](RigExecPointBrushKind kind) {
        const auto run = [&](int count, size_t batch) {
            RigExecSculptSurface surface(topology, rough.points.data());
            RigExecPointStrokeInputs inputs;
            inputs.base = base.data();
            inputs.source = source.data();
            CHECK(stroke.Begin(&surface, RigExecMakePointBrush(kind, 0.3f),
                               inputs));
            const auto samples = StrokeOnGrid(RrVec3f(-0.4f, -0.1f, 0),
                                              RrVec3f(0.4f, 0.2f, 0), count);
            for (size_t i = 0; i < samples.size(); i += batch)
                stroke.Dab(samples.data() + i,
                           std::min(batch, samples.size() - i));
            stroke.End();
            return std::make_pair(PointsOf(surface), surface.Mask());
        };
        const auto few = run(4, 1), many = run(400, 1), batched = run(400, 7);
        // However they are handed over, the same samples do the same.
        CHECK(SameBits(many.first, batched.first));
        CHECK(SameBits(many.second, batched.second));
        const float apart = Furthest(few.first, many.first);
        if (apart > 1e-4f)
            std::printf("%s differs by %g\n", context, double(apart));
        CHECK(apart < 1e-4f);
        CHECK(few.second.size() == many.second.size());
        for (size_t p = 0; p < few.second.size(); ++p)
            CHECK(std::abs(few.second[p] - many.second[p]) < 1e-3f);
    });
}

/// A brush smaller than the faces under it works on the nearest corner.
static void
TestTinyBrush()
{
    using K = RigExecPointBrushKind;
    // Points 0.5 apart, lifted so that every ring has something to even out.
    Mesh grid = MakeGrid(5);
    std::vector<RrVec3f> base = grid.points, source = grid.points;
    for (size_t p = 0; p < base.size(); ++p) {
        grid.points[p][2] = 0.1f * Noise(int(p));
        source[p][2] = 1.0f;
    }
    const auto map = RigExecSculptMirrorMap::Build(base.data(), base.size());
    const int corner = 2 * 5 + 3, partner = 2 * 5 + 1;
    const RrVec3f near(0.6f, 0.08f, 0);
    CHECK((base[corner] - RrVec3f(0.5f, 0, 0)).GetLength() < 1e-6f);
    EachBrush([&](K kind) {
        const auto &info = RigExecGetPointBrushInfo(kind);
        for (auto distance :
             {RigExecSculptDistance::Surface, RigExecSculptDistance::Connected,
              RigExecSculptDistance::Volume}) {
            RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.02f);
            brush.tip.strength = 1.0f;
            brush.tip.distance = distance;
            RigExecPointStroke stroke;
            /// The points one short stroke changes.
            const auto play = [&](const std::vector<float> &mask, bool mirrored,
                                  const RrVec3f &view) {
                RigExecSculptSurface surface(grid.Topology(),
                                             grid.points.data());
                if (!mask.empty())
                    surface.SetMask(mask.data());
                RigExecPointStrokeInputs inputs;
                inputs.base = base.data();
                inputs.source = source.data();
                if (mirrored)
                    inputs.mirror = map;
                std::vector<RigExecSculptSample> s(3);
                const auto hit = surface.ClosestPoint(near);
                for (int i = 0; i < 3; ++i) {
                    s[size_t(i)].position =
                        hit.position + RrVec3f(0.004f, 0.002f, 0.0f) * float(i);
                    s[size_t(i)].normal = hit.normal;
                    s[size_t(i)].view = view;
                    s[size_t(i)].amount = 0.3f * float(i);
                }
                CHECK(stroke.Begin(&surface, brush, inputs));
                stroke.Dab(s.data(), s.size());
                return stroke.End().indices;
            };
            using Set = std::vector<int>;
            const auto list = [](const auto &span) {
                return Set(span.begin(), span.end());
            };
            const RrVec3f down(0, 0, -1), up(0, 0, 1);
            const bool alone =
                kind == K::Flatten || kind == K::Fill || kind == K::Scrape;
            // A plane needs more than one point, unless it is offset.
            if (alone) {
                CHECK(list(play({}, false, down)).empty());
                brush.planeOffset = kind == K::Scrape ? -1.0f : 1.0f;
            }
            const bool stays = kind == K::Unmask || kind == K::SmoothMask;
            const Set one = stays ? Set() : Set{corner};
            CHECK(list(play({}, false, down)) == one);
            CHECK(list(play({}, true, down)) ==
                  (stays ? Set() : Set{partner, corner}));
            std::vector<float> mask(base.size(), 0.0f);
            mask[size_t(corner)] = 1.0f;
            if (info.paintsMask) {
                CHECK(list(play(mask, false, down)) ==
                      (kind == K::Mask ? Set() : Set{corner}));
            } else {
                CHECK(list(play(mask, false, down)).empty());
                // The partner is free, and moves.
                CHECK(list(play(mask, true, down)) == Set{partner});
            }
            brush.tip.frontFacesOnly = true;
            CHECK(list(play({}, false, down)) == one);
            CHECK(list(play({}, false, up)).empty());
        }
    });
    // A held point follows the pointer all the way, a soft one too.
    for (K kind : {K::Grab, K::ElasticGrab}) {
        RigExecSculptSurface surface(grid.Topology(), base.data());
        RigExecPointStroke stroke;
        CHECK(stroke.Begin(&surface, RigExecMakePointBrush(kind, 0.02f)));
        const auto s = StrokeOnGrid(near, near + RrVec3f(0.1f, 0, 0.2f), 2);
        stroke.Dab(s.data(), 2);
        stroke.End();
        CHECK((surface.Points()[corner] - base[size_t(corner)] -
               RrVec3f(0.1f, 0, 0.2f))
                  .GetLength() < 1e-5f);
    }
    // Off the surface, or with a point in reach that is ruled out, nothing.
    RigExecSculptSurface surface(grid.Topology(), base.data());
    RigExecPointStroke stroke;
    RigExecPointBrush brush = RigExecMakePointBrush(K::Draw, 0.02f);
    CHECK(stroke.Begin(&surface, brush));
    CHECK(stroke.Dab(StrokeOnGrid(RrVec3f(0.6f, 0, 1), near, 1).data(), 1)
              .indices.empty());
    stroke.End();
    brush.tip.radius = 0.15f;
    brush.tip.curve = {1.0f, 0.0f, 0.0f, 0.0f};
    CHECK(stroke.Begin(&surface, brush));
    CHECK(stroke.Dab(StrokeOnGrid(base[size_t(corner)], near, 1).data(), 1)
              .indices.empty());
    stroke.End();
}

/// The dabs of one call share a refit of the index: that shows neither in the
/// points nor in what the surface answers afterwards.
static void
TestBatches()
{
    const Scene scene;
    const auto samples =
        StrokeOnSphere(RrVec3f(-0.4f, 0, 1), RrVec3f(0.6f, 0.4f, 1), 24);
    const auto sameAnswers = [&](const RigExecSculptSurface &surface) {
        const RigExecSculptSurface fresh(scene.topology, surface.Points());
        // At every point, where a box that is out of date matters most.
        for (size_t p = 0; p < surface.PointCount(); ++p) {
            const RrVec3f at = surface.Points()[p];
            const auto a = surface.ClosestPoint(at, 1e-3f);
            const auto b = fresh.ClosestPoint(at, 1e-3f);
            CHECK(a.face == b.face && a.position == b.position);
            std::vector<int> near;
            surface.PointsInRadius(at, 1e-4f, &near);
            CHECK(std::find(near.begin(), near.end(), int(p)) != near.end());
        }
    };
    EachBrush([&](RigExecPointBrushKind kind) {
        for (auto distance :
             {RigExecSculptDistance::Surface, RigExecSculptDistance::Volume}) {
            RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.5f);
            brush.tip.distance = distance;
            brush.tip.strength = 1.0f;
            std::vector<RrVec3f> want;
            for (size_t call : {size_t(1), size_t(4), samples.size()}) {
                RigExecSculptSurface surface(scene.topology,
                                             scene.mesh.points.data());
                RigExecPointStroke stroke;
                CHECK(stroke.Begin(&surface, brush, scene.Inputs(true)));
                for (size_t i = 0; i < samples.size(); i += call)
                    stroke.Dab(samples.data() + i,
                               std::min(call, samples.size() - i));
                sameAnswers(surface);
                stroke.End();
                sameAnswers(surface);
                if (call == 1)
                    want = PointsOf(surface);
                CHECK(SameBits(want, PointsOf(surface)));
            }
        }
    });
}

static void
TestThreadsAndReplay()
{
    // Large enough that every brush's loops are divided.
    const Scene scene(80);
    std::atomic<size_t> splits{0};
    const auto tasks = RigExecCreateThreadTaskSystem(8);
    const auto samples =
        StrokeOnSphere(RrVec3f(0.1f, 0, 1), RrVec3f(0.3f, 0.2f, 1), 5);
    RigExecPointStroke stroke, other;
    EachBrush([&](RigExecPointBrushKind kind) {
        std::vector<RrVec3f> want;
        std::vector<float> wantMask;
        RigExecStrokeRecord record;
        for (size_t threads : {0, 1, 3, 8}) {
            RigExecRangeRunner ranges;
            if (threads)
                ranges = CountSplits(
                    RigExecMakeRangeRunner(tasks.get(), threads), &splits);
            RigExecSculptSurface surface(scene.topology,
                                         scene.mesh.points.data(), ranges);
            splits = 0;
            RigExecPointStrokeInputs inputs = scene.Inputs(true);
            inputs.record = threads ? nullptr : &record;
            RigExecPointBrush brush = RigExecMakePointBrush(kind, 1.0f);
            brush.tip.curve = {0.0f, 0.1f, 0.7f, 1.0f / 3.0f + 0.6f};
            CHECK(stroke.Begin(&surface, brush, inputs));
            stroke.Dab(samples.data(), samples.size());
            CHECK((splits > 0) == (threads > 0));
            stroke.End();
            if (!threads) {
                want = PointsOf(surface);
                wantMask = surface.Mask();
            }
            CHECK(SameBits(want, PointsOf(surface)));
            CHECK(SameBits(wantMask, surface.Mask()));
        }
        // The stroke as text and back plays to the same bits.
        RigExecStrokeRecord read;
        std::string error;
        const std::string text = RigExecWriteStrokeRecord(record);
        CHECK(RigExecReadStrokeRecord(text, &read, &error));
        CHECK(error.empty() && read.samples.size() == samples.size());
        CHECK(RigExecWriteStrokeRecord(read) == text);
        RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
        CHECK(RigExecReplayStroke(read, &other, &surface, scene.Inputs(true)));
        other.End();
        CHECK(SameBits(want, PointsOf(surface)));
        CHECK(SameBits(wantMask, surface.Mask()));
    });
    // What a stroke leaves out, its record leaves out, and can be read.
    {
        const Mesh grid = MakeGrid(17);
        RigExecSculptSurface surface(grid.Topology(), grid.points.data());
        RigExecStrokeRecord record, back;
        RigExecPointStrokeInputs inputs;
        inputs.record = &record;
        CHECK(stroke.Begin(
            &surface, RigExecMakePointBrush(RigExecPointBrushKind::Draw, 0.5f),
            inputs));
        auto s = StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0.2f, 0, 0), 3);
        s[1].position[0] = std::numeric_limits<float>::infinity();
        stroke.Dab(s.data(), s.size());
        stroke.End();
        CHECK(record.samples.size() == 2);
        CHECK(RigExecReadStrokeRecord(RigExecWriteStrokeRecord(record), &back));
        CHECK(back.samples.size() == 2);
    }
    RigExecStrokeRecord read;
    std::string error;
    for (const char *bad :
         {"", "rigExecStroke 2\n", "rigExecStroke 1\npoints nosuch\n",
          "rigExecStroke 1\npoints draw\nradius x\n",
          "rigExecStroke 1\npoints draw\ndistance 9\n",
          "rigExecStroke 1\npoints draw\nsample 1 2\n",
          "rigExecStroke 1\npoints draw\nwidth 3\n"}) {
        error.clear();
        CHECK(!RigExecReadStrokeRecord(bad, &read, &error) && !error.empty());
    }
}

// Offsets edited along with the surface: each brush does to every shape's what
// it does to the whole, so together they stay the whole.
static void
TestOwnOffsets()
{
    const Scene scene(80);
    const auto tasks = RigExecCreateThreadTaskSystem(8);
    const auto samples =
        StrokeOnSphere(RrVec3f(0.05f, 0, 1), RrVec3f(0.3f, 0.2f, 1), 5);
    const size_t count = scene.base.size();
    // All of the offsets, two parts of them, and a shape with none here.
    std::vector<RrVec3f> all(count), some(count), rest(count), none(count);
    for (size_t p = 0; p < count; ++p) {
        all[p] = scene.mesh.points[p] - scene.base[p];
        some[p] = all[p] * scene.mask[p];
        rest[p] = all[p] - some[p];
        none[p] = RrVec3f(0, 0, 0);
    }
    const auto full = [&](const RigExecSculptDeltas &deltas) {
        std::vector<RrVec3f> out(count, RrVec3f(0, 0, 0));
        for (size_t i = 0; i < deltas.indices.size(); ++i)
            out[size_t(deltas.indices[i])] = deltas.deltas[i];
        return out;
    };
    RigExecPointStroke stroke, other;
    EachBrush([&](RigExecPointBrushKind kind) {
        RigExecSculptSurface surface(scene.topology, scene.mesh.points.data());
        RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.8f);
        RigExecPointStrokeInputs inputs = scene.Inputs(true);
        // The stroke alone, to hold the one with own offsets against.
        CHECK(stroke.Begin(&surface, brush, inputs));
        stroke.Dab(samples.data(), samples.size());
        stroke.End();
        const std::vector<RrVec3f> alone = PointsOf(surface);
        CHECK(stroke.OwnDeltas(0).indices.empty());

        RigExecStrokeRecord record;
        inputs.record = &record;
        inputs.own = {all.data(), some.data(), rest.data(), none.data()};
        surface =
            RigExecSculptSurface(scene.topology, scene.mesh.points.data());
        std::string error;
        if (kind != RigExecPointBrushKind::EraseDelta &&
            kind != RigExecPointBrushKind::SmoothDelta &&
            kind != RigExecPointBrushKind::AmplifyDelta) {
            // The others have no part in them.
            CHECK(stroke.Begin(&surface, brush, inputs, &error));
            stroke.Dab(samples.data(), samples.size());
            stroke.End();
            CHECK(stroke.OwnDeltas(0).indices.empty());
            CHECK(SameBits(alone, PointsOf(surface)));
            return;
        }
        inputs.own[1] = nullptr;
        CHECK(!stroke.Begin(&surface, brush, inputs, &error));
        CHECK(!error.empty() && !stroke.IsActive());
        inputs.own[1] = some.data();
        // A cancelled one leaves nothing for the next.
        CHECK(stroke.Begin(&surface, brush, inputs, &error));
        stroke.Dab(samples.data(), samples.size());
        stroke.Cancel();
        CHECK(stroke.OwnDeltas(0).indices.empty());
        CHECK(SameBits(scene.mesh.points, PointsOf(surface)));
        CHECK(stroke.Begin(&surface, brush, inputs, &error));
        stroke.Dab(samples.data(), samples.size());
        const std::vector<RrVec3f> whole = full(stroke.End());
        CHECK(SameBits(alone, PointsOf(surface)));
        std::vector<std::vector<RrVec3f>> own;
        for (size_t k = 0; k < 4; ++k)
            own.push_back(full(stroke.OwnDeltas(k)));
        CHECK(stroke.OwnDeltas(4).indices.empty());
        const std::vector<RrVec3f> zero(count, RrVec3f(0, 0, 0));
        CHECK(Furthest(whole, zero) > 1e-4f);
        std::vector<RrVec3f> sum(count);
        for (size_t p = 0; p < count; ++p)
            sum[p] = own[1][p] + own[2][p];
        CHECK(Furthest(own[0], whole) < 1e-6f);
        // Erase drops what is left of an offset below 1e-5 of the radius.
        CHECK(Furthest(sum, whole) < 2e-5f);
        CHECK(Furthest(own[3], zero) == 0.0f);

        // Played again on eight threads.
        RigExecSculptSurface again(scene.topology, scene.mesh.points.data(),
                                   RigExecMakeRangeRunner(tasks.get(), 8));
        inputs.record = nullptr;
        CHECK(RigExecReplayStroke(record, &other, &again, inputs));
        other.End();
        for (size_t k = 0; k < 4; ++k)
            CHECK(SameBits(own[k], full(other.OwnDeltas(k))));
    });
}

static void
TestReach()
{
    // Two sheets a hair apart: along the surface, one leaves the other be.
    Mesh sheets = MakeGrid(21);
    const int side = int(sheets.points.size());
    const Mesh one = sheets;
    for (const RrVec3f &p : one.points)
        sheets.points.push_back(p + RrVec3f(0, 0, 0.02f));
    for (size_t f = 0; f < one.counts.size(); ++f)
        sheets.Face({one.indices[4 * f] + side, one.indices[4 * f + 1] + side,
                     one.indices[4 * f + 2] + side,
                     one.indices[4 * f + 3] + side});
    RigExecPointStroke stroke;
    for (auto distance :
         {RigExecSculptDistance::Volume, RigExecSculptDistance::Surface,
          RigExecSculptDistance::Connected}) {
        RigExecSculptSurface surface(sheets.Topology(), sheets.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::Draw, 0.4f);
        brush.tip.distance = distance;
        CHECK(stroke.Begin(&surface, brush));
        stroke.Dab(StrokeOnGrid(RrVec3f(0, 0, 0.02f), RrVec3f(0, 0, 0.02f), 1)
                       .front());
        const auto deltas = stroke.End();
        CHECK(!deltas.indices.empty());
        const bool lower = deltas.indices[0] < side;
        CHECK(lower == (distance == RigExecSculptDistance::Volume));
    }
    // Front faces only: the far side of a thin ball stays put.
    const Mesh ball = MakeSphere(10);
    for (bool front : {false, true}) {
        RigExecSculptSurface surface(ball.Topology(), ball.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::Inflate, 3.0f);
        brush.tip.distance = RigExecSculptDistance::Volume;
        brush.tip.frontFacesOnly = front;
        CHECK(stroke.Begin(&surface, brush));
        RigExecSculptSample s;
        s.position = s.normal = RrVec3f(0, 0, 1);
        s.view = RrVec3f(0, 0, -1);
        stroke.Dab(s);
        size_t back = 0;
        for (int p : stroke.End().indices)
            back += ball.points[size_t(p)][2] < -0.1f ? 1 : 0;
        CHECK((back == 0) == front);
    }
    // Pressure narrows the brush, and no pressure at all does nothing.
    const Mesh grid = MakeGrid(41);
    const auto reached = [&](float pressure) {
        RigExecSculptSurface surface(grid.Topology(), grid.points.data());
        RigExecPointBrush brush =
            RigExecMakePointBrush(RigExecPointBrushKind::Draw, 0.5f);
        brush.tip.pressureToRadius = 1.0f;
        CHECK(stroke.Begin(&surface, brush));
        auto s = StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 1).front();
        s.pressure = pressure;
        stroke.Dab(s);
        return stroke.End().indices.size();
    };
    CHECK(reached(0.0f) == 0 && reached(0.5f) > 0);
    CHECK(reached(0.5f) * 3 < reached(1.0f));
    // A protected point never moves.
    RigExecSculptSurface surface(grid.Topology(), grid.points.data());
    std::vector<float> mask(grid.points.size(), 0.0f);
    for (size_t p = 0; p < mask.size(); ++p)
        mask[p] = grid.points[p][0] < 0.0f ? 1.0f : 0.0f;
    surface.SetMask(mask.data());
    CHECK(stroke.Begin(
        &surface, RigExecMakePointBrush(RigExecPointBrushKind::Draw, 0.5f)));
    stroke.Dab(StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(0, 0, 0), 1).front());
    for (int p : stroke.End().indices)
        CHECK(mask[size_t(p)] == 0.0f);
    CHECK(stroke.Report().masked > 0);
    // Nor under symmetry, whichever side is protected; the free side moves
    // just as it does with no mask at all.
    const auto map =
        RigExecSculptMirrorMap::Build(grid.points.data(), grid.points.size());
    EachBrush([&](RigExecPointBrushKind kind) {
        if (RigExecGetPointBrushInfo(kind).paintsMask)
            return;
        std::vector<RrVec3f> shape = grid.points, goal = grid.points;
        for (size_t p = 0; p < shape.size(); ++p) {
            shape[p][2] = 0.05f * std::cos(9.0f * shape[p][0]) *
                          std::cos(7.0f * shape[p][1]);
            goal[p][2] = 0.1f;
        }
        const auto play = [&](const float *protect, float x) {
            surface.SetPoints(shape.data());
            surface.SetMask(protect);
            RigExecPointStrokeInputs inputs;
            inputs.mirror = map;
            inputs.base = inputs.source = goal.data();
            CHECK(stroke.Begin(&surface, RigExecMakePointBrush(kind, 0.3f),
                               inputs));
            // One dab, since a second one finds the pointer's own side where
            // the mask kept it.
            const auto s =
                StrokeOnGrid(RrVec3f(x, 0, 0), RrVec3f(x, 0.03f, 0), 2);
            stroke.Dab(s.data(), s.size());
            stroke.End();
            return PointsOf(surface);
        };
        for (float x : {0.5f, -0.5f}) {
            const auto held = play(mask.data(), x), free = play(nullptr, x);
            size_t moved = 0;
            for (size_t p = 0; p < mask.size(); ++p) {
                if (mask[p] > 0.0f)
                    CHECK(held[p] == shape[p]);
                else
                    CHECK((held[p] - free[p]).GetLength() < 1e-6f);
                moved += held[p] == shape[p] ? 0 : 1;
            }
            CHECK(moved > 10);
        }
    });
    // A sample far off lays no pile of dabs where the pointer was.
    const auto height = [&](float far) {
        surface.SetPoints(grid.points.data());
        surface.SetMask(nullptr);
        CHECK(stroke.Begin(&surface, RigExecMakePointBrush(
                                         RigExecPointBrushKind::Draw, 0.5f)));
        stroke.Dab(StrokeOnGrid(RrVec3f(0, 0, 0), RrVec3f(far, 0, 0), 2).data(),
                   2);
        stroke.End();
        float most = 0.0f;
        for (const RrVec3f &p : PointsOf(surface))
            most = std::max(most, p[2]);
        return most;
    };
    CHECK(std::abs(height(1e20f) - height(1e6f)) < 1e-3f);
    // Cancel gives back the very bits, signed zeros too.
    std::vector<RrVec3f> signs = grid.points;
    for (RrVec3f &p : signs)
        p[2] = -0.0f;
    surface.SetPoints(signs.data());
    CHECK(stroke.Begin(
        &surface, RigExecMakePointBrush(RigExecPointBrushKind::Grab, 0.3f)));
    for (float z : {0.0f, 1.0f, 0.0f})
        stroke.Dab(StrokeOnGrid(RrVec3f(0, 0, z), RrVec3f(0, 0, z), 1).front());
    stroke.Cancel();
    CHECK(SameBits(signs, PointsOf(surface)));
}

/// Broken input: nothing spreads, nothing crashes.
static void
TestBrokenInput()
{
    RigExecPointStroke stroke;
    const auto samples =
        StrokeOnGrid(RrVec3f(-0.4f, 0, 0), RrVec3f(0.4f, 0, 0), 9);
    EachBrush([&](RigExecPointBrushKind kind) {
        Mesh grid = MakeGrid(17);
        const std::vector<RrVec3f> base = grid.points;
        // A face folded onto a point, one of two corners, a loose point and
        // three faces on an edge.
        grid.Face({40, 40, 40, 40});
        grid.Face({3, 4});
        grid.points.push_back(RrVec3f(0.01f, 0.01f, 0.1f));
        grid.points.push_back(RrVec3f(0.02f, 0.01f, 0.05f));
        grid.Face({144, 145, int(grid.points.size()) - 1});
        std::vector<RrVec3f> shape = grid.points;
        grid.points[140] = RrVec3f(kNaN, 0, 0);
        grid.points[150] =
            RrVec3f(0, std::numeric_limits<float>::infinity(), 0);
        shape[146] = RrVec3f(kNaN, kNaN, kNaN);
        const auto topology = grid.Topology();
        const auto map = RigExecSculptMirrorMap::Build(grid.points.data(),
                                                       grid.points.size());
        CHECK(topology && map);
        for (bool mirrored : {false, true}) {
            RigExecSculptSurface surface(topology, grid.points.data());
            RigExecPointStrokeInputs inputs;
            inputs.base = inputs.source = shape.data();
            if (mirrored)
                inputs.mirror = map;
            CHECK(stroke.Begin(&surface, RigExecMakePointBrush(kind, 0.5f),
                               inputs));
            for (RigExecSculptSample s : samples) {
                stroke.Dab(s);
                s.position[1] = kNaN;
                CHECK(stroke.Dab(s).indices.empty());
            }
            for (int p : stroke.End().indices)
                CHECK(p != 140 && p != 150);
            for (size_t p = 0; p < surface.PointCount(); ++p)
                if (p != 140 && p != 150)
                    CHECK(surface.Points()[p].GetLengthSq() < 10.0f);
        }
        // No mesh at all.
        const Mesh none;
        RigExecSculptSurface empty(none.Topology(), nullptr);
        RigExecPointStrokeInputs inputs;
        inputs.base = inputs.source = shape.data();
        CHECK(stroke.Begin(&empty, RigExecMakePointBrush(kind, 0.5f), inputs));
        CHECK(stroke.Dab(samples.data(), samples.size()).indices.empty());
        CHECK(stroke.End().indices.empty());
        // Settings that are not numbers, and shapes that are not there.
        RigExecPointBrush brush = RigExecMakePointBrush(kind, 0.5f);
        const RigExecPointBrushInfo &info = RigExecGetPointBrushInfo(kind);
        std::string error;
        if (info.needsBase || info.needsSource)
            CHECK(!stroke.Begin(&empty, brush, {}, &error) && !error.empty());
        brush.tip.radius = kNaN;
        error.clear();
        CHECK(!stroke.Begin(&empty, brush, inputs, &error) && !error.empty());
        CHECK(!stroke.Begin(nullptr, brush, inputs));
    });
}

static void
TestAllocations()
{
    const Scene scene(80);
    std::atomic<size_t> splits{0};
    const auto tasks = RigExecCreateThreadTaskSystem(4);
    const auto samples =
        StrokeOnSphere(RrVec3f(0.1f, 0, 1), RrVec3f(0.5f, 0.3f, 1), 5);
    EachBrush([&](RigExecPointBrushKind kind) {
        RigExecPointStroke stroke;
        RigExecSculptSurface surface(
            scene.topology, scene.mesh.points.data(),
            CountSplits(RigExecMakeRangeRunner(tasks.get(), 4), &splits));
        const RigExecPointBrush brush = RigExecMakePointBrush(kind, 1.0f);
        splits = 0;
        const RigExecPointStrokeInputs inputs = scene.Inputs(true);
        const auto run = [&] {
            stroke.Begin(&surface, brush, inputs);
            for (const RigExecSculptSample &s : samples)
                stroke.Dab(s);
            stroke.Cancel();
        };
        run();
        const size_t made = opAllocationCount::Count(run);
        if (made)
            std::printf("%s allocates %zu times\n", context, made);
        CHECK(opAllocationCount::AtMost(made, 0));
        CHECK(splits > 0);
    });
}

int
main()
{
    TestTopology();
    TestIndex();
    TestMirrorMap();
    TestInfluencePairs();
    TestQueries();
    TestEveryBrush();
    TestPromises();
    TestSymmetry();
    TestEventRate();
    TestTinyBrush();
    TestBatches();
    TestThreadsAndReplay();
    TestOwnOffsets();
    TestReach();
    TestBrokenInput();
    TestAllocations();
    std::printf("testRigExecSculptBrushes: %s\n",
                failures ? "FAILED" : "PASSED");
    return failures ? 1 : 0;
}
