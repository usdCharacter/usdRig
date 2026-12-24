// clothKernel.h on small scenes whose answers are known without the solver:
// a pinned curtain hangs and keeps its edge lengths, a free sheet lands on a
// plane and stays above it, a sphere swept through a curtain leaves no
// particle inside, full pins and full attraction follow the input exactly,
// rigid input motion is carried rigidly, repeated solves are bit-identical,
// and a window whose first frame has a collider cutting through the cloth
// starts before the contact, so a ball pushed through a curtain keeps it in
// front frame after frame. The nearest collider triangle alone decides a
// contact, so cloth that hovers clear of a corner or a thin plate is left
// alone. Internal damping stills ripples and leaves a fall alone. A solve
// continued from a kept state gives the bits of a whole one. A format-25
// (RCL1) compiled rig plays as it was exported. Header-only and USD-free.
#include "rigExecMath/clothKernel.h"
#include "rigExecBinary/clothPlayback.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace rigExec;

namespace {

int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

struct Mesh {
    std::vector<float> points;
    std::vector<int> counts, indices;
    size_t Size() const
    {
        return points.size() / 3;
    }
};

// A curtain in the xy plane, (n x n) points, `size` across, top at y = top.
Mesh
Curtain(int n, float size, float top, float z = 0.0f)
{
    Mesh m;
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c) {
            m.points.push_back(-size / 2 + size * float(c) / float(n - 1));
            m.points.push_back(top - size * float(r) / float(n - 1));
            m.points.push_back(z);
        }
    for (int r = 0; r + 1 < n; ++r)
        for (int c = 0; c + 1 < n; ++c) {
            const int a = r * n + c;
            m.counts.push_back(4);
            m.indices.insert(m.indices.end(), {a, a + 1, a + n + 1, a + n});
        }
    return m;
}

// A horizontal sheet in the xz plane at height y, normals up.
Mesh
Sheet(int n, float size, float y)
{
    Mesh m;
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c) {
            m.points.push_back(-size / 2 + size * float(c) / float(n - 1));
            m.points.push_back(y);
            m.points.push_back(-size / 2 + size * float(r) / float(n - 1));
        }
    for (int r = 0; r + 1 < n; ++r)
        for (int c = 0; c + 1 < n; ++c) {
            const int a = r * n + c;
            m.counts.push_back(4);
            // Counter-clockwise seen from +y.
            m.indices.insert(m.indices.end(), {a, a + n, a + n + 1, a + 1});
        }
    return m;
}

// A UV sphere, outward normals.
Mesh
Sphere(float radius, int rings, int segments)
{
    Mesh m;
    m.points.insert(m.points.end(), {0.0f, radius, 0.0f});
    for (int r = 1; r < rings; ++r) {
        const float phi = 3.14159265f * float(r) / float(rings);
        for (int s = 0; s < segments; ++s) {
            const float theta = 6.2831853f * float(s) / float(segments);
            m.points.push_back(radius * std::sin(phi) * std::cos(theta));
            m.points.push_back(radius * std::cos(phi));
            m.points.push_back(radius * std::sin(phi) * std::sin(theta));
        }
    }
    m.points.insert(m.points.end(), {0.0f, -radius, 0.0f});
    const int south = int(m.Size()) - 1;
    const auto ring = [segments](int r, int s) {
        return 1 + (r - 1) * segments + (s % segments);
    };
    for (int s = 0; s < segments; ++s) {
        m.counts.push_back(3);
        m.indices.insert(m.indices.end(), {0, ring(1, s + 1), ring(1, s)});
    }
    for (int r = 1; r + 1 < rings; ++r)
        for (int s = 0; s < segments; ++s) {
            m.counts.push_back(4);
            m.indices.insert(m.indices.end(),
                             {ring(r, s), ring(r, s + 1), ring(r + 1, s + 1),
                              ring(r + 1, s)});
        }
    for (int s = 0; s < segments; ++s) {
        m.counts.push_back(3);
        m.indices.insert(m.indices.end(),
                         {south, ring(rings - 1, s), ring(rings - 1, s + 1)});
    }
    return m;
}

bool
Build(const Mesh &m, const std::vector<float> *pins,
      const RigExecClothSettings &settings, RigExecClothMesh *out)
{
    std::string why;
    const bool ok = RigExecBuildClothMesh(
        m.Size(), m.counts.data(), m.counts.size(), m.indices.data(),
        m.indices.size(), false, m.points.data(), pins ? pins->data() : nullptr,
        settings, out, &why);
    if (!ok)
        std::printf("build failed: %s\n", why.c_str());
    return ok;
}

// Solves a window whose every tick holds \p entering and the collider
// points \p colliderAt(tick).
template <class ColliderAt>
std::vector<float>
Solve(const RigExecClothMesh &mesh, const RigExecClothColliders &colliders,
      const RigExecClothSettings &settings,
      const RigExecClothParameters &parameters,
      const std::vector<std::vector<float>> &entering, ColliderAt colliderAt,
      bool *ok = nullptr)
{
    std::vector<std::vector<float>> colliderPoints;
    for (size_t k = 0; k < entering.size(); ++k)
        colliderPoints.push_back(colliderAt(k));
    std::vector<RigExecClothTick> ticks(entering.size());
    for (size_t k = 0; k < entering.size(); ++k) {
        ticks[k].entering = entering[k].data();
        ticks[k].colliders =
            colliderPoints[k].empty() ? nullptr : colliderPoints[k].data();
        ticks[k].parameters = parameters;
    }
    RigExecClothWorkspace ws;
    std::vector<float> out(3 * mesh.pointCount);
    std::string why;
    const bool solved =
        RigExecSolveCloth(mesh, colliders, settings, ticks.data(), ticks.size(),
                          1.0 / 24.0, &ws, out.data(), &why);
    if (!solved)
        std::printf("solve: %s\n", why.c_str());
    if (ok)
        *ok = solved;
    return out;
}

std::vector<float>
NoColliders(size_t)
{
    return {};
}

float
EdgeStretch(const RigExecClothMesh &mesh, const std::vector<float> &x)
{
    float worst = 0.0f;
    for (size_t c = 0; c < mesh.constraintRest.size(); ++c) {
        if (mesh.constraintKind[c] != uint8_t(RigExecClothConstraint::Stretch))
            continue;
        const float *a = &x[3 * size_t(mesh.constraintEnds[2 * c])];
        const float *b = &x[3 * size_t(mesh.constraintEnds[2 * c + 1])];
        const float d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
        const float len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        worst = std::max(worst, len / mesh.constraintRest[c] - 1.0f);
    }
    return worst;
}

float
MeanStretch(const RigExecClothMesh &mesh, const std::vector<float> &x)
{
    double sum = 0.0;
    size_t count = 0;
    for (size_t c = 0; c < mesh.constraintRest.size(); ++c) {
        if (mesh.constraintKind[c] != uint8_t(RigExecClothConstraint::Stretch))
            continue;
        const float *a = &x[3 * size_t(mesh.constraintEnds[2 * c])];
        const float *b = &x[3 * size_t(mesh.constraintEnds[2 * c + 1])];
        const float d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
        sum += std::fabs(std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) /
                             mesh.constraintRest[c] -
                         1.0f);
        ++count;
    }
    return count ? float(sum / double(count)) : 0.0f;
}

void
TestTopology()
{
    const Mesh m = Curtain(3, 2.0f, 1.0f);
    RigExecClothMesh mesh;
    CHECK(Build(m, nullptr, RigExecClothSettings(), &mesh));
    // 4 quads -> 8 triangles, 16 unique edges; the diagonals bend struts.
    CHECK(mesh.triangles.size() == 24);
    size_t stretch = 0, bend = 0;
    for (uint8_t k : mesh.constraintKind)
        (k == uint8_t(RigExecClothConstraint::Stretch) ? stretch : bend) += 1;
    CHECK(stretch == 16);
    CHECK(bend > 0);
    for (size_t c = 0; c < mesh.constraintRest.size(); ++c)
        CHECK(mesh.constraintEnds[2 * c] < mesh.constraintEnds[2 * c + 1]);
    // No two constraints of a color share a particle, and the colors cover
    // every constraint once.
    CHECK(mesh.colorStart.front() == 0);
    CHECK(mesh.colorStart.back() == mesh.constraintRest.size());
    for (size_t k = 0; k < mesh.ColorCount(); ++k) {
        std::vector<int> seen(mesh.pointCount, 0);
        for (uint32_t c = mesh.colorStart[k]; c < mesh.colorStart[k + 1]; ++c) {
            CHECK(++seen[size_t(mesh.constraintEnds[2 * c])] == 1);
            CHECK(++seen[size_t(mesh.constraintEnds[2 * c + 1])] == 1);
        }
    }
    // Bad topology fails closed.
    Mesh bad = m;
    bad.indices[0] = 99;
    RigExecClothMesh refused;
    std::string why;
    CHECK(!RigExecBuildClothMesh(
        bad.Size(), bad.counts.data(), bad.counts.size(), bad.indices.data(),
        bad.indices.size(), false, bad.points.data(), nullptr,
        RigExecClothSettings(), &refused, &why));
    CHECK(!why.empty());
}

void
TestPinnedCurtainHangs()
{
    const int n = 11;
    const Mesh m = Curtain(n, 20.0f, 10.0f);
    std::vector<float> pins(m.Size(), 0.0f);
    for (int c = 0; c < n; ++c)
        pins[size_t(c)] = 1.0f; // the top row
    RigExecClothSettings settings;
    settings.windowFrames = 24;
    // Swing the curtain: start it tilted so gravity pulls it down.
    Mesh tilted = m;
    for (size_t i = 0; i < tilted.Size(); ++i) {
        const float drop = 10.0f - tilted.points[3 * i + 1];
        tilted.points[3 * i + 1] = 10.0f - 0.2f * drop;
        tilted.points[3 * i + 2] = drop * 0.98f;
    }
    RigExecClothMesh mesh;
    CHECK(Build(m, &pins, settings, &mesh));
    std::vector<std::vector<float>> entering(25, tilted.points);
    RigExecClothParameters p;
    const auto out = Solve(mesh, RigExecClothColliders(), settings, p, entering,
                           NoColliders);
    // The top row stays where the input holds it.
    for (int c = 0; c < n; ++c)
        for (int a = 0; a < 3; ++a)
            CHECK(out[3 * size_t(c) + size_t(a)] ==
                  tilted.points[3 * size_t(c) + size_t(a)]);
    // The bottom row has fallen below where it started.
    const size_t bottom = size_t((n - 1) * n + n / 2);
    CHECK(out[3 * bottom + 1] < tilted.points[3 * bottom + 1] - 1.0f);
    // Tethers and rigid edges keep the stretch small. The worst edge is a
    // transient on the free border at the bottom of the swing; substeps buy
    // it back.
    const float worst = EdgeStretch(mesh, out);
    CHECK(worst < 0.12f);
    CHECK(MeanStretch(mesh, out) < 0.03f);
    for (float v : out)
        CHECK(std::isfinite(v));
    // Bit-identical when solved again.
    const auto again = Solve(mesh, RigExecClothColliders(), settings, p,
                             entering, NoColliders);
    CHECK(std::memcmp(out.data(), again.data(), out.size() * sizeof(float)) ==
          0);
    RigExecClothSettings finer = settings;
    finer.substeps = 32;
    RigExecClothMesh fine;
    CHECK(Build(m, &pins, finer, &fine));
    const auto smooth =
        Solve(fine, RigExecClothColliders(), finer, p, entering, NoColliders);
    CHECK(EdgeStretch(fine, smooth) < worst);
    CHECK(EdgeStretch(fine, smooth) < 0.06f);
}

void
TestSheetLandsOnPlane()
{
    const Mesh cloth = Sheet(9, 8.0f, 3.0f);
    const Mesh floor = Sheet(2, 40.0f, 0.0f);
    RigExecClothSettings settings;
    settings.windowFrames = 30;
    RigExecClothMesh mesh;
    CHECK(Build(cloth, nullptr, settings, &mesh));
    RigExecClothColliders colliders;
    CHECK(RigExecAppendClothCollider(floor.Size(), floor.counts.data(),
                                     floor.counts.size(), floor.indices.data(),
                                     floor.indices.size(), false, &colliders));
    RigExecClothParameters p;
    p.thickness = 0.25f;
    std::vector<std::vector<float>> entering(31, cloth.points);
    const auto out = Solve(mesh, colliders, settings, p, entering,
                           [&](size_t) { return floor.points; });
    float lowest = 1e9f;
    for (size_t i = 0; i < mesh.pointCount; ++i)
        lowest = std::min(lowest, out[3 * i + 1]);
    // It fell the whole way and rests on the floor at the thickness.
    CHECK(lowest > 0.25f - 0.02f);
    CHECK(lowest < 0.6f);
}

void
TestSphereSweepsThroughCurtain()
{
    const int n = 17;
    const Mesh curtain = Curtain(n, 16.0f, 8.0f);
    std::vector<float> pins(curtain.Size(), 0.0f);
    for (int c = 0; c < n; ++c)
        pins[size_t(c)] = 1.0f;
    const float radius = 3.0f;
    const Mesh ball = Sphere(radius, 12, 20);
    RigExecClothSettings settings;
    settings.windowFrames = 24;
    settings.substeps = 12;
    RigExecClothMesh mesh;
    CHECK(Build(curtain, &pins, settings, &mesh));
    RigExecClothColliders colliders;
    CHECK(RigExecAppendClothCollider(ball.Size(), ball.counts.data(),
                                     ball.counts.size(), ball.indices.data(),
                                     ball.indices.size(), false, &colliders));
    RigExecClothParameters p;
    p.thickness = 0.2f;
    p.collisionDepth = radius;
    p.gravity[1] = 0.0f;
    // The ball travels from z = -6 to z = +4 across the window, at y = 2.
    const size_t ticks = 25;
    const auto ballAt = [&](size_t k) {
        std::vector<float> moved = ball.points;
        const float z = -6.0f + 10.0f * float(k) / float(ticks - 1);
        for (size_t i = 0; i < ball.Size(); ++i) {
            moved[3 * i + 1] += 2.0f;
            moved[3 * i + 2] += z;
        }
        return moved;
    };
    std::vector<std::vector<float>> entering(ticks, curtain.points);
    const auto out = Solve(mesh, colliders, settings, p, entering, ballAt);
    // No particle is left inside the (faceted) ball: allow the facet sag.
    const float sag = radius * (1.0f - std::cos(3.14159265f / 20.0f)) + 0.02f;
    size_t inside = 0;
    for (size_t i = 0; i < mesh.pointCount; ++i) {
        const float dx = out[3 * i], dy = out[3 * i + 1] - 2.0f,
                    dz = out[3 * i + 2] - 4.0f;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) < radius - sag)
            ++inside;
    }
    CHECK(inside == 0);
    // And the ball pushed the curtain forward.
    float front = -1e9f;
    for (size_t i = 0; i < mesh.pointCount; ++i)
        front = std::max(front, out[3 * i + 2]);
    CHECK(front > 4.0f);
}

// A closed box of outward triangles.
Mesh
Box(float x, float y, float z, float top)
{
    Mesh m;
    for (int k = 0; k < 8; ++k) {
        m.points.push_back(k & 1 ? x : -x);
        m.points.push_back(k & 2 ? top : top - y);
        m.points.push_back(k & 4 ? z : -z);
    }
    m.counts.assign(6, 4);
    m.indices = {2, 6, 7, 3, 0, 1, 5, 4, 1, 3, 7, 5,
                 0, 4, 6, 2, 4, 5, 7, 6, 0, 2, 3, 1};
    return m;
}

RigExecClothContact
Touch(const Mesh &collider, const std::vector<float> &p, float thickness,
      float depth)
{
    RigExecClothColliders colliders;
    CHECK(RigExecAppendClothCollider(
        collider.Size(), collider.counts.data(), collider.counts.size(),
        collider.indices.data(), collider.indices.size(), false, &colliders));
    RigExecClothGrid grid;
    std::vector<uint64_t> scratch;
    const float *points = collider.points.data();
    RigExecBuildClothGrid(colliders, points, points, std::max(thickness, depth),
                          &grid, &scratch);
    return RigExecClothFindContact(colliders, grid, points, points, 1.0f,
                                   p.data(), thickness, depth);
}

void
TestNearestTriangleDecidesContact()
{
    const auto near = [](float a, float b) { return std::fabs(a - b) < 1e-4f; };
    const auto is = [&](const RigExecClothContact &c, float violation, float x,
                        float y, float z) {
        return c.triangle >= 0 && near(c.violation, violation) &&
               near(c.normal[0], x) && near(c.normal[1], y) &&
               near(c.normal[2], z);
    };
    const Mesh box = Box(5, 10, 5, 0);
    // Clear above the box, by its edge: 1 behind the plane of the side face,
    // whose nearest point is within the depth too.
    CHECK(Touch(box, {4, 2, 0.3f}, 1, 3).triangle < 0);
    // Clear above a plate thinner than the depth: behind its underside.
    CHECK(Touch(Box(5, 0.5f, 5, 0), {1, 1.5f, 0.3f}, 1, 3).triangle < 0);
    // Too close to a face, inside by a face, and past the depth.
    CHECK(is(Touch(box, {1, 0.4f, 0.3f}, 1, 3), 0.6f, 0, 1, 0));
    CHECK(is(Touch(box, {4.5f, -2, 0.3f}, 1, 3), 1.5f, 1, 0, 0));
    CHECK(Touch(box, {1, -4, 0.3f}, 1, 3).triangle < 0);
    // Round an edge and a corner the push is away from the nearest point.
    const float s = std::sqrt(0.5f), r = std::sqrt(1.0f / 3.0f);
    CHECK(is(Touch(box, {5 + 0.5f * s, 0.5f * s, 0.3f}, 1, 3), 0.5f, s, s, 0));
    CHECK(is(Touch(box, {5 + 0.5f * r, 0.5f * r, 5 + 0.5f * r}, 1, 3), 0.5f, r,
             r, r));
    // Sheets that rest clear of the box and of the plate, over their edges,
    // stay where they are.
    for (const float height : {10.0f, 0.5f}) {
        const Mesh collider = Box(5, height, 5, 0);
        Mesh sheet = Sheet(15, 13, 1.5f);
        RigExecClothSettings settings;
        RigExecClothMesh mesh;
        CHECK(Build(sheet, nullptr, settings, &mesh));
        RigExecClothColliders colliders;
        CHECK(RigExecAppendClothCollider(
            collider.Size(), collider.counts.data(), collider.counts.size(),
            collider.indices.data(), collider.indices.size(), false,
            &colliders));
        RigExecClothParameters p;
        p.gravity[1] = 0;
        p.thickness = 1;
        p.collisionDepth = 3;
        const auto out = Solve(mesh, colliders, settings, p,
                               std::vector<std::vector<float>>(6, sheet.points),
                               [&](size_t) { return collider.points; });
        float moved = 0;
        for (size_t i = 0; i < out.size(); ++i)
            moved = std::max(moved, std::fabs(out[i] - sheet.points[i]));
        CHECK(moved < 1e-4f);
    }
}

void
TestInternalDamping()
{
    const int n = 9;
    const Mesh curtain = Curtain(n, 8, 0);
    std::vector<float> pins(curtain.Size(), 0);
    for (int c = 0; c < n; ++c)
        pins[size_t(c)] = 1;
    RigExecClothSettings settings;
    settings.windowFrames = settings.maxWindowFrames = 40;
    const auto built = [&](const std::vector<float> *held, float rate) {
        RigExecClothMesh mesh;
        CHECK(Build(curtain, held, settings, &mesh));
        RigExecClothModel model;
        model.internalDamping = rate;
        std::string why;
        CHECK(RigExecPrepareClothModel(&mesh, model, curtain.points.data(), {},
                                       &why));
        return mesh;
    };
    // One pass over a free sheet: momentum stays, a velocity every point
    // shares stays, and what neighbours have against each other goes.
    const RigExecClothMesh sheet = built(nullptr, 200);
    RigExecClothStep step;
    step.h = 1.0f / 240.0f;
    std::vector<float> v(3 * sheet.pointCount), x = curtain.points;
    for (size_t i = 0; i < v.size(); ++i)
        v[i] = 7 + 10 * std::sin(float(i * i));
    const auto momentum = [&](size_t axis) {
        double sum = 0;
        for (size_t i = 0; i < sheet.pointCount; ++i)
            sum += double(v[3 * i + axis]) / double(sheet.inverseMass[i]);
        return sum;
    };
    const auto spread = [&]() {
        double sum = 0;
        for (size_t c = 0; c < sheet.constraintRest.size(); ++c)
            if (sheet.constraintKind[c] ==
                uint8_t(RigExecClothConstraint::Stretch))
                for (size_t q = 0; q < 3; ++q) {
                    const size_t a = size_t(sheet.constraintEnds[2 * c]);
                    const size_t b = size_t(sheet.constraintEnds[2 * c + 1]);
                    sum += std::pow(double(v[3 * a + q] - v[3 * b + q]), 2);
                }
        return sum;
    };
    const double before[3] = {momentum(0), momentum(1), momentum(2)};
    const double ripples = spread();
    RigExecClothInternalDamping(sheet, step, x.data(), x.data(), v.data());
    for (size_t axis = 0; axis < 3; ++axis)
        CHECK(std::fabs(momentum(axis) - before[axis]) < 1e-2);
    CHECK(spread() < 0.2 * ripples);
    std::fill(v.begin(), v.end(), 3.0f);
    RigExecClothInternalDamping(sheet, step, x.data(), x.data(), v.data());
    CHECK(v == std::vector<float>(v.size(), 3.0f));
    // A pinned end counts with the velocity of its own path: held cloth that
    // moves with its pins is not slowed.
    const RigExecClothMesh held = built(&pins, 200);
    std::vector<float> then = x;
    for (float &p : then)
        p -= 5 * step.h;
    std::fill(v.begin(), v.end(), 5.0f);
    RigExecClothInternalDamping(held, step, x.data(), then.data(), v.data());
    for (const float value : v)
        CHECK(std::fabs(value - 5) < 1e-2f);
    // Nor is a free fall.
    RigExecClothParameters fall;
    fall.damping = 0;
    const std::vector<std::vector<float>> dropped(12, curtain.points);
    const auto undamped = Solve(built(nullptr, 0), RigExecClothColliders(),
                                settings, fall, dropped, NoColliders);
    const auto damped = Solve(sheet, RigExecClothColliders(), settings, fall,
                              dropped, NoColliders);
    CHECK(undamped[1] < curtain.points[1] - 50);
    for (size_t i = 0; i < damped.size(); ++i)
        CHECK(std::fabs(damped[i] - undamped[i]) < 1e-2f);
    // Bar jerked aside and back: the curtain below stills sooner, and without
    // internal damping it takes the same path to the bit as with none asked.
    const size_t ticks = 24;
    std::vector<std::vector<float>> entering(ticks, curtain.points);
    for (size_t k = 2; k < 5; ++k)
        for (size_t i = 0; i < curtain.Size(); ++i)
            entering[k][3 * i + 2] += k == 3 ? 3.0f : 1.5f;
    RigExecClothParameters p;
    p.damping = 0;
    const auto ripple = [&](float rate) {
        const RigExecClothMesh mesh = built(&pins, rate);
        const auto last = Solve(mesh, RigExecClothColliders(), settings, p,
                                entering, NoColliders);
        auto shorter = entering;
        shorter.pop_back();
        const auto earlier = Solve(mesh, RigExecClothColliders(), settings, p,
                                   shorter, NoColliders);
        double sum = 0;
        for (size_t c = 0; c < mesh.constraintRest.size(); ++c) {
            const size_t a = size_t(mesh.constraintEnds[2 * c]);
            const size_t b = size_t(mesh.constraintEnds[2 * c + 1]);
            for (size_t q = 0; q < 3; ++q)
                sum += std::pow(double((last[3 * a + q] - earlier[3 * a + q]) -
                                       (last[3 * b + q] - earlier[3 * b + q])),
                                2);
        }
        return sum;
    };
    CHECK(ripple(100) < 0.25 * ripple(0));
    RigExecClothMesh none;
    CHECK(Build(curtain, &pins, settings, &none));
    CHECK(Solve(none, RigExecClothColliders(), settings, p, entering,
                NoColliders) == Solve(built(&pins, 0), RigExecClothColliders(),
                                      settings, p, entering, NoColliders));
    // A compiled rig carries it, and one without it has the bytes it had.
    RigExecClothCompiledData data;
    data.pointCount = uint32_t(curtain.Size());
    data.counts = curtain.counts;
    data.indices = curtain.indices;
    data.rest = curtain.points;
    std::vector<uint8_t> plain, rubbed;
    RigExecEncodeClothCompiledData(data, &plain);
    data.model.internalDamping = 300;
    RigExecEncodeClothCompiledData(data, &rubbed);
    CHECK(rubbed.size() == plain.size() + sizeof(float));
    RigExecClothCompiledData decoded;
    std::string why;
    CHECK(RigExecDecodeClothCompiledData(rubbed.data(), rubbed.size(), &decoded,
                                         &why));
    CHECK(decoded == data);
    CHECK(RigExecDecodeClothCompiledData(plain.data(), plain.size(), &decoded,
                                         &why));
    CHECK(decoded.model.internalDamping == 0);
    CHECK(data.model.Empty() && data.model.CpuOnly());
    // It has to be a rate.
    for (const float bad : {-1.0f, std::nanf("")}) {
        RigExecClothMesh mesh;
        CHECK(Build(curtain, nullptr, settings, &mesh));
        RigExecClothModel model;
        model.internalDamping = bad;
        CHECK(!RigExecPrepareClothModel(&mesh, model, curtain.points.data(), {},
                                        &why));
    }
}

void
TestFollowsInput()
{
    const Mesh m = Curtain(6, 5.0f, 2.0f);
    RigExecClothSettings settings;
    RigExecClothParameters p;
    std::vector<std::vector<float>> entering;
    for (int k = 0; k < 10; ++k) {
        std::vector<float> moved = m.points;
        for (size_t i = 0; i < m.Size(); ++i)
            moved[3 * i] += 0.3f * float(k * k);
        entering.push_back(moved);
    }
    // Every particle pinned: exactly the input.
    std::vector<float> all(m.Size(), 1.0f);
    RigExecClothMesh pinned;
    CHECK(Build(m, &all, settings, &pinned));
    auto out = Solve(pinned, RigExecClothColliders(), settings, p, entering,
                     NoColliders);
    CHECK(std::memcmp(out.data(), entering.back().data(),
                      out.size() * sizeof(float)) == 0);
    // Full attraction: the input, to rounding.
    RigExecClothMesh free;
    CHECK(Build(m, nullptr, settings, &free));
    p.attract = 1.0f;
    out = Solve(free, RigExecClothColliders(), settings, p, entering,
                NoColliders);
    for (size_t i = 0; i < out.size(); ++i)
        CHECK(std::fabs(out[i] - entering.back()[i]) < 1e-4f);
    // One tick is the input.
    p.attract = 0.0f;
    out = Solve(free, RigExecClothColliders(), settings, p,
                std::vector<std::vector<float>>{entering.back()}, NoColliders);
    CHECK(std::memcmp(out.data(), entering.back().data(),
                      out.size() * sizeof(float)) == 0);
}

void
TestCarriedRigidly()
{
    // Constant input velocity, no gravity, no damping: the cloth starts
    // moving with its input and stays with it.
    const Mesh m = Curtain(7, 6.0f, 3.0f);
    RigExecClothSettings settings;
    RigExecClothParameters p;
    p.gravity[1] = 0.0f;
    p.damping = 0.0f;
    std::vector<std::vector<float>> entering;
    for (int k = 0; k < 20; ++k) {
        std::vector<float> moved = m.points;
        for (size_t i = 0; i < m.Size(); ++i) {
            moved[3 * i] += 0.5f * float(k);
            moved[3 * i + 2] -= 0.25f * float(k);
        }
        entering.push_back(moved);
    }
    RigExecClothMesh mesh;
    CHECK(Build(m, nullptr, settings, &mesh));
    const auto out = Solve(mesh, RigExecClothColliders(), settings, p, entering,
                           NoColliders);
    for (size_t i = 0; i < out.size(); ++i)
        CHECK(std::fabs(out[i] - entering.back()[i]) < 1e-3f);
}

// A 17 x 17 curtain at z = 0 pinned along its top, and a radius-6 ball that
// rolls into it from behind, holds 3 past the curtain's plane, and leaves.
struct PushThrough {
    static constexpr int kFrames = 70;
    Mesh curtain = Curtain(17, 24.0f, 30.0f);
    Mesh ball = Sphere(6.0f, 12, 24);
    std::vector<float> pins;
    std::vector<std::vector<float>> balls;
    PushThrough()
    {
        pins.assign(curtain.Size(), 0.0f);
        for (int c = 0; c < 17; ++c)
            pins[size_t(c)] = 1.0f;
        for (int k = 0; k < kFrames; ++k) {
            balls.push_back(ball.points);
            for (size_t i = 0; i < ball.Size(); ++i) {
                balls.back()[3 * i + 1] += 18.0f;
                balls.back()[3 * i + 2] += BallZ(k);
            }
        }
    }
    static float BallZ(int k)
    {
        const auto ease = [](float u) {
            u = std::min(1.0f, std::max(0.0f, u));
            return u * u * (3 - 2 * u);
        };
        if (k < 30)
            return -20.0f + 23.0f * ease(float(k - 10) / 20.0f);
        return 3.0f - 23.0f * ease(float(k - 45) / 20.0f);
    }
};

void
TestClearOfColliders()
{
    PushThrough scene;
    RigExecClothMesh mesh;
    CHECK(Build(scene.curtain, &scene.pins, RigExecClothSettings(), &mesh));
    RigExecClothColliders colliders;
    CHECK(RigExecAppendClothCollider(
        scene.ball.Size(), scene.ball.counts.data(), scene.ball.counts.size(),
        scene.ball.indices.data(), scene.ball.indices.size(), false,
        &colliders));
    RigExecClothGrid grid;
    std::vector<uint64_t> scratch;
    // Behind the curtain, through it, and on the far side of it.
    for (int k = 0; k < PushThrough::kFrames; ++k) {
        const float z = PushThrough::BallZ(k);
        const bool cuts = std::fabs(z) < 6.0f;
        const bool clear = RigExecClothClearOfColliders(
            mesh, colliders, scene.curtain.points.data(),
            scene.balls[size_t(k)].data(), &grid, &scratch);
        // Within a facet's sag of the radius either answer is right.
        if (std::fabs(std::fabs(z) - 6.0f) > 0.3f)
            CHECK(clear == !cuts);
    }
    // No colliders: always clear.
    CHECK(RigExecClothClearOfColliders(mesh, RigExecClothColliders(),
                                       scene.curtain.points.data(), nullptr,
                                       &grid, &scratch));
}

// Fraction of the curtain points within reach of the ball that lie on its
// far (+z) side: the side the ball pushed them to.
float
AheadOfBall(const std::vector<float> &x, float z)
{
    size_t near = 0, ahead = 0;
    for (size_t i = 0; i < x.size() / 3; ++i) {
        const float dx = x[3 * i], dy = x[3 * i + 1] - 18.0f,
                    dz = x[3 * i + 2] - z;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) > 8.0f)
            continue;
        ++near;
        if (dz > 0.0f)
            ++ahead;
    }
    return near ? float(ahead) / float(near) : 1.0f;
}

void
TestWindowStartsBeforeContact()
{
    PushThrough scene;
    RigExecClothColliders colliders;
    CHECK(RigExecAppendClothCollider(
        scene.ball.Size(), scene.ball.counts.data(), scene.ball.counts.size(),
        scene.ball.indices.data(), scene.ball.indices.size(), false,
        &colliders));
    RigExecClothParameters p;
    p.damping = 2.0f;
    std::vector<RigExecClothTick> all(PushThrough::kFrames);
    for (int k = 0; k < PushThrough::kFrames; ++k) {
        all[size_t(k)].entering = scene.curtain.points.data();
        all[size_t(k)].colliders = scene.balls[size_t(k)].data();
        all[size_t(k)].parameters = p;
    }
    // Solves frame t over the history a window may read, from its start.
    const auto solve = [&](const RigExecClothMesh &mesh,
                           const RigExecClothSettings &s, int t,
                           size_t *startOut) {
        const int history = RigExecClothHistoryFrames(s);
        const size_t first = size_t(std::max(0, t - history));
        const RigExecClothTick *ticks = all.data() + first;
        const size_t count = size_t(t) + 1 - first;
        const size_t start =
            RigExecClothWindowStart(mesh, colliders, s, ticks, count);
        if (startOut)
            *startOut = first + start;
        RigExecClothWorkspace ws;
        std::vector<float> out(3 * mesh.pointCount);
        CHECK(RigExecSolveCloth(mesh, colliders, s, ticks + start,
                                count - start, 1.0 / 24.0, &ws, out.data()));
        return out;
    };
    RigExecClothSettings reach;
    reach.windowFrames = 12;
    reach.maxWindowFrames = 64;
    RigExecClothSettings fixed = reach;
    fixed.maxWindowFrames = reach.windowFrames;
    RigExecClothMesh mesh;
    CHECK(Build(scene.curtain, &scene.pins, reach, &mesh));
    // Before any contact the window is its own length.
    size_t start = 0;
    solve(mesh, reach, 20, &start);
    CHECK(start == 8);
    // With the ball held past the curtain's plane at the window's first
    // frame, the window starts before the ball reached the curtain.
    solve(mesh, reach, 44, &start);
    CHECK(start < 32);
    CHECK(std::fabs(PushThrough::BallZ(int(start))) >= 6.0f);
    // Turned off, it does not reach back.
    solve(mesh, fixed, 44, &start);
    CHECK(start == 32);
    // The first contact fixes the start before it by a full settling
    // interval, even while the nominal start is still outside the ball.
    // Otherwise each frame replays a different startup transient into the
    // same contact and the curtain jitters while the collider holds still.
    size_t contactStart = 0;
    solve(mesh, reach, 30, &contactStart);
    size_t firstContact = 0;
    RigExecClothGrid grid;
    std::vector<uint64_t> scratch;
    while (firstContact < all.size() &&
           RigExecClothClearOfColliders(
               mesh, colliders, all[firstContact].entering,
               all[firstContact].colliders, &grid, &scratch))
        ++firstContact;
    CHECK(firstContact < all.size());
    CHECK(contactStart + size_t(reach.windowFrames) < firstContact);
    for (int t = 31; t <= 46; ++t) {
        const auto got = solve(mesh, reach, t, &start);
        CHECK(start == contactStart);
        RigExecClothWorkspace ws;
        std::vector<float> continuous(got.size());
        CHECK(RigExecSolveCloth(
            mesh, colliders, reach, all.data() + contactStart,
            size_t(t) + 1 - contactStart, 1.0 / 24.0, &ws, continuous.data()));
        CHECK(std::memcmp(got.data(), continuous.data(),
                          got.size() * sizeof(float)) == 0);
    }
    // Frame after frame the curtain stays on the side the ball pushed it to;
    // a window that starts with the ball inside the curtain drops it behind.
    float worstReach = 1.0f, worstFixed = 1.0f;
    for (int t = 30; t <= 46; ++t) {
        const float z = PushThrough::BallZ(t);
        worstReach = std::min(worstReach,
                              AheadOfBall(solve(mesh, reach, t, nullptr), z));
        worstFixed = std::min(worstFixed,
                              AheadOfBall(solve(mesh, fixed, t, nullptr), z));
    }
    std::printf("curtain ahead of the ball, worst frame: reaching back %.2f, "
                "fixed window %.2f\n",
                worstReach, worstFixed);
    CHECK(worstReach > 0.5f);
    CHECK(worstFixed < 0.5f);
}

void
TestRefusals()
{
    const Mesh m = Curtain(4, 3.0f, 1.0f);
    RigExecClothSettings settings;
    RigExecClothMesh mesh;
    CHECK(Build(m, nullptr, settings, &mesh));
    RigExecClothParameters p;
    p.damping = std::nanf("");
    std::vector<std::vector<float>> entering(
        3, m.Size() ? m.points : std::vector<float>());
    bool ok = true;
    const auto out = Solve(mesh, RigExecClothColliders(), settings, p, entering,
                           NoColliders, &ok);
    CHECK(!ok);
    CHECK(std::memcmp(out.data(), entering.back().data(),
                      out.size() * sizeof(float)) == 0);
}

RigExecClothModel
MaterialModel(const RigExecClothMesh &mesh, const Mesh &m,
              const RigExecClothProfile &profile)
{
    RigExecClothModel model;
    model.profiles.push_back(profile);
    for (int32_t vertex : mesh.triangles) {
        model.triangleUV.push_back(m.points[3 * size_t(vertex)]);
        model.triangleUV.push_back(m.points[3 * size_t(vertex) + 1]);
    }
    return model;
}

void
TestForceResponseAndDirectionalMaterial()
{
    RigExecClothProfile p;
    p.minStrength = 2;
    p.maxStrength = 10;
    p.forceCurve = {0, 0, 100, 1};
    const auto sample = RigExecClothVertex(0);
    CHECK(RigExecClothStrength(p, sample, 50) == 6);
    CHECK(RigExecClothStrength(p, sample, 200) == 10);
    p.forceCurve = {0, 1, 100, 0};
    CHECK(RigExecClothStrength(p, sample, 200) == 2);
    p.maps[ClothMask] = {0};
    CHECK(RigExecClothStrength(p, sample, 50) == 0);

    const Mesh m = Curtain(2, 1, 1);
    RigExecClothSettings settings;
    RigExecClothMesh mesh;
    CHECK(Build(m, nullptr, settings, &mesh));
    p = RigExecClothProfile();
    p.kind = RigExecClothProfileKind::Stretch;
    p.warp = 100;
    p.weft = .01f;
    p.compliance = .001f;
    auto model = MaterialModel(mesh, m, p);
    std::string why;
    CHECK(RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    RigExecClothStep step;
    step.h = 1.0f / 24;
    float correction[2] = {0, 0};
    for (int axis = 0; axis < 2; ++axis) {
        std::vector<float> x = m.points;
        for (size_t i = 0; i < m.Size(); ++i)
            x[3 * i + size_t(axis)] *= 2;
        std::vector<float> lambda(mesh.constraintRest.size());
        for (size_t c = 0; c < mesh.constraintRest.size(); ++c) {
            const size_t a = size_t(mesh.constraintEnds[2 * c]),
                         b = size_t(mesh.constraintEnds[2 * c + 1]);
            if (mesh.constraintKind[c] != 0 ||
                std::abs(m.points[3 * a + size_t(axis)] -
                         m.points[3 * b + size_t(axis)]) != 1 ||
                m.points[3 * a + size_t(1 - axis)] !=
                    m.points[3 * b + size_t(1 - axis)])
                continue;
            const float before =
                std::abs(x[3 * a + size_t(axis)] - x[3 * b + size_t(axis)]);
            RigExecClothProjectConstraint(mesh, step, c, x.data(),
                                          lambda.data());
            correction[axis] = before - std::abs(x[3 * a + size_t(axis)] -
                                                 x[3 * b + size_t(axis)]);
            break;
        }
    }
    CHECK(correction[0] > 10 * correction[1]);

    p.kind = RigExecClothProfileKind::Damping;
    p.minStrength = p.maxStrength = 10;
    p.warp = 1;
    p.weft = p.normal = 0;
    model = MaterialModel(mesh, m, p);
    CHECK(RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    std::vector<float> x = m.points, previous = m.points,
                       velocity(m.points.size());
    for (size_t i = 0; i < m.Size(); ++i) {
        x[3 * i] = -m.points[3 * i + 1];
        x[3 * i + 1] = m.points[3 * i];
        previous[3 * i] = x[3 * i] - .1f;
        previous[3 * i + 1] = x[3 * i + 1] - .1f;
    }
    step.h = .1f;
    RigExecClothVelocity(mesh, step, 0, x.data(), previous.data(),
                         velocity.data());
    CHECK(std::abs(velocity[0] - 1) < 1e-5f);
    CHECK(std::abs(velocity[1] - std::exp(-1.0f)) < 1e-5f);
}

void
TestHardSoftBarycentricAttachments()
{
    const Mesh m = Curtain(2, 2, 2);
    RigExecClothSettings settings;
    RigExecClothMesh mesh;
    CHECK(Build(m, nullptr, settings, &mesh));
    mesh.inverseMass.assign(m.Size(), 1);
    RigExecClothProfile p;
    p.kind = RigExecClothProfileKind::Attachment;
    RigExecClothSample a, b = RigExecClothVertex(3);
    a.vertices = {{0, 1, 2}};
    a.weights = {{.2f, .3f, .5f}};
    p.source = {a};
    p.target = {b};
    p.restLength = 0;
    p.compliance = 1;
    RigExecClothModel model;
    model.profiles = {p};
    std::string why;
    CHECK(RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    RigExecClothStep step;
    step.h = 1.0f / 24;
    step.t = 1;
    RigExecClothTick tick;
    tick.entering = m.points.data();
    float separation[2];
    for (int hard = 0; hard < 2; ++hard) {
        mesh.model.profiles[0].hard = hard != 0;
        std::vector<float> x = m.points;
        float lambda = 0;
        RigExecClothBindings(mesh, step, settings, tick, tick, x.data(),
                             &lambda);
        float pa[3], pb[3], d[3];
        RigExecClothSamplePoint(a, x.data(), pa);
        RigExecClothSamplePoint(b, x.data(), pb);
        cloth_detail::Sub(pa, pb, d);
        separation[hard] = cloth_detail::Length(d);
        for (size_t axis = 0; axis < 3; ++axis) {
            float change = 0;
            for (size_t i = 0; i < m.Size(); ++i)
                change += x[3 * i + axis] - m.points[3 * i + axis];
            CHECK(std::abs(change) < 1e-5f);
        }
    }
    CHECK(separation[0] > .1f);
    CHECK(separation[1] < 1e-5f);
}

void
TestSelfContactKeepsAttachments()
{
    Mesh m;
    m.points = {-2,   -2,   0,   2,   -2,   0,   0, 2,   0,
                -.5f, -.5f, .1f, .5f, -.5f, .1f, 0, .5f, .1f};
    m.counts = {3, 3};
    m.indices = {0, 1, 2, 3, 4, 5};
    RigExecClothMesh mesh;
    RigExecClothSettings settings;
    CHECK(Build(m, nullptr, settings, &mesh));
    RigExecClothProfile attachment;
    attachment.kind = RigExecClothProfileKind::Attachment;
    attachment.hard = true;
    attachment.restLength = .1f;
    attachment.source = {RigExecClothVertex(3)};
    RigExecClothSample target;
    target.vertices = {{0, 1, 2}};
    target.weights = {{.4375f, .1875f, .375f}};
    attachment.target = {target};
    RigExecClothProfile contact;
    contact.kind = RigExecClothProfileKind::SelfCollision;
    contact.hard = true;
    contact.thickness = .3f;
    contact.friction = 0;
    contact.sourceMask = {1, 1, 1, 0, 0, 0};
    contact.targetMask = {0, 0, 0, 1, 1, 1};
    RigExecClothModel model;
    model.profiles = {attachment, contact};
    std::string why;
    CHECK(RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    std::vector<float> x = m.points;
    RigExecClothStep step;
    step.h = 1.0f / 24;
    step.t = 1;
    step.depth = 2;
    RigExecClothWorkspace ws;
    // An attachment exists and remains in the solve, yet its two regions
    // still receive contact impulses.
    RigExecClothSelfContacts(mesh, step, m.points.data(), &ws, x.data());
    CHECK(mesh.model.profiles[0].kind == RigExecClothProfileKind::Attachment);
    CHECK(x[3 * 3 + 2] > m.points[3 * 3 + 2]);
    CHECK(!ws.selfLambda.empty());
    for (size_t axis = 0; axis < 3; ++axis) {
        float momentum = 0;
        for (size_t i = 0; i < m.Size(); ++i)
            momentum += (x[3 * i + axis] - m.points[3 * i + axis]) /
                        mesh.inverseMass[i];
        CHECK(std::abs(momentum) < 1e-4f);
    }
}

void
TestMaterialCompiledRigRoundTrip()
{
    RigExecClothCompiledData compiledRig;
    const Mesh m = Curtain(2, 2, 2);
    compiledRig.pointCount = uint32_t(m.Size());
    compiledRig.rest = m.points;
    compiledRig.counts = m.counts;
    compiledRig.indices = m.indices;
    RigExecClothProfile profile;
    profile.kind = RigExecClothProfileKind::Bend;
    profile.forceCurve = {0, 1, 100, 0};
    profile.minStrength = .2f;
    profile.maps[ClothMask] = {1, .5f, .25f, 0};
    compiledRig.model.profiles = {profile};
    std::vector<uint8_t> bytes;
    RigExecEncodeClothCompiledData(compiledRig, &bytes);
    RigExecClothCompiledData decoded;
    std::string why;
    CHECK(RigExecDecodeClothCompiledData(bytes.data(), bytes.size(), &decoded,
                                         &why));
    CHECK(decoded == compiledRig);
    RigExecClothPrepared prepared;
    CHECK(RigExecPrepareCloth(decoded, &prepared, &why));
    bytes.pop_back();
    CHECK(!RigExecDecodeClothCompiledData(bytes.data(), bytes.size(), &decoded,
                                          &why));
    // RCL2 was never written by a released format: refused.
    compiledRig.model = RigExecClothModel();
    RigExecEncodeClothCompiledData(compiledRig, &bytes);
    CHECK(bytes[3] == '3');
    bytes.resize(bytes.size() - 8);
    bytes[3] = '2';
    CHECK(!RigExecDecodeClothCompiledData(bytes.data(), bytes.size(), &decoded,
                                          &why) &&
          why == "not a cloth mover compiled rig");
}

// A curtain pinned at its top on a bar that sways, brushed by a ball that
// moves through: \p ticks packets, each its own object.
RigExecWindowRing
SwayingTicks(const RigExecClothCompiledData &compiledRig, const Mesh &ball,
             int ticks, float reach = 1.5f)
{
    RigExecWindowRing out;
    for (int k = 0; k < ticks; ++k) {
        const float t = float(k) / 24.0f;
        std::vector<float> cloth = compiledRig.rest, moved = ball.points;
        for (size_t i = 0; i < cloth.size(); i += 3)
            cloth[i] += reach * std::sin(3.0f * t);
        for (size_t i = 0; i < moved.size(); i += 3)
            moved[i + 2] += -4.0f + 3.0f * t;
        RigExecClothParameters p;
        p.gravity[1] = -9.81f * (1.0f + 0.1f * std::sin(t));
        p.thickness = 0.05f;
        p.collisionDepth = 0.2f;
        auto packet = std::make_shared<RigExecWindowPacket>();
        CHECK(RigExecClothPacket(compiledRig, cloth.data(), cloth.size() / 3,
                                 {moved.data()}, {moved.size() / 3}, p,
                                 packet.get()));
        out.push_back(packet);
    }
    return out;
}

// A solve that continues from a kept state returns the bits of a solve from
// the window's first tick, in whatever order frames are asked for, and does
// only the ticks that are new.
void
TestCarriedStateMatchesWholeSolve()
{
    const Mesh curtain = Curtain(9, 2.0f, 2.0f), ball = Sphere(0.6f, 6, 8);
    RigExecClothCompiledData compiledRig;
    compiledRig.pointCount = uint32_t(curtain.Size());
    compiledRig.rest = curtain.points;
    compiledRig.counts = curtain.counts;
    compiledRig.indices = curtain.indices;
    compiledRig.pins.assign(curtain.Size(), 0.0f);
    std::fill(compiledRig.pins.begin(), compiledRig.pins.begin() + 9, 1.0f);
    compiledRig.colliders.push_back(
        {"/Ball", uint32_t(ball.Size()), ball.counts, ball.indices, false});
    compiledRig.settings.windowFrames = compiledRig.settings.maxWindowFrames =
        80;
    compiledRig.settings.substeps = 4;
    // With and without a material model: a soft contact and self-contact.
    for (const bool model : {false, true}) {
        if (model) {
            RigExecClothProfile contact, self;
            contact.kind = RigExecClothProfileKind::Collision;
            contact.compliance = 1e-3f;
            contact.thickness = 0.05f;
            contact.twoSided = false;
            self.kind = RigExecClothProfileKind::SelfCollision;
            self.thickness = 0.02f;
            compiledRig.model.profiles = {contact, self};
        }
        RigExecClothPrepared prepared;
        std::string why;
        CHECK(RigExecPrepareCloth(compiledRig, &prepared, &why));
        const RigExecWindowRing all = SwayingTicks(compiledRig, ball, 61);
        const auto whole = [&](const RigExecWindowRing &ticks) {
            std::vector<const RigExecWindowPacket *> packets;
            for (const auto &tick : ticks)
                packets.push_back(tick.get());
            std::vector<float> out(3 * curtain.Size());
            CHECK(RigExecClothSolvePackets(prepared, packets.data(),
                                           packets.size(), out.data(), &why));
            return out;
        };
        const auto upTo = [&](int frame) {
            return RigExecWindowRing(all.begin(), all.begin() + frame + 1);
        };
        std::vector<float> out(3 * curtain.Size());
        const auto solve = [&](RigExecClothCarry *carry,
                               const RigExecWindowRing &ticks) {
            size_t solved = 0;
            CHECK(carry->Solve(prepared, ticks, out.data(), &why, &solved));
            const std::vector<float> expected = whole(ticks);
            CHECK(std::memcmp(out.data(), expected.data(),
                              out.size() * sizeof(float)) == 0);
            return solved;
        };
        RigExecClothCarry carry;
        CHECK(solve(&carry, upTo(0)) == 0);
        for (int frame = 1; frame <= 60; ++frame)
            CHECK(solve(&carry, upTo(frame)) == 1);
        // Back and forth, and the same frame again: nothing left to solve.
        for (const int frame : {60, 12, 47, 1, 59, 30})
            CHECK(solve(&carry, upTo(frame)) == 0);
        // Equal ticks held by other objects count as the same.
        CHECK(solve(&carry, SwayingTicks(compiledRig, ball, 41)) == 0);
        // A drag at an earlier frame changes the newest tick alone, over and
        // over, and the longer history stands after it.
        for (int drag = 0; drag < 3; ++drag) {
            RigExecWindowRing dragged = upTo(25);
            dragged.back() =
                SwayingTicks(compiledRig, ball, 26, 2.0f + drag).back();
            CHECK(solve(&carry, dragged) == 1);
        }
        CHECK(solve(&carry, upTo(60)) == 0);
        // An edit half way keeps the ticks before it.
        RigExecWindowRing edited = all;
        const RigExecWindowRing other =
            SwayingTicks(compiledRig, ball, 61, 0.5f);
        std::copy(other.begin() + 31, other.end(), edited.begin() + 31);
        CHECK(solve(&carry, edited) == 30);
        // A jump into a history nothing is kept of solves it whole, and a
        // copy goes its own way from there.
        RigExecClothCarry jumped;
        CHECK(solve(&jumped, upTo(40)) == 40);
        RigExecClothCarry copied = jumped;
        CHECK(solve(&copied, upTo(41)) == 1);
        CHECK(solve(&jumped, upTo(20)) == 0);
        // Past its byte limit it keeps every second state, then every
        // fourth, and solves the few ticks in between.
        RigExecClothCarry small(20 * 6 * curtain.Size() * sizeof(float));
        for (int frame = 1; frame <= 60; ++frame) {
            CHECK(solve(&small, upTo(frame)) == 1);
            CHECK(small.GetKeptCount() <= 20);
        }
        for (const int frame : {12, 47, 1, 59, 30})
            CHECK(solve(&small, upTo(frame)) <= 3);
        // A history that starts elsewhere shares nothing.
        CHECK(solve(&copied, RigExecWindowRing(all.begin() + 5, all.end())) ==
              55);
    }
}

// A full window moves with the frame: each is solved whole and only its last
// two states are kept, which serve a drag there.
void
TestCarriedStateOfAMovingWindow()
{
    const Mesh curtain = Curtain(5, 1.0f, 1.0f), ball = Sphere(0.3f, 4, 6);
    RigExecClothCompiledData compiledRig;
    compiledRig.pointCount = uint32_t(curtain.Size());
    compiledRig.rest = curtain.points;
    compiledRig.counts = curtain.counts;
    compiledRig.indices = curtain.indices;
    compiledRig.colliders.push_back(
        {"/Ball", uint32_t(ball.Size()), ball.counts, ball.indices, false});
    compiledRig.settings.windowFrames = compiledRig.settings.maxWindowFrames =
        8;
    RigExecClothPrepared prepared;
    std::string why;
    CHECK(RigExecPrepareCloth(compiledRig, &prepared, &why));
    const RigExecWindowRing all = SwayingTicks(compiledRig, ball, 30);
    RigExecClothCarry carry;
    std::vector<float> out(3 * curtain.Size());
    for (int frame = 10; frame < 30; ++frame) {
        size_t solved = 0;
        CHECK(carry.Solve(
            prepared,
            RigExecWindowRing(all.begin() + frame - 8, all.begin() + frame + 1),
            out.data(), &why, &solved));
        CHECK(solved == 8);
        CHECK(carry.GetKeptCount() == 2);
    }
    RigExecWindowRing dragged(all.end() - 9, all.end());
    dragged.back() = SwayingTicks(compiledRig, ball, 30, 3.0f).back();
    size_t solved = 0;
    CHECK(carry.Solve(prepared, dragged, out.data(), &why, &solved));
    CHECK(solved == 1);
}

void
TestEdgeContactAndModelValidation()
{
    Mesh m;
    // Overlapping triangle interiors, with all six vertices outside the
    // other triangle: only edge/edge contact can separate the layers.
    m.points = {-2, -1, 0,   2, -1, 0,   0, 2, 0,
                -2, 1,  .1f, 0, -2, .1f, 2, 1, .1f};
    m.counts = {3, 3};
    m.indices = {0, 1, 2, 3, 4, 5};
    RigExecClothMesh mesh;
    RigExecClothSettings settings;
    CHECK(Build(m, nullptr, settings, &mesh));
    RigExecClothProfile contact;
    contact.kind = RigExecClothProfileKind::SelfCollision;
    contact.hard = true;
    contact.thickness = .2f;
    contact.friction = 0;
    RigExecClothModel model;
    model.profiles = {contact};
    std::string why;
    CHECK(RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    RigExecClothStep step;
    step.h = 1.0f / 24;
    step.depth = .4f;
    RigExecClothWorkspace ws;
    auto x = m.points;
    RigExecClothSelfContacts(mesh, step, m.points.data(), &ws, x.data());
    CHECK(!ws.selfLambda.empty());
    bool edge = false;
    for (const auto &entry : ws.selfLambda)
        edge = edge || (entry.first[3] >= 0 && entry.second > 0);
    CHECK(edge);
    float separation = 0;
    for (size_t i = 0; i < 3; ++i)
        separation += x[3 * (i + 3) + 2] - x[3 * i + 2];
    CHECK(separation > .3f);
    model.profiles[0].warp = 2;
    CHECK(!RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    model.triangleUV.assign(12, 0);
    CHECK(!RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
    model.triangleUV.clear();
    model.profiles[0].warp = 1;
    model.profiles[0].restLength = -.5f;
    CHECK(!RigExecPrepareClothModel(&mesh, model, m.points.data(), {}, &why));
}

} // namespace

int
main()
{
    TestTopology();
    TestPinnedCurtainHangs();
    TestSheetLandsOnPlane();
    TestSphereSweepsThroughCurtain();
    TestNearestTriangleDecidesContact();
    TestInternalDamping();
    TestFollowsInput();
    TestCarriedRigidly();
    TestClearOfColliders();
    TestWindowStartsBeforeContact();
    TestRefusals();
    TestForceResponseAndDirectionalMaterial();
    TestHardSoftBarycentricAttachments();
    TestSelfContactKeepsAttachments();
    TestMaterialCompiledRigRoundTrip();
    TestEdgeContactAndModelValidation();
    TestCarriedStateMatchesWholeSolve();
    TestCarriedStateOfAMovingWindow();
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("testRigExecClothKernel: ok\n");
    return 0;
}
