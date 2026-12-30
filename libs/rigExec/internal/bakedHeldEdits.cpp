#include "rigExec/internal/bakedHeldEdits.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/oracleInputs.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecScene/geometryProgram.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

using namespace pxr;

namespace rigExec {

namespace {

using Baked = RigExecBakedProgramImpl;
using Pinned = RigExecBakedPinnedValue;

/// Offsets by point: in point order, each point once.
struct Offsets {
    std::vector<int> points;
    std::vector<GfVec3f> offsets;
};

/// \p from in point order, each point once: a point listed twice is summed, as
/// the ops do and as RigExecAddShapeDeltas authors it.
Offsets
Sorted(Offsets from)
{
    const std::vector<int> &points = from.points;
    if (std::adjacent_find(points.begin(), points.end(),
                           std::greater_equal<int>()) == points.end())
        return from;
    std::vector<size_t> order(points.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::stable_sort(order.begin(), order.end(),
                     [&](size_t a, size_t b) { return points[a] < points[b]; });
    bool repeats = false;
    for (size_t k = 1; k < order.size(); ++k)
        repeats = repeats || points[order[k]] == points[order[k - 1]];
    Offsets sorted;
    for (const size_t k : order) {
        if (sorted.points.empty() || sorted.points.back() != points[k]) {
            sorted.points.push_back(points[k]);
            sorted.offsets.push_back(repeats ? GfVec3f(0.0f) + from.offsets[k]
                                             : from.offsets[k]);
        } else {
            sorted.offsets.back() += from.offsets[k];
        }
    }
    return sorted;
}

/// \p base with \p added, without the points that leaves at no offset.
Offsets
Sum(const Offsets &base, const Offsets &added)
{
    Offsets sum;
    sum.points.reserve(base.points.size() + added.points.size());
    sum.offsets.reserve(sum.points.capacity());
    const auto put = [&sum](int point, const GfVec3f &offset) {
        if (offset[0] == 0.0f && offset[1] == 0.0f && offset[2] == 0.0f)
            return;
        sum.points.push_back(point);
        sum.offsets.push_back(offset);
    };
    size_t b = 0;
    for (size_t a = 0; a < added.points.size(); ++a) {
        const int point = added.points[a];
        for (; b < base.points.size() && base.points[b] < point; ++b)
            put(base.points[b], base.offsets[b]);
        GfVec3f old(0.0f);
        if (b < base.points.size() && base.points[b] == point)
            old = base.offsets[b++];
        put(point, old + added.offsets[a]);
    }
    for (; b < base.points.size(); ++b)
        put(base.points[b], base.offsets[b]);
    return sum;
}

/// One sparse shape: who reads it, and its arrays.
struct Shape {
    SdfPath offsetsPath, indicesPath;
    std::vector<Pinned> owners;
    size_t points = 0;
    std::string refused;
    VtVec3fArray offsets;
    VtIntArray indices;
    std::shared_ptr<RigExecBlendSampleLayout> layout;
};

const Baked::GeomRevision &
RevisionOf(const Baked &B, const Pinned &owner)
{
    return B.chains[size_t(owner.chain)].revisions[size_t(owner.revision)];
}

template <class T>
bool
ReadStatic(const Baked &B, const SdfPath &path, T *value)
{
    const UsdAttribute attribute = B.stage->GetAttributeAtPath(path);
    if (!attribute)
        return false;
    if (attribute.HasAuthoredConnections() || attribute.HasSpline() ||
        attribute.GetNumTimeSamples() != 0)
        return false;
    attribute.Get(value, UsdTimeCode::Default());
    return true;
}

/// Whether the arrays \p held was made over are the stage's still.
bool
StageStands(const Baked &B, const RigExecBakedHeldEdits &held)
{
    const auto same = [&B](const SdfPath &path, auto now, const VtValue &then) {
        using T = decltype(now);
        return then.IsHolding<T>() && ReadStatic(B, path, &now) &&
               RigExecBakedHeadValueSame(VtValue(now), then);
    };
    for (const auto &[path, then] : held.stage)
        if (!(then.IsHolding<VtIntArray>() ? same(path, VtIntArray(), then)
                                           : same(path, VtVec3fArray(), then)))
            return false;
    return true;
}

/// Reads what the stage says of \p shape.
void
ReadShape(const Baked &B, Shape *shape)
{
    if (B.upstream.count(shape->offsetsPath) ||
        B.upstream.count(shape->indicesPath)) {
        shape->refused = "an upstream value stands on its offsets";
        return;
    }
    if (!ReadStatic(B, shape->offsetsPath, &shape->offsets) ||
        !ReadStatic(B, shape->indicesPath, &shape->indices))
        shape->refused = "its offsets are animated or connected";
}

/// Whether a program can take \p shape's arrays where \p owner reads them:
/// looked up each frame, or captured and replaced in place.
bool
Placeable(const Baked &B, const Shape &shape, const Pinned &owner)
{
    const auto &revision = RevisionOf(B, owner);
    const int at =
        RigExecBakedOpSampleOf(revision, owner.channel, owner.sample);
    if (!revision.blendChunked || at < 0)
        return false;
    const auto &op = revision.opBlendSamples[size_t(owner.channel)][size_t(at)];
    if (op.sparse >= 0)
        return true;
    if (!op.layout)
        return false;
    for (const SdfPath &path : {shape.offsetsPath, shape.indicesPath}) {
        const auto found = B.pinnedValues.find(path);
        if (found == B.pinnedValues.end() ||
            std::find(found->second.begin(), found->second.end(), owner) ==
                found->second.end())
            return false;
    }
    return true;
}

/// Whether \p owner's sample is read from its leaves each frame, not captured.
bool
LookedUp(const Baked &B, const Pinned &owner)
{
    const auto &revision = RevisionOf(B, owner);
    const int at =
        RigExecBakedOpSampleOf(revision, owner.channel, owner.sample);
    return at >= 0 &&
           revision.opBlendSamples[size_t(owner.channel)][size_t(at)].sparse >=
               0;
}

/// \p digest with \p shape's arrays.
uint64_t
Digest(uint64_t digest, const Shape &shape)
{
    std::string text;
    const uint64_t sizes[2] = {shape.offsets.size(), shape.indices.size()};
    digest = frozenDetail::_HashPathText(digest, shape.offsetsPath, &text);
    digest = frozenDetail::_HashBytes(digest, sizes, sizeof(sizes));
    digest = frozenDetail::_HashBytes(digest, shape.offsets.cdata(),
                                      shape.offsets.size() * sizeof(GfVec3f));
    return frozenDetail::_HashBytes(digest, shape.indices.cdata(),
                                    shape.indices.size() * sizeof(int));
}

/// Adds \p edit to \p shape's arrays, or says why not.
std::string
Add(const RigExecHeldEdit &edit, Shape *shape)
{
    if (edit.points.size() != edit.offsets.size())
        return "it has another number of offsets than of points";
    for (const int point : edit.points)
        if (point < 0 || size_t(point) >= shape->points)
            return "point " + std::to_string(point) + " is not on the mesh";
    for (const GfVec3f &offset : edit.offsets)
        if (!std::isfinite(offset[0]) || !std::isfinite(offset[1]) ||
            !std::isfinite(offset[2]))
            return "an offset is not finite";
    RigExecBlendSampleLayout base;
    if (!RigExecBuildGeometryBlendLayout(shape->offsets, shape->indices,
                                         shape->points, &base))
        return "the stage's offsets do not fit the mesh";
    Offsets from{std::move(base.indices), std::move(base.offsets)};
    if (from.points.empty()) {
        from.points.resize(from.offsets.size());
        std::iota(from.points.begin(), from.points.end(), 0);
    }
    const Offsets sum =
        Sum(Sorted(std::move(from)), Sorted({edit.points, edit.offsets}));
    shape->offsets.assign(sum.offsets.begin(), sum.offsets.end());
    shape->indices.assign(sum.points.begin(), sum.points.end());
    return std::string();
}

} // namespace

bool
RigExecBakedPlaceHeldEdits(Baked *program,
                           const std::vector<RigExecHeldEdit> &edits,
                           uint64_t stageSerial, std::vector<SdfPath> *changed)
{
    Baked &B = *program;
    if (!B.held && edits.empty())
        return true;
    if (B.held && !B.heldOwed && B.upstream.empty() &&
        B.held->spliceSerial == B.spliceSerial && B.held->edits == edits) {
        if (B.held->stageSerial == stageSerial)
            return true;
        if (B.held->refused.empty() && StageStands(B, *B.held)) {
            auto held = std::make_shared<RigExecBakedHeldEdits>(*B.held);
            held->stageSerial = stageSerial;
            B.held = held;
            return true;
        }
    }
    // The shapes named now, and the ones held until now.
    std::map<SdfPath, Shape> shapes;
    std::map<SdfPath, SdfPath> shapeOf;
    std::map<SdfPath, std::string> refused;
    for (const RigExecHeldEdit &edit : edits)
        shapeOf[edit.target];
    if (B.held)
        for (const auto &[path, value] : B.held->arrays)
            shapes[path.GetPrimPath()];
    const auto eachSample = [&B](const auto &visit) {
        for (size_t c = 0; c < B.chains.size(); ++c)
            for (size_t r = 0; r < B.chains[c].revisions.size(); ++r) {
                const auto &channels = B.chains[c].revisions[r].blendChannels;
                for (size_t h = 0; h < channels.size(); ++h)
                    for (size_t s = 0; s < channels[h].samples.size(); ++s) {
                        Pinned owner;
                        owner.kind = Pinned::Kind::BlendSample;
                        owner.chain = int(c);
                        owner.revision = int(r);
                        owner.channel = int(h);
                        owner.sample = int(s);
                        visit(owner, channels[h].samples[s]);
                    }
            }
    };
    eachSample([&](const Pinned &, const auto &sample) {
        const auto named = shapeOf.find(sample.samplePath);
        if (named == shapeOf.end())
            return;
        if (sample.blendShape.IsEmpty()) {
            refused[named->first] = "it holds target points, not offsets";
            return;
        }
        named->second = sample.blendShape.GetPrimPath();
        shapes[named->second];
    });
    eachSample([&](const Pinned &owner, const auto &sample) {
        const auto found = sample.blendShape.IsEmpty()
                               ? shapes.end()
                               : shapes.find(sample.blendShape.GetPrimPath());
        if (found == shapes.end())
            return;
        Shape &shape = found->second;
        const auto &keys = RevisionOf(B, owner).leaves.decl.keys;
        shape.offsetsPath = keys[size_t(sample.offsetsLeaf)].path;
        shape.indicesPath = keys[size_t(sample.indicesLeaf)].path;
        const size_t points = B.chains[size_t(owner.chain)].groupPointCount;
        shape.points =
            shape.owners.empty() ? points : std::min(shape.points, points);
        shape.owners.push_back(owner);
    });
    auto held = std::make_shared<RigExecBakedHeldEdits>();
    held->edits = edits;
    held->stageSerial = stageSerial;
    held->spliceSerial = B.spliceSerial;
    std::set<SdfPath> edited;
    for (auto &[path, shape] : shapes) {
        if (shape.owners.empty())
            continue;
        ReadShape(B, &shape);
        held->stage[shape.offsetsPath] = VtValue(shape.offsets);
        held->stage[shape.indicesPath] = VtValue(shape.indices);
        for (const Pinned &owner : shape.owners)
            if (shape.refused.empty() && !Placeable(B, shape, owner))
                shape.refused = "the program cannot replace its offsets";
    }
    for (const RigExecHeldEdit &edit : edits) {
        std::string why = refused[edit.target];
        const SdfPath &path = shapeOf[edit.target];
        if (why.empty() && path.IsEmpty())
            why = "no blend shape of the rig has it as a sample";
        if (why.empty()) {
            Shape &shape = shapes[path];
            why = shape.refused.empty() ? Add(edit, &shape) : shape.refused;
            if (why.empty())
                edited.insert(path);
        }
        if (!why.empty())
            held->refused.push_back("held edit " + edit.target.GetString() +
                                    ": " + why + "; ignored");
    }
    std::vector<RigExecBakedRepin> repins;
    bool ok = true;
    for (auto &[path, shape] : shapes) {
        if (shape.owners.empty())
            continue;
        if (!shape.refused.empty()) {
            // The program still has what it held of it.
            ok = ok && !(B.held && B.held->arrays.count(shape.offsetsPath));
            continue;
        }
        if (edited.count(path)) {
            held->arrays[shape.offsetsPath] = VtValue(shape.offsets);
            held->arrays[shape.indicesPath] = VtValue(shape.indices);
            if (std::any_of(
                    shape.owners.begin(), shape.owners.end(),
                    [&B](const Pinned &owner) { return LookedUp(B, owner); }))
                held->lookedUp = Digest(held->lookedUp, shape);
        }
        auto layout = std::make_shared<RigExecBlendSampleLayout>();
        if (!RigExecBuildGeometryBlendLayout(shape.offsets, shape.indices,
                                             shape.points, layout.get())) {
            ok = false;
            continue;
        }
        for (const Pinned &owner : shape.owners) {
            const auto &revision = RevisionOf(B, owner);
            const int at =
                RigExecBakedOpSampleOf(revision, owner.channel, owner.sample);
            const auto &op =
                revision.opBlendSamples[size_t(owner.channel)][size_t(at)];
            if (!op.layout || RigExecSameBlendLayout(*op.layout, *layout))
                continue;
            repins.emplace_back();
            repins.back().owner = owner;
            repins.back().layout = layout;
        }
    }
    // What a sample of each property reads from now on.
    std::set<SdfPath> moved;
    const std::map<SdfPath, VtValue> none;
    const std::map<SdfPath, VtValue> &before = B.held ? B.held->arrays : none;
    for (const auto &[path, value] : before)
        if (!held->arrays.count(path))
            moved.insert(path);
    for (const auto &[path, value] : held->arrays) {
        const auto stood = before.find(path);
        if (stood == before.end() ||
            !RigExecBakedHeadValueSame(stood->second, value))
            moved.insert(path);
    }
    if (edits.empty())
        B.held.reset();
    else
        B.held = held;
    for (const SdfPath &path : moved)
        RigExecBakedMarkPath(&B, path);
    if (!moved.empty())
        ++B.valueEditSerial;
    if (!repins.empty() && !RigExecBakedApplyRepins(&B, repins))
        ok = false;
    B.heldOwed = false;
    if (changed)
        changed->assign(moved.begin(), moved.end());
    return ok;
}

void
RigExecBakedHoldInOracle(const Baked &B, RigExecOracleScene *scene)
{
    if (!B.held)
        return;
    for (const auto &[path, value] : B.held->arrays) {
        const auto prim = scene->prims.find(path.GetPrimPath());
        if (prim == scene->prims.end() || B.upstream.count(path))
            continue;
        const auto at = prim->second.attributes.find(path.GetNameToken());
        if (at != prim->second.attributes.end())
            at->second.atTime = at->second.atDefault = value;
    }
}

} // namespace rigExec
