#include "rigExec/internal/bakedHeldEdits.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/oracleInputs.h"
#include "rigExecEvalCore/weights.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecSchema/schemaTokens.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstring>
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
              : then.IsHolding<VtFloatArray>()
                  ? same(path, VtFloatArray(), then)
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

/// Whether an edit can replace what \p owner captured of \p path.
bool
IsPinned(const Baked &B, const SdfPath &path, const Pinned &owner)
{
    const auto found = B.pinnedValues.find(path);
    return found != B.pinnedValues.end() &&
           std::find(found->second.begin(), found->second.end(), owner) !=
               found->second.end();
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
    return IsPinned(B, shape.offsetsPath, owner) &&
           IsPinned(B, shape.indicesPath, owner);
}

/// Adds \p edit to \p shape's arrays, or says why not.
std::string
Add(const RigExecHeldEdit &edit, Shape *shape)
{
    if (!edit.weights.empty() || !edit.influences.empty())
        return "a shape takes offsets";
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

/// What a change of the held edits comes to, gathered kind by kind.
struct Placing {
    const std::vector<RigExecHeldEdit> &edits;
    /// Per edit, why it is not held.
    std::vector<std::string> refused;
    std::shared_ptr<RigExecBakedHeldEdits> held;
    std::vector<RigExecBakedRepin> repins;
    /// Whether every array the program held can go back in place.
    bool ok = true;

    /// The prims named now, and the ones held until now.
    std::set<SdfPath> prims;

    /// The edits of \p path that nothing refuses yet.
    template <class Visit> void Each(const SdfPath &path, const Visit &visit)
    {
        for (size_t e = 0; e < edits.size(); ++e)
            if (edits[e].target == path)
                visit(edits[e], &refused[e]);
    }
};

/// Whether \p path was held until now.
bool
WasHeld(const Baked &B, const SdfPath &path)
{
    return B.held && B.held->arrays.count(path);
}

void
PlaceShapes(const Baked &B, Placing *placing)
{
    std::map<SdfPath, Shape> shapes;
    std::map<SdfPath, SdfPath> shapeOf;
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
        if (!placing->prims.count(sample.samplePath))
            return;
        if (sample.blendShape.IsEmpty()) {
            placing->Each(sample.samplePath,
                          [](const RigExecHeldEdit &, std::string *refused) {
                              *refused = "it holds target points, not offsets";
                          });
            return;
        }
        shapes[shapeOf[sample.samplePath] = sample.blendShape.GetPrimPath()];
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
    RigExecBakedHeldEdits &held = *placing->held;
    for (auto &[path, shape] : shapes) {
        if (shape.owners.empty())
            continue;
        ReadShape(B, &shape);
        held.stage[shape.offsetsPath] = VtValue(shape.offsets);
        held.stage[shape.indicesPath] = VtValue(shape.indices);
        for (const Pinned &owner : shape.owners)
            if (shape.refused.empty() && !Placeable(B, shape, owner))
                shape.refused = "the program cannot replace its offsets";
    }
    // In the order given: two samples can hold one shape.
    std::set<SdfPath> edited;
    for (size_t e = 0; e < placing->edits.size(); ++e) {
        const auto of = shapeOf.find(placing->edits[e].target);
        if (of == shapeOf.end())
            continue;
        Shape &shape = shapes[of->second];
        placing->refused[e] = shape.refused.empty()
                                  ? Add(placing->edits[e], &shape)
                                  : shape.refused;
        if (placing->refused[e].empty())
            edited.insert(of->second);
    }
    for (auto &[path, shape] : shapes) {
        if (shape.owners.empty())
            continue;
        if (!shape.refused.empty()) {
            // The program still has what it held of it.
            placing->ok = placing->ok && !WasHeld(B, shape.offsetsPath);
            continue;
        }
        if (edited.count(path)) {
            held.arrays[shape.offsetsPath] = VtValue(shape.offsets);
            held.arrays[shape.indicesPath] = VtValue(shape.indices);
        }
        auto layout = std::make_shared<RigExecBlendSampleLayout>();
        if (!RigExecBuildGeometryBlendLayout(shape.offsets, shape.indices,
                                             shape.points, layout.get())) {
            placing->ok = false;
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
            placing->repins.emplace_back();
            placing->repins.back().owner = owner;
            placing->repins.back().layout = layout;
        }
    }
}

template <class T, class Held>
bool
SameBytes(const VtArray<T> &a, const Held &b)
{
    return a.size() == b.size() &&
           (a.empty() ||
            std::memcmp(a.cdata(), &*b.begin(), a.size() * sizeof(T)) == 0);
}

/// Puts \p edit's values in \p values, a static weight's, or says why not:
/// \p at finds a point's, and is empty for a weight that has one a point.
std::string
Put(const RigExecHeldEdit &edit, const std::map<int, size_t> &at, bool dense,
    VtFloatArray *values)
{
    if (!edit.offsets.empty() || !edit.influences.empty())
        return "a weight takes one value a point";
    if (edit.points.size() != edit.weights.size())
        return "it has another number of weights than of points";
    std::vector<size_t> slots(edit.points.size());
    for (size_t k = 0; k < edit.points.size(); ++k) {
        const int point = edit.points[k];
        const auto found = at.find(point);
        if (dense ? point < 0 || size_t(point) >= values->size()
                  : found == at.end())
            return "it has no value at point " + std::to_string(point);
        if (!std::isfinite(edit.weights[k]))
            return "a weight is not finite";
        slots[k] = dense ? size_t(point) : found->second;
    }
    float *to = slots.empty() ? nullptr : values->data();
    for (size_t k = 0; k < slots.size(); ++k)
        to[slots[k]] = edit.weights[k];
    return std::string();
}

void
PlaceWeights(const Baked &B, Placing *placing)
{
    for (size_t i = 0; i < B.weightObjects.size(); ++i) {
        const auto &object = B.weightObjects[i];
        if (!placing->prims.count(object.path))
            continue;
        const SdfPath path =
            object.path.AppendProperty(TfToken(SchemaAttrText::rigExecValues));
        Pinned owner;
        owner.kind = Pinned::Kind::StaticWeight;
        owner.revision = int(i);
        VtFloatArray values;
        std::string why;
        const bool dense = object.fieldRepresentation == eval::kWeightDense;
        if (object.fieldKind != eval::kWeightKindStatic ||
            (!dense && object.fieldRepresentation != eval::kWeightSparse))
            why = "it is not a painted weight";
        else if (B.upstream.count(path))
            why = "an upstream value stands on its values";
        else if (!ReadStatic(B, path, &values))
            why = "its values are animated or connected";
        else if (values.size() != object.values.size() ||
                 !IsPinned(B, path, owner))
            why = "the program cannot replace its values";
        if (!why.empty()) {
            placing->Each(object.path,
                          [&](const RigExecHeldEdit &, std::string *refused) {
                              *refused = why;
                          });
            placing->ok = placing->ok && !WasHeld(B, path);
            continue;
        }
        placing->held->stage[path] = VtValue(values);
        std::map<int, size_t> at;
        for (size_t k = 0; !dense && k < object.indices.size(); ++k)
            at.emplace(object.indices[k], k);
        bool edited = false;
        placing->Each(object.path,
                      [&](const RigExecHeldEdit &edit, std::string *refused) {
                          *refused = Put(edit, at, dense, &values);
                          edited = edited || refused->empty();
                      });
        if (edited)
            placing->held->arrays[path] = VtValue(values);
        if (SameBytes(values, object.values))
            continue;
        placing->repins.emplace_back();
        placing->repins.back().owner = owner;
        placing->repins.back().weights = values;
    }
}

/// A skin's arrays, and the chains that read them.
struct SkinTable {
    std::vector<Pinned> owners;
    SdfPath weightsPath, indicesPath, sizePath;
    VtFloatArray weights;
    VtIntArray indices;
    int size = 1;
};

/// Puts \p edit's rows in \p skin, whose mover has \p influences, or says why
/// not.
std::string
Put(const RigExecHeldEdit &edit, size_t influences, SkinTable *skin)
{
    const size_t size = size_t(skin->size);
    if (!edit.offsets.empty())
        return "a skin takes rows of influences and weights";
    if (edit.weights.size() != edit.points.size() * size ||
        edit.influences.size() != edit.weights.size())
        return "its rows are not of " + std::to_string(size) +
               " influences a point";
    for (const int point : edit.points)
        if (point < 0 || size_t(point) >= skin->indices.size() / size)
            return "point " + std::to_string(point) + " is not on the mesh";
    for (const int influence : edit.influences)
        if (influence < 0 || size_t(influence) >= influences)
            return "the skin has no influence " + std::to_string(influence);
    for (const float weight : edit.weights)
        if (!std::isfinite(weight) || weight < 0.0f)
            return "a weight is negative or not finite";
    if (edit.points.empty())
        return std::string();
    float *weights = skin->weights.data();
    int *indices = skin->indices.data();
    for (size_t k = 0; k < edit.points.size(); ++k) {
        const size_t to = size_t(edit.points[k]) * size;
        std::copy_n(edit.weights.data() + k * size, size, weights + to);
        std::copy_n(edit.influences.data() + k * size, size, indices + to);
    }
    return std::string();
}

void
PlaceSkins(const Baked &B, Placing *placing)
{
    std::map<SdfPath, SkinTable> skins;
    for (size_t c = 0; c < B.chains.size(); ++c)
        for (size_t r = 0; r < B.chains[c].revisions.size(); ++r) {
            const auto &revision = B.chains[c].revisions[r];
            if (revision.op != RigExecRevisionOp::Skin ||
                !placing->prims.count(revision.moverPath))
                continue;
            SkinTable &skin = skins[revision.moverPath];
            Pinned owner;
            owner.chain = int(c);
            owner.revision = int(r);
            skin.owners.push_back(owner);
            const auto &decl = revision.leaves.decl;
            const auto path = [&](RigExecRevisionLeafRole role) {
                const int k = decl.Role(role);
                return k < 0 ? SdfPath() : decl.keys[size_t(k)].path;
            };
            skin.weightsPath = path(RigExecRevisionLeafRole::JointWeights);
            skin.indicesPath = path(RigExecRevisionLeafRole::JointIndices);
            skin.sizePath = path(RigExecRevisionLeafRole::ElementSize);
        }
    for (auto &[mover, skin] : skins) {
        std::string why;
        if (B.upstream.count(skin.weightsPath) ||
            B.upstream.count(skin.indicesPath) ||
            B.upstream.count(skin.sizePath))
            why = "an upstream value stands on its weights";
        else if (!ReadStatic(B, skin.weightsPath, &skin.weights) ||
                 !ReadStatic(B, skin.indicesPath, &skin.indices))
            why = "its weights are animated or connected";
        ReadStatic(B, skin.sizePath, &skin.size);
        for (const Pinned &owner : skin.owners)
            if (why.empty() &&
                (skin.size < 1 || skin.indices.size() != skin.weights.size() ||
                 !IsPinned(B, skin.weightsPath, owner) ||
                 !IsPinned(B, skin.indicesPath, owner)))
                why = "the program cannot replace its weights";
        const VtFloatArray weights = skin.weights;
        const VtIntArray indices = skin.indices;
        bool edited = false;
        placing->Each(mover, [&](const RigExecHeldEdit &edit,
                                 std::string *refused) {
            *refused =
                why.empty()
                    ? Put(edit,
                          RevisionOf(B, skin.owners[0]).influenceSlots.size(),
                          &skin)
                    : why;
            edited = edited || refused->empty();
        });
        std::vector<RigExecBakedRepin> repins;
        const auto judge = [&] {
            repins.clear();
            for (const Pinned &owner : skin.owners) {
                repins.emplace_back();
                repins.back().owner = owner;
                repins.back().weights = skin.weights;
                repins.back().indices = skin.indices;
                repins.back().elementSize = skin.size;
                if (!RigExecBakedJudgeSkin(B, &repins.back()))
                    return false;
            }
            return true;
        };
        if (why.empty() && edited && !judge()) {
            placing->Each(mover,
                          [](const RigExecHeldEdit &, std::string *refused) {
                              if (refused->empty())
                                  *refused = "a point would follow a joint "
                                             "that the program has only later";
                          });
            skin.weights = weights;
            skin.indices = indices;
            edited = false;
        }
        if (!why.empty() || (!edited && !judge())) {
            placing->ok = placing->ok && !WasHeld(B, skin.weightsPath);
            continue;
        }
        placing->held->stage[skin.weightsPath] = VtValue(weights);
        placing->held->stage[skin.indicesPath] = VtValue(indices);
        if (edited) {
            placing->held->arrays[skin.weightsPath] = VtValue(skin.weights);
            if (!SameBytes(skin.indices, indices))
                placing->held->arrays[skin.indicesPath] = VtValue(skin.indices);
        }
        for (RigExecBakedRepin &repin : repins) {
            const auto &revision = RevisionOf(B, repin.owner);
            if (repin.elementSize != revision.partitionElementSize ||
                !repin.indices.IsIdentical(revision.partitionIndices) ||
                !SameBytes(repin.weights, revision.opSkinWeights))
                placing->repins.push_back(std::move(repin));
        }
    }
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
        if (!B.held->Refuses() && StageStands(B, *B.held)) {
            auto held = std::make_shared<RigExecBakedHeldEdits>(*B.held);
            held->stageSerial = stageSerial;
            B.held = held;
            return true;
        }
    }
    auto held = std::make_shared<RigExecBakedHeldEdits>();
    held->edits = edits;
    held->stageSerial = stageSerial;
    held->spliceSerial = B.spliceSerial;
    Placing placing{edits};
    placing.refused.assign(
        edits.size(), "the rig has no sample, painted weight or skin there");
    placing.held = held;
    for (const RigExecHeldEdit &edit : edits)
        placing.prims.insert(edit.target);
    if (B.held)
        for (const auto &[path, value] : B.held->arrays)
            placing.prims.insert(path.GetPrimPath());
    PlaceShapes(B, &placing);
    PlaceWeights(B, &placing);
    PlaceSkins(B, &placing);
    held->refused = std::move(placing.refused);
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
    if (!placing.repins.empty() && !RigExecBakedApplyRepins(&B, placing.repins))
        placing.ok = false;
    B.heldOwed = false;
    if (changed)
        changed->assign(moved.begin(), moved.end());
    return placing.ok;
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
