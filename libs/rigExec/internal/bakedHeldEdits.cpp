#include "rigExec/internal/bakedHeldEdits.h"
#include "rigExec/internal/bakedGeometryShared.h"
#include "rigExec/internal/bakedRepins.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/oracleInputs.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/internal/weightReference.h"
#include "rigExecEvalCore/weights.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecSchema/schemaTokens.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <numeric>
#include <set>
#include <type_traits>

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
    if constexpr (std::is_same_v<T, VtFloatArray>)
        if (path.GetNameToken() ==
            RigExecBakedGeometryTokens->rigExecJointWeights)
            RigExecRoundSkinWeights(value);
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

    /// Whether an array held before and now differs from what it was, where
    /// that is known already.
    std::map<SdfPath, bool> moved;
    /// The stage edit the edits are placed over.
    uint64_t stageSerial = 0;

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
            if (std::any_of(
                    shape.owners.begin(), shape.owners.end(),
                    [&B](const Pinned &owner) { return LookedUp(B, owner); }))
                held.lookedUp = Digest(held.lookedUp, shape);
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
        if (!RigExecBakedWeightsReach(
                B, owner.revision, values.cdata(), values.size(),
                dense ? nullptr : object.indices.data())) {
            placing->Each(object.path,
                          [](const RigExecHeldEdit &, std::string *refused) {
                              *refused = "its mover does not write a point's "
                                         "vertex group yet";
                          });
            placing->held->arrays.erase(path);
            placing->ok = placing->ok && !WasHeld(B, path);
            continue;
        }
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

/// Why \p edit's rows cannot stand in \p skin, whose mover has \p influences;
/// empty where they can.
std::string
Refusal(const RigExecHeldEdit &edit, size_t influences, const SkinTable &skin)
{
    const size_t size = size_t(skin.size);
    if (!edit.offsets.empty())
        return "a skin takes rows of influences and weights";
    if (edit.weights.size() != edit.points.size() * size ||
        edit.influences.size() != edit.weights.size())
        return "its rows are not of " + std::to_string(size) +
               " influences a point";
    for (const int point : edit.points)
        if (point < 0 || size_t(point) >= skin.indices.size() / size)
            return "point " + std::to_string(point) + " is not on the mesh";
    for (const int influence : edit.influences)
        if (influence < 0 || size_t(influence) >= influences)
            return "the skin has no influence " + std::to_string(influence);
    for (const float weight : edit.weights)
        if (!RigExecSkinWeightIsUsable(weight))
            return "a weight is negative or not finite";
    return std::string();
}

/// Puts \p edit's rows in \p skin.
void
Put(const RigExecHeldEdit &edit, SkinTable *skin)
{
    if (edit.points.empty())
        return;
    const size_t size = size_t(skin->size);
    float *weights = skin->weights.data();
    int *indices = skin->indices.data();
    for (size_t k = 0; k < edit.points.size(); ++k) {
        const size_t to = size_t(edit.points[k]) * size;
        std::transform(edit.weights.data() + k * size,
                       edit.weights.data() + (k + 1) * size, weights + to,
                       [](float weight) { return std::max(weight, 0.0f); });
        std::copy_n(edit.influences.data() + k * size, size, indices + to);
    }
}

/// The skin of \p mover as the last edit of its rows left it, or null. The
/// stage's arrays go in \p skin where nothing was edited there since.
RigExecBakedPatchedSkins::Skin *
PatchedSkin(const Baked &B, const SdfPath &mover, uint64_t stageSerial,
            SkinTable *skin)
{
    if (!B.patchedSkins)
        return nullptr;
    const auto found = B.patchedSkins->skins.find(mover);
    if (found == B.patchedSkins->skins.end())
        return nullptr;
    if (found->second.stageSerial == stageSerial) {
        skin->weights = found->second.stageWeights;
        skin->indices = found->second.stageIndices;
        skin->size = found->second.elementSize;
    }
    return &found->second;
}

/// Places the edits of \p mover over \p skin, the stage's arrays, by the rows
/// they name and named before. False, with nothing done, where that does not
/// say all that changed: the program reads other arrays than \p patched left,
/// or an edit needs the whole of them judged.
bool
PlaceRows(Baked *program, const SdfPath &mover, const SkinTable &skin,
          RigExecBakedPatchedSkins::Skin *patched, Placing *placing)
{
    Baked &B = *program;
    if (skin.size != patched->elementSize)
        return false;
    if (patched->stageSerial != placing->stageSerial) {
        if (!SameBytes(skin.weights, patched->stageWeights) ||
            !SameBytes(skin.indices, patched->stageIndices))
            return false;
        patched->stageSerial = placing->stageSerial;
    }
    const VtFloatArray weights = patched->weights.Get();
    const VtIntArray indices = patched->indices.Get();
    for (const Pinned &owner : skin.owners) {
        const auto &revision = RevisionOf(B, owner);
        if (revision.partitionElementSize != skin.size ||
            !revision.opSkinWeights.IsIdentical(weights) ||
            !revision.partitionIndices.IsIdentical(indices))
            return false;
    }
    const size_t size = size_t(skin.size);
    const size_t influences =
        RevisionOf(B, skin.owners[0]).influenceSlots.size();
    std::vector<const RigExecHeldEdit *> edits;
    std::vector<std::pair<std::string *, std::string>> verdicts;
    std::vector<int> named;
    placing->Each(
        mover, [&](const RigExecHeldEdit &edit, std::string *refused) {
            verdicts.emplace_back(refused, Refusal(edit, influences, skin));
            if (!verdicts.back().second.empty())
                return;
            edits.push_back(&edit);
            named.insert(named.end(), edit.points.begin(), edit.points.end());
        });
    std::sort(named.begin(), named.end());
    named.erase(std::unique(named.begin(), named.end()), named.end());
    std::vector<int> rows;
    std::set_union(named.begin(), named.end(), patched->rows.begin(),
                   patched->rows.end(), std::back_inserter(rows));
    // The rows as they are to be: the stage's, and the edits over them.
    std::vector<float> rowWeights;
    std::vector<int> rowIndices;
    rowWeights.reserve(rows.size() * size);
    rowIndices.reserve(rows.size() * size);
    for (const int row : rows) {
        const size_t at = size_t(row) * size;
        rowWeights.insert(rowWeights.end(), skin.weights.cdata() + at,
                          skin.weights.cdata() + at + size);
        rowIndices.insert(rowIndices.end(), skin.indices.cdata() + at,
                          skin.indices.cdata() + at + size);
    }
    for (const RigExecHeldEdit *edit : edits)
        for (size_t k = 0; k < edit->points.size(); ++k) {
            const size_t to = size_t(std::lower_bound(rows.begin(), rows.end(),
                                                      edit->points[k]) -
                                     rows.begin()) *
                              size;
            std::copy_n(edit->weights.data() + k * size, size,
                        rowWeights.data() + to);
            std::copy_n(edit->influences.data() + k * size, size,
                        rowIndices.data() + to);
        }
    // Of those, the ones that are not so yet.
    std::vector<int> changed, joined;
    std::vector<float> newWeights;
    std::vector<int> newIndices, joinedIndices;
    bool offStage = false;
    for (size_t k = 0; k < rows.size(); ++k) {
        const size_t at = size_t(rows[k]) * size;
        const float *w = rowWeights.data() + k * size;
        const int *i = rowIndices.data() + k * size;
        offStage = offStage || std::memcmp(i, skin.indices.cdata() + at,
                                           size * sizeof(int)) != 0;
        const bool follows =
            std::memcmp(i, indices.cdata() + at, size * sizeof(int)) != 0;
        if (!follows &&
            !std::memcmp(w, weights.cdata() + at, size * sizeof(float)))
            continue;
        changed.push_back(rows[k]);
        newWeights.insert(newWeights.end(), w, w + size);
        newIndices.insert(newIndices.end(), i, i + size);
        if (follows) {
            joined.push_back(rows[k]);
            joinedIndices.insert(joinedIndices.end(), i, i + size);
        }
    }
    std::vector<RigExecBakedRepin> repins;
    for (const Pinned &owner : skin.owners) {
        repins.emplace_back();
        repins.back().owner = owner;
        repins.back().elementSize = skin.size;
        repins.back().byRows = true;
        repins.back().rows = changed;
        if (!RigExecBakedJudgeSkinRows(B, joined, joinedIndices,
                                       &repins.back()))
            return false;
    }
    for (auto &[refused, why] : verdicts)
        *refused = std::move(why);
    patched->rows = std::move(named);
    patched->weights.Patch(changed, size, newWeights.data());
    patched->indices.Patch(joined, size, joinedIndices.data());
    // It would keep an array from being written again.
    B.judgedSkin = RigExecBakedJudgedSkin();
    RigExecBakedHeldEdits &held = *placing->held;
    held.stage[skin.weightsPath] = VtValue(patched->stageWeights);
    held.stage[skin.indicesPath] = VtValue(patched->stageIndices);
    if (!edits.empty()) {
        held.arrays[skin.weightsPath] = VtValue(patched->weights.Get());
        placing->moved[skin.weightsPath] = !changed.empty();
        if (offStage)
            held.arrays[skin.indicesPath] = VtValue(patched->indices.Get());
        placing->moved[skin.indicesPath] = !joined.empty();
    }
    if (changed.empty())
        return true;
    for (RigExecBakedRepin &repin : repins) {
        repin.weights = patched->weights.Get();
        repin.indices = patched->indices.Get();
        placing->repins.push_back(std::move(repin));
    }
    return true;
}

void
PlaceSkins(Baked *program, Placing *placing)
{
    Baked &B = *program;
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
        RigExecBakedPatchedSkins::Skin *patched =
            PatchedSkin(B, mover, placing->stageSerial, &skin);
        const bool read = !patched || skin.weights.empty();
        if (B.upstream.count(skin.weightsPath) ||
            B.upstream.count(skin.indicesPath) ||
            B.upstream.count(skin.sizePath))
            why = "an upstream value stands on its weights";
        else if (read && (!ReadStatic(B, skin.weightsPath, &skin.weights) ||
                          !ReadStatic(B, skin.indicesPath, &skin.indices)))
            why = "its weights are animated or connected";
        if (read)
            ReadStatic(B, skin.sizePath, &skin.size);
        for (const Pinned &owner : skin.owners)
            if (why.empty() &&
                (skin.size < 1 || skin.indices.size() != skin.weights.size() ||
                 !IsPinned(B, skin.weightsPath, owner) ||
                 !IsPinned(B, skin.indicesPath, owner)))
                why = "the program cannot replace its weights";
        if (why.empty() && patched &&
            PlaceRows(&B, mover, skin, patched, placing))
            continue;
        const VtFloatArray weights = skin.weights;
        const VtIntArray indices = skin.indices;
        bool edited = false;
        std::vector<int> rows;
        placing->Each(mover, [&](const RigExecHeldEdit &edit,
                                 std::string *refused) {
            *refused =
                why.empty()
                    ? Refusal(
                          edit,
                          RevisionOf(B, skin.owners[0]).influenceSlots.size(),
                          skin)
                    : why;
            if (!refused->empty())
                return;
            Put(edit, &skin);
            edited = true;
            rows.insert(rows.end(), edit.points.begin(), edit.points.end());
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
            rows.clear();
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
        // The next edit writes its rows alone.
        std::sort(rows.begin(), rows.end());
        rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
        if (!B.patchedSkins)
            B.patchedSkins = std::make_shared<RigExecBakedPatchedSkins>();
        RigExecBakedPatchedSkins::Skin &next = B.patchedSkins->skins[mover];
        next.stageWeights = weights;
        next.stageIndices = indices;
        next.stageSerial = placing->stageSerial;
        next.elementSize = skin.size;
        next.rows = std::move(rows);
        const size_t before = placing->repins.size();
        for (RigExecBakedRepin &repin : repins) {
            const auto &revision = RevisionOf(B, repin.owner);
            repin.indices = skin.indices;
            if (repin.elementSize != revision.partitionElementSize ||
                !SameBytes(repin.indices, revision.partitionIndices) ||
                !SameBytes(repin.weights, revision.opSkinWeights))
                placing->repins.push_back(std::move(repin));
        }
        const auto &standing = RevisionOf(B, skin.owners[0]);
        const bool stands = placing->repins.size() == before;
        next.weights.Reset(stands ? standing.opSkinWeights : skin.weights);
        next.indices.Reset(stands ? standing.partitionIndices : skin.indices);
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
    placing.stageSerial = stageSerial;
    for (const RigExecHeldEdit &edit : edits)
        placing.prims.insert(edit.target);
    if (B.held)
        for (const auto &[path, value] : B.held->arrays)
            placing.prims.insert(path.GetPrimPath());
    PlaceShapes(B, &placing);
    PlaceWeights(B, &placing);
    PlaceSkins(&B, &placing);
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
        const auto known = placing.moved.find(path);
        if (stood == before.end() ||
            (known != placing.moved.end()
                 ? known->second
                 : !RigExecBakedHeadValueSame(stood->second, value)))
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

void
RigExecBakedHoldInOracle(const Baked &B, RigExecWeightReferenceContext *weight)
{
    if (!B.held)
        return;
    for (const auto &[path, value] : B.held->arrays) {
        const auto prim = weight->prims.find(path.GetPrimPath());
        if (prim == weight->prims.end() || B.upstream.count(path))
            continue;
        const auto at = prim->second.attributes.find(path.GetNameToken());
        if (at != prim->second.attributes.end())
            at->second.raw = value;
    }
}

} // namespace rigExec
