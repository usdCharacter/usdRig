// Blend shape edits. See shapeAuthoring.h for the contract.
#include "shapeAuthoring.h"
#include "rigBuilder.h"
#include "rigExecSchema/schemaNames.h"
#include "rigExecSchema/schemaTokens.h"
#include "schemaAuthoring.h"
#include "stageEdit.h"

#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/relationshipSpec.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/base/work/loops.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <optional>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace rigExec {

namespace {

const TfToken _tRoot(SchemaTypeName::RigExecRoot);
const TfToken _tMover(SchemaTypeName::RigExecBlendShapeMover);
const TfToken _tMlMover(SchemaTypeName::RigExecMlMover);
const TfToken _tInput(SchemaTypeName::RigExecBlendInput);
const TfToken _tSample(SchemaTypeName::RigExecBlendSample);
const TfToken _tFloatMath(SchemaTypeName::RigExecFloatMathMover);
const TfToken _tPose(SchemaTypeName::RigExecPose);
const TfToken _tInterpolator(SchemaTypeName::RigExecPoseInterpolator);
const TfToken _tShapeType(BlendShapeText::typeName);
const TfToken _tMoverApi(SchemaType::RigExecMoverAPI);
const TfToken _tNodeGraphApi("NodeGraphNodeAPI");
const TfToken _tMoves(SchemaAttrText::rigExecMoves);
const TfToken _tBlendInputs(SchemaAttrText::rigExecBlendInputs);
const TfToken _tSamples(SchemaAttrText::rigExecSamples);
const TfToken _tBlendShape(SchemaAttrText::rigExecBlendShape);
const TfToken _tTargetPoints(SchemaAttrText::rigExecTargetPoints);
const TfToken _tActivation(SchemaAttrText::rigExecActivation);
const TfToken _tWeight(SchemaAttrText::inputsWeight);
const TfToken _tOperation(SchemaAttrText::rigExecOperation);
const TfToken _tValue(SchemaAttrText::inputsValue);
const TfToken _tMax(SchemaAttrText::inputsMax);
const TfToken _tMultiply(SchemaValueText::multiply);
const TfToken _tClamp(SchemaValueText::clamp);
const TfToken _tOffsets(BlendShapeText::offsets);
const TfToken _tNormalOffsets(BlendShapeText::normalOffsets);
const TfToken _tPointIndices(BlendShapeText::pointIndices);
const TfToken _tPoints("points");

[[noreturn]] void
_Refuse(const SdfPath &path, const std::string &why)
{
    throw std::invalid_argument(path.GetString() + ": " + why);
}

UsdStageRefPtr
_Stage(const UsdStagePtr &stage)
{
    if (!stage) {
        throw std::invalid_argument("shape authoring needs a stage");
    }
    if (!stage->GetEditTarget().IsValid() ||
        !stage->GetEditTarget().GetLayer()->PermissionToEdit()) {
        throw std::invalid_argument("the edit target's layer is read-only");
    }
    return TfCreateRefPtrFromProtectedWeakPtr(stage);
}

UsdPrim
_Typed(const UsdStagePtr &stage, const SdfPath &path, const TfToken &type)
{
    const UsdPrim prim =
        stage && path.IsPrimPath() ? stage->GetPrimAtPath(path) : UsdPrim();
    if (!prim || prim.GetTypeName() != type) {
        _Refuse(path, "is not a " + type.GetString());
    }
    return prim;
}

SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (const UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetTargets(&targets);
    }
    return targets;
}

SdfPathVector
_Connections(const UsdAttribute &attribute)
{
    SdfPathVector sources;
    if (attribute) {
        attribute.GetConnections(&sources);
    }
    return sources;
}

/// What \p of says of each of the prims that is not empty, in their order.
/// Asked in parallel: a rig has thousands of prims, and what one points at
/// has to be composed.
template <class T, class Prims, class Of>
std::vector<std::pair<UsdPrim, T>>
_OfEach(const Prims &prims, const Of &of)
{
    const std::vector<UsdPrim> all(prims.begin(), prims.end());
    std::vector<T> said(all.size());
    WorkParallelForN(all.size(), [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            said[i] = of(all[i]);
        }
    });
    std::vector<std::pair<UsdPrim, T>> found;
    for (size_t i = 0; i < all.size(); ++i) {
        if (!said[i].empty()) {
            found.emplace_back(all[i], std::move(said[i]));
        }
    }
    return found;
}

bool
_Has(const SdfPathVector &paths, const SdfPath &path)
{
    return std::find(paths.begin(), paths.end(), path) != paths.end();
}

UsdPrim
_RigOf(const UsdPrim &prim)
{
    for (UsdPrim p = prim; p; p = p.GetParent()) {
        if (p.GetTypeName() == _tRoot) {
            return p;
        }
    }
    _Refuse(prim.GetPath(), "is not under a RigExecRoot");
}

void
_RequireName(const std::string &name)
{
    if (!SdfPath::IsValidIdentifier(name)) {
        throw std::invalid_argument("'" + name + "' is not a valid prim name");
    }
}

std::string
_UniqueName(const UsdStagePtr &stage, const SdfPath &parent,
            const std::string &name)
{
    std::string unique = name;
    for (int n = 1; stage->GetPrimAtPath(parent.AppendChild(TfToken(unique)));
         ++n) {
        unique = name + std::to_string(n);
    }
    return unique;
}

[[noreturn]] void
_Hidden(const SdfPath &path)
{
    _Refuse(path, "a stronger layer than the edit target's holds it");
}

template <class T>
void
_RequireValue(const UsdPrim &prim, const TfToken &name, const T &value)
{
    T composed;
    const UsdAttribute attribute = prim.GetAttribute(name);
    if (!attribute || !attribute.Get(&composed) || !(composed == value)) {
        _Hidden(prim.GetPath().AppendProperty(name));
    }
}

void
_RequireTargets(const UsdPrim &prim, const TfToken &name,
                const SdfPathVector &targets)
{
    if (_Targets(prim, name) != targets) {
        _Hidden(prim.GetPath().AppendProperty(name));
    }
}

void
_SetTargets(const UsdStageRefPtr &stage, const UsdPrim &prim,
            const TfToken &name, const SdfPathVector &targets)
{
    RigExecSchemaPrim::Get(stage, prim.GetPath(), prim.GetTypeName())
        .SetRelationship(name, targets);
    _RequireTargets(prim, name, targets);
}

/// Refuses an array that does not hold one value the whole time.
void
_RequireStatic(const UsdAttribute &attribute)
{
    if (!attribute) {
        return;
    }
    if (attribute.HasAuthoredConnections()) {
        _Refuse(attribute.GetPath(), "is connected, so it has no offsets of "
                                     "its own to edit");
    }
    if (attribute.ValueMightBeTimeVarying() ||
        attribute.GetNumTimeSamples() > 0) {
        _Refuse(attribute.GetPath(), "is animated");
    }
}

/// Where one shape or sample sits in its rig.
struct _Owner {
    UsdStageRefPtr stage;
    UsdPrim rig, mover, shape, sample;
    UsdAttribute meshPoints;
    size_t pointCount = 0;
};

/// The mover of \p shape and the mesh it moves.
void
_FindMover(_Owner *owner)
{
    owner->rig = _RigOf(owner->shape);
    for (const UsdPrim &prim : UsdPrimRange(owner->rig)) {
        const TfToken &type = prim.GetTypeName();
        if ((type == _tMover || type == _tMlMover) &&
            _Has(_Targets(prim, _tBlendInputs), owner->shape.GetPath())) {
            owner->mover = prim;
            break;
        }
    }
    if (!owner->mover) {
        // One that is turned off is its child still.
        const UsdPrim parent = owner->shape.GetParent();
        if (parent.GetTypeName() == _tMover ||
            parent.GetTypeName() == _tMlMover) {
            owner->mover = parent;
        }
    }
    if (!owner->mover) {
        _Refuse(owner->shape.GetPath(), "belongs to no blend shape mover");
    }
    const SdfPathVector moves = _Targets(owner->mover, _tMoves);
    if (moves.empty()) {
        _Refuse(owner->mover.GetPath(), "moves no mesh");
    }
    owner->meshPoints = owner->stage->GetAttributeAtPath(
        moves[0].IsPropertyPath() ? moves[0]
                                  : moves[0].AppendProperty(_tPoints));
    VtVec3fArray points;
    if (!owner->meshPoints ||
        !(owner->meshPoints.Get(&points) ||
          owner->meshPoints.Get(&points, UsdTimeCode::EarliestTime()))) {
        _Refuse(moves[0], "has no points");
    }
    owner->pointCount = points.size();
}

_Owner
_OwnerOfShape(const UsdStagePtr &stage, const SdfPath &shape)
{
    _Owner owner;
    owner.stage = _Stage(stage);
    owner.shape = _Typed(stage, shape, _tInput);
    _FindMover(&owner);
    return owner;
}

_Owner
_OwnerOfSample(const UsdStagePtr &stage, const SdfPath &sample)
{
    _Owner owner;
    owner.stage = _Stage(stage);
    owner.sample = _Typed(stage, sample, _tSample);
    const UsdPrim parent = owner.sample.GetParent();
    if (parent.GetTypeName() == _tInput &&
        _Has(_Targets(parent, _tSamples), sample)) {
        owner.shape = parent;
    } else {
        for (const UsdPrim &prim : UsdPrimRange(_RigOf(owner.sample))) {
            if (prim.GetTypeName() == _tInput &&
                _Has(_Targets(prim, _tSamples), sample)) {
                owner.shape = prim;
                break;
            }
        }
    }
    if (!owner.shape) {
        _Refuse(sample, "belongs to no shape");
    }
    _FindMover(&owner);
    return owner;
}

/// What a sample's offsets are written to: exactly one is set.
struct _Source {
    UsdPrim shape;
    UsdAttribute points;
};

_Source
_SourceOf(const UsdPrim &sample)
{
    const SdfPathVector sparse = _Targets(sample, _tBlendShape);
    const SdfPathVector dense = _Targets(sample, _tTargetPoints);
    if (sparse.size() + dense.size() != 1) {
        _Refuse(sample.GetPath(),
                "must name exactly one blend shape or target points property");
    }
    _Source source;
    const UsdStagePtr stage = sample.GetStage();
    if (!sparse.empty()) {
        source.shape = _Typed(stage, sparse[0].GetPrimPath(), _tShapeType);
        return source;
    }
    source.points = stage->GetAttributeAtPath(
        dense[0].IsPropertyPath() ? dense[0]
                                  : dense[0].AppendProperty(_tPoints));
    if (!source.points) {
        _Refuse(dense[0], "does not exist");
    }
    return source;
}

/// The points of a dense sample, refused where they are not plain values: an
/// edit to them would not be an edit to the shape.
VtVec3fArray
_DensePoints(const _Owner &owner, const UsdAttribute &points,
             VtVec3fArray *mesh)
{
    _RequireStatic(points);
    for (const UsdPrim &prim : UsdPrimRange(owner.rig)) {
        if (_Has(_Targets(prim, _tMoves), points.GetPath())) {
            _Refuse(points.GetPath(), "is moved by " +
                                          prim.GetPath().GetString() +
                                          ", so the rig makes its offsets");
        }
    }
    VtVec3fArray value;
    points.Get(&value);
    if (!owner.meshPoints.Get(mesh)) {
        _Refuse(owner.meshPoints.GetPath(), "has no default value to measure "
                                            "the target points from");
    }
    if (value.size() != mesh->size()) {
        _Refuse(points.GetPath(), TfStringPrintf("has %zu points, the mesh "
                                                 "%zu",
                                                 value.size(), mesh->size()));
    }
    return value;
}

bool
_IsZero(const GfVec3f &v)
{
    return v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f;
}

/// \p deltas in point order, checked against the mesh.
RigExecShapeDeltas
_Sorted(const RigExecShapeDeltas &deltas, size_t pointCount)
{
    if (deltas.indices.size() != deltas.offsets.size()) {
        throw std::invalid_argument(TfStringPrintf("%zu points but %zu offsets",
                                                   deltas.indices.size(),
                                                   deltas.offsets.size()));
    }
    for (const GfVec3f &offset : deltas.offsets) {
        if (!std::isfinite(offset[0]) || !std::isfinite(offset[1]) ||
            !std::isfinite(offset[2])) {
            throw std::invalid_argument("an offset is not finite");
        }
    }
    RigExecShapeDeltas sorted;
    if (std::is_sorted(deltas.indices.begin(), deltas.indices.end())) {
        sorted = deltas;
    } else {
        std::vector<size_t> order(deltas.indices.size());
        std::iota(order.begin(), order.end(), size_t(0));
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return deltas.indices[a] < deltas.indices[b];
        });
        sorted.indices.reserve(order.size());
        sorted.offsets.reserve(order.size());
        for (size_t k : order) {
            sorted.indices.push_back(deltas.indices[k]);
            sorted.offsets.push_back(deltas.offsets[k]);
        }
    }
    const std::vector<int> &indices = sorted.indices;
    if (!indices.empty() &&
        (indices.front() < 0 || size_t(indices.back()) >= pointCount)) {
        throw std::invalid_argument(TfStringPrintf(
            "point %d is not on the mesh, which has %zu",
            indices.front() < 0 ? indices.front() : indices.back(),
            pointCount));
    }
    const auto repeat = std::adjacent_find(indices.begin(), indices.end());
    if (repeat != indices.end()) {
        throw std::invalid_argument(
            TfStringPrintf("point %d is given twice", *repeat));
    }
    return sorted;
}

/// A point selection as a mask; every point when \p points is empty.
std::vector<char>
_Mask(const std::vector<int> &points, size_t pointCount)
{
    std::vector<char> mask(pointCount, points.empty() ? 1 : 0);
    for (int point : points) {
        if (point < 0 || size_t(point) >= pointCount) {
            throw std::invalid_argument(
                TfStringPrintf("point %d is not on the mesh, which has %zu",
                               point, pointCount));
        }
        mask[size_t(point)] = 1;
    }
    return mask;
}

RigExecShapeDeltas
_ReadSparse(const UsdPrim &shape, size_t pointCount)
{
    const UsdAttribute offsetsAttr = shape.GetAttribute(_tOffsets);
    const UsdAttribute indicesAttr = shape.GetAttribute(_tPointIndices);
    _RequireStatic(offsetsAttr);
    _RequireStatic(indicesAttr);
    VtVec3fArray offsets;
    VtIntArray indices;
    offsetsAttr.Get(&offsets);
    indicesAttr.Get(&indices);
    if (indices.empty() ? !offsets.empty() && offsets.size() != pointCount
                        : indices.size() != offsets.size()) {
        _Refuse(shape.GetPath(),
                TfStringPrintf("%zu offsets for %zu points", offsets.size(),
                               indices.empty() ? pointCount : indices.size()));
    }
    RigExecShapeDeltas deltas;
    deltas.offsets.assign(offsets.cbegin(), offsets.cend());
    if (indices.empty()) {
        deltas.indices.resize(offsets.size());
        std::iota(deltas.indices.begin(), deltas.indices.end(), 0);
    } else {
        deltas.indices.assign(indices.cbegin(), indices.cend());
    }
    // The evaluator adds up a point that is listed twice.
    const std::set<int> distinct =
        std::is_sorted(deltas.indices.begin(), deltas.indices.end()) &&
                std::adjacent_find(deltas.indices.begin(),
                                   deltas.indices.end()) == deltas.indices.end()
            ? std::set<int>()
            : std::set<int>(deltas.indices.begin(), deltas.indices.end());
    if (!distinct.empty() && distinct.size() != deltas.indices.size()) {
        RigExecShapeDeltas summed;
        summed.indices.assign(distinct.begin(), distinct.end());
        summed.offsets.assign(distinct.size(), GfVec3f(0.0f));
        for (size_t k = 0; k < deltas.indices.size(); ++k) {
            const size_t at = size_t(std::lower_bound(summed.indices.begin(),
                                                      summed.indices.end(),
                                                      deltas.indices[k]) -
                                     summed.indices.begin());
            summed.offsets[at] += deltas.offsets[k];
        }
        deltas = std::move(summed);
    }
    try {
        return _Sorted(deltas, pointCount);
    } catch (const std::invalid_argument &e) {
        _Refuse(shape.GetPath(), e.what());
    }
}

RigExecShapeDeltas
_ReadDense(const VtVec3fArray &points, const VtVec3fArray &mesh)
{
    RigExecShapeDeltas deltas;
    const GfVec3f *p = points.cdata();
    const GfVec3f *m = mesh.cdata();
    for (size_t i = 0; i < points.size(); ++i) {
        const GfVec3f offset = p[i] - m[i];
        if (!_IsZero(offset)) {
            deltas.indices.push_back(int(i));
            deltas.offsets.push_back(offset);
        }
    }
    return deltas;
}

RigExecShapeDeltas
_Read(const _Owner &owner)
{
    const _Source source = _SourceOf(owner.sample);
    if (source.shape) {
        return _ReadSparse(source.shape, owner.pointCount);
    }
    VtVec3fArray mesh;
    const VtVec3fArray points = _DensePoints(owner, source.points, &mesh);
    return _ReadDense(points, mesh);
}

void
_DropZeros(RigExecShapeDeltas *deltas, float tolerance = 0.0f)
{
    size_t kept = 0;
    for (size_t k = 0; k < deltas->indices.size(); ++k) {
        const GfVec3f &offset = deltas->offsets[k];
        if (tolerance > 0.0f ? offset.GetLength() > tolerance
                             : !_IsZero(offset)) {
            deltas->indices[kept] = deltas->indices[k];
            deltas->offsets[kept++] = offset;
        }
    }
    deltas->indices.resize(kept);
    deltas->offsets.resize(kept);
}

/// \p base with \p op(old, edit) at each point of \p edit; both are sorted.
template <class Op>
RigExecShapeDeltas
_Merge(const RigExecShapeDeltas &base, const RigExecShapeDeltas &edit, Op op)
{
    RigExecShapeDeltas out;
    out.indices.reserve(base.indices.size() + edit.indices.size());
    out.offsets.reserve(out.indices.capacity());
    size_t b = 0;
    for (size_t e = 0; e < edit.indices.size(); ++e) {
        const int point = edit.indices[e];
        for (; b < base.indices.size() && base.indices[b] < point; ++b) {
            out.indices.push_back(base.indices[b]);
            out.offsets.push_back(base.offsets[b]);
        }
        GfVec3f old(0.0f);
        if (b < base.indices.size() && base.indices[b] == point) {
            old = base.offsets[b++];
        }
        out.indices.push_back(point);
        out.offsets.push_back(op(old, edit.offsets[e]));
    }
    for (; b < base.indices.size(); ++b) {
        out.indices.push_back(base.indices[b]);
        out.offsets.push_back(base.offsets[b]);
    }
    return out;
}

/// Moves the arrays parallel to pointIndices that RigExec does not read
/// (normals, UsdSkel in-betweens) to a new set of points.
void
_RemapCompanions(const UsdPrim &shape, const VtIntArray &indices,
                 size_t pointCount)
{
    VtVec3fArray oldOffsets;
    VtIntArray oldIndices;
    shape.GetAttribute(_tOffsets).Get(&oldOffsets);
    shape.GetAttribute(_tPointIndices).Get(&oldIndices);
    if (oldIndices == indices) {
        return;
    }
    std::vector<int> slot;
    for (const UsdAttribute &attribute : shape.GetAuthoredAttributes()) {
        if (attribute.GetName() != _tNormalOffsets &&
            !TfStringStartsWith(attribute.GetName(),
                                BlendShapeText::inbetweensPrefix)) {
            continue;
        }
        VtVec3fArray old;
        if (!attribute.Get(&old) || old.empty() ||
            old.size() != oldOffsets.size()) {
            continue;
        }
        if (slot.empty()) {
            slot.assign(pointCount, -1);
            for (size_t k = 0; k < oldOffsets.size(); ++k) {
                slot[size_t(oldIndices.empty() ? int(k)
                                               : oldIndices.AsConst()[k])] =
                    int(k);
            }
        }
        VtVec3fArray moved(indices.size(), GfVec3f(0.0f));
        GfVec3f *out = moved.data();
        for (size_t k = 0; k < indices.size(); ++k) {
            const int from = slot[size_t(indices.AsConst()[k])];
            if (from >= 0) {
                out[k] = old.AsConst()[size_t(from)];
            }
        }
        attribute.Set(moved);
    }
}

/// The arrays of a UsdSkelBlendShape.
struct _Sparse {
    explicit _Sparse(const RigExecShapeDeltas &deltas)
        : offsets(deltas.offsets.begin(), deltas.offsets.end()),
          indices(deltas.indices.begin(), deltas.indices.end())
    {
    }
    void Set(const UsdPrim &shape, size_t pointCount) const
    {
        SdfChangeBlock block;
        _RemapCompanions(shape, indices, pointCount);
        if (!shape.GetAttribute(_tOffsets).Set(offsets) ||
            !shape.GetAttribute(_tPointIndices).Set(indices)) {
            throw std::runtime_error("could not author offsets at " +
                                     shape.GetPath().GetString());
        }
    }
    void Require(const UsdPrim &shape) const
    {
        _RequireValue(shape, _tOffsets, offsets);
        _RequireValue(shape, _tPointIndices, indices);
    }
    VtVec3fArray offsets;
    VtIntArray indices;
};

void
_WriteSparse(const UsdPrim &shape, const RigExecShapeDeltas &deltas,
             size_t pointCount)
{
    const _Sparse arrays(deltas);
    arrays.Set(shape, pointCount);
    arrays.Require(shape);
}

using _EditFn = std::function<RigExecShapeDeltas(const RigExecShapeDeltas &)>;

/// An edit of one sample's offsets, worked out and not yet authored.
struct _Change {
    /// The UsdSkelBlendShape, or the target points property.
    SdfPath store;
    /// The sample's offsets after it.
    RigExecShapeDeltas next;
    size_t pointCount = 0;
    /// The target points after it, of a dense sample.
    VtVec3fArray points;

    void Set(const UsdStagePtr &stage) const
    {
        if (store.IsPrimPath()) {
            _Sparse(next).Set(stage->GetPrimAtPath(store), pointCount);
        } else if (!stage->GetAttributeAtPath(store).Set(points)) {
            throw std::runtime_error("could not author " + store.GetString());
        }
    }
    /// Throws where the stage does not hold what Set gave it.
    void Require(const UsdStagePtr &stage) const
    {
        const UsdPrim prim = stage->GetPrimAtPath(store.GetPrimPath());
        if (store.IsPrimPath()) {
            _Sparse(next).Require(prim);
        } else {
            _RequireValue(prim, store.GetNameToken(), points);
        }
    }
};

/// Reads the sample's offsets and edits them.
_Change
_Plan(const _Owner &owner, const _EditFn &edit, float tolerance = 0.0f)
{
    const _Source source = _SourceOf(owner.sample);
    _Change change;
    change.pointCount = owner.pointCount;
    if (source.shape) {
        change.store = source.shape.GetPath();
        change.next = edit(_ReadSparse(source.shape, owner.pointCount));
        _DropZeros(&change.next, tolerance);
        return change;
    }
    change.store = source.points.GetPath();
    VtVec3fArray mesh;
    change.points = _DensePoints(owner, source.points, &mesh);
    const RigExecShapeDeltas old = _ReadDense(change.points, mesh);
    RigExecShapeDeltas &next = change.next;
    next = edit(old);
    _DropZeros(&next, tolerance);
    // Only the points whose offset changed: the others keep their bits.
    GfVec3f *out = change.points.data();
    size_t b = 0, a = 0;
    while (b < old.indices.size() || a < next.indices.size()) {
        const bool before =
            a == next.indices.size() ||
            (b < old.indices.size() && old.indices[b] < next.indices[a]);
        if (before) {
            const size_t i = size_t(old.indices[b++]);
            out[i] = mesh.AsConst()[i];
            continue;
        }
        const size_t i = size_t(next.indices[a]);
        const bool both =
            b < old.indices.size() && old.indices[b] == next.indices[a];
        if (!both || old.offsets[b] != next.offsets[a]) {
            out[i] = mesh.AsConst()[i] + next.offsets[a];
        }
        ++a;
        b += both;
    }
    return change;
}

void
_Author(const UsdStageRefPtr &stage, const _Change &change)
{
    RigExecStageEdit undo(stage, {change.store.GetPrimPath()});
    change.Set(stage);
    change.Require(stage);
    undo.Keep();
}

/// Reads the sample's offsets, edits them and writes them back.
size_t
_Edit(const _Owner &owner, const _EditFn &edit, float tolerance = 0.0f)
{
    const _Change change = _Plan(owner, edit, tolerance);
    _Author(owner.stage, change);
    return change.next.indices.size();
}

/// Whether a value given to \p property at the edit target stands: nothing
/// stronger has one. False where that is not plain to see.
bool
_Stands(const UsdStagePtr &stage, const SdfPath &property)
{
    const UsdAttribute attribute = stage->GetAttributeAtPath(property);
    if (!attribute) {
        return false;
    }
    const UsdEditTarget &target = stage->GetEditTarget();
    const SdfPropertySpecHandleVector stack = attribute.GetPropertyStack();
    if (!stack.empty() && stack[0]->GetLayer() == target.GetLayer() &&
        stack[0]->GetPath() == target.MapToSpecPath(property)) {
        return true;
    }
    if (!target.GetMapFunction().IsIdentityPathMapping()) {
        return false;
    }
    // A layer of the stage's own is stronger than all that an arc brings in,
    // and among them the order says.
    const SdfLayerHandleVector layers = stage->GetLayerStack();
    const auto at = std::find(layers.begin(), layers.end(), target.GetLayer());
    return at != layers.end() &&
           (stack.empty() || stack[0]->GetPath() != property ||
            std::find(layers.begin(), at, stack[0]->GetLayer()) == at);
}

/// \p plan for each sample, authored as one change of the stage.
std::vector<RigExecShapeEdit>
_EditAll(const UsdStagePtr &stagePtr, const SdfPathVector &samples,
         const std::function<_Change(size_t, const _Owner &,
                                     RigExecShapeEdit *)> &plan)
{
    const UsdStageRefPtr stage = _Stage(stagePtr);
    std::vector<RigExecShapeEdit> out(samples.size());
    /// Parallel: the change of each, or the one that makes its.
    std::vector<_Change> changes(samples.size());
    std::vector<size_t> maker(samples.size());
    std::map<SdfPath, size_t> makers;
    SdfPathVector prims;
    bool stands = true;
    for (size_t k = 0; k < samples.size(); ++k) {
        out[k].path = samples[k];
        maker[k] = k;
        try {
            changes[k] = plan(k, _OwnerOfSample(stage, samples[k]), &out[k]);
        } catch (const std::invalid_argument &e) {
            out[k].reason = e.what();
            continue;
        }
        const _Change &change = changes[k];
        const auto [at, first] = makers.emplace(change.store, k);
        if (!first) {
            const RigExecShapeDeltas &made = changes[at->second].next;
            maker[k] = at->second;
            if (made.indices != change.next.indices ||
                made.offsets != change.next.offsets) {
                out[k].reason = samples[k].GetString() +
                                ": shares its offsets with " +
                                samples[at->second].GetString() +
                                ", which are edited another way";
            } else {
                out[k].shared = samples[at->second];
            }
            continue;
        }
        prims.push_back(change.store.GetPrimPath());
        if (change.store.IsPrimPath()) {
            stands =
                stands &&
                _Stands(stage, change.store.AppendProperty(_tOffsets)) &&
                _Stands(stage, change.store.AppendProperty(_tPointIndices));
        } else {
            stands = stands && _Stands(stage, change.store);
        }
    }
    if (stands) {
        // Nothing can hide what is authored, so no trial is needed.
        RigExecStageEdit undo(stage, prims);
        {
            SdfChangeBlock block;
            for (const auto &entry : makers) {
                changes[entry.second].Set(stage);
            }
        }
        for (const auto &entry : makers) {
            changes[entry.second].Require(stage);
        }
        undo.Keep();
    } else {
        RigExecOneEdit once(stage);
        const UsdStageRefPtr trial = _Stage(once.GetStage());
        for (const auto &entry : makers) {
            try {
                _Author(trial, changes[entry.second]);
            } catch (const std::invalid_argument &e) {
                out[entry.second].reason = e.what();
            }
        }
        once.Commit();
    }
    for (size_t k = 0; k < samples.size(); ++k) {
        if (maker[k] != k && out[k].IsDone()) {
            out[k].reason = out[maker[k]].reason;
        }
        if (out[k].IsDone()) {
            out[k].points = changes[k].next.indices.size();
        } else {
            out[k].shared = SdfPath();
            out[k].unmatched.clear();
        }
    }
    return out;
}

/// Authors one edit after another on a private stage, as one change of
/// \p stage. \p edit throws for one it refuses.
std::vector<RigExecShapeEdit>
_EachAsOne(const UsdStagePtr &stage, const SdfPathVector &paths,
           const std::function<void(const UsdStagePtr &, size_t,
                                    RigExecShapeEdit *)> &edit)
{
    RigExecOneEdit once(_Stage(stage));
    std::vector<RigExecShapeEdit> out(paths.size());
    for (size_t k = 0; k < paths.size(); ++k) {
        out[k].path = paths[k];
        try {
            edit(once.GetStage(), k, &out[k]);
        } catch (const std::exception &e) {
            out[k].reason = e.what();
        }
    }
    once.Commit();
    return out;
}

float
_Activation(const UsdPrim &sample)
{
    float activation = 1.0f;
    if (const UsdAttribute a = sample.GetAttribute(_tActivation)) {
        a.Get(&activation);
    }
    return activation;
}

std::vector<RigExecShapeSampleInfo>
_Samples(const UsdPrim &shape)
{
    std::vector<RigExecShapeSampleInfo> samples;
    for (const SdfPath &path : _Targets(shape, _tSamples)) {
        const UsdPrim prim = shape.GetStage()->GetPrimAtPath(path);
        if (!prim) {
            continue;
        }
        RigExecShapeSampleInfo info;
        info.path = path;
        info.activation = _Activation(prim);
        const SdfPathVector sparse = _Targets(prim, _tBlendShape);
        const SdfPathVector dense = _Targets(prim, _tTargetPoints);
        info.dense = sparse.empty();
        if (!sparse.empty()) {
            info.source = sparse[0];
        } else if (!dense.empty()) {
            info.source = dense[0];
        }
        samples.push_back(std::move(info));
    }
    std::stable_sort(samples.begin(), samples.end(),
                     [](const auto &a, const auto &b) {
                         return a.activation < b.activation;
                     });
    return samples;
}

/// Adds a sample that owns its offsets.
SdfPath
_AddSparseSample(const UsdStageRefPtr &stage, const SdfPath &shape,
                 const std::string &name, float activation,
                 const RigExecShapeDeltas &deltas, size_t pointCount)
{
    RigExecBlendInputHandle input(stage, shape);
    RigExecBlendSampleHandle sample = input.AddSample(name, activation);
    const SdfPath path = sample.GetPath().AppendChild(TfToken("Shape"));
    const UsdPrim blendShape =
        RigExecSchemaPrim::Define(stage, path, _tShapeType).GetPrim();
    _WriteSparse(blendShape, deltas, pointCount);
    sample.SetBlendShape(path);
    _RequireValue(sample.GetPrim(), _tActivation, activation);
    if (!_Has(_Targets(input.GetPrim(), _tSamples), sample.GetPath())) {
        _Hidden(shape.AppendProperty(_tSamples));
    }
    return sample.GetPath();
}

/// The movers of \p mesh points under \p rig in the order they run: children
/// before their parent, siblings last to first.
void
_MoversInOrder(const UsdPrim &prim, const SdfPath &points,
               std::vector<UsdPrim> *movers)
{
    const UsdPrimSiblingRange range = prim.GetChildren();
    const std::vector<UsdPrim> children(range.begin(), range.end());
    for (auto it = children.rbegin(); it != children.rend(); ++it) {
        _MoversInOrder(*it, points, movers);
    }
    if (_Has(_Targets(prim, _tMoves), points)) {
        movers->push_back(prim);
    }
}

SdfPath
_MeshPoints(const UsdStagePtr &stage, const SdfPath &mesh)
{
    const SdfPath points =
        mesh.IsPropertyPath() ? mesh : mesh.AppendProperty(_tPoints);
    if (mesh.IsEmpty() || !stage->GetAttributeAtPath(points)) {
        _Refuse(mesh, "has no points");
    }
    return points;
}

/// One property that points at a prim or below it.
struct _Referrer {
    UsdProperty property;
    bool inside = false;
};

/// The targets of a relationship, or the sources of an attribute.
SdfPathVector
_PointsAt(const UsdProperty &property)
{
    SdfPathVector targets;
    if (const UsdRelationship rel = property.As<UsdRelationship>()) {
        rel.GetTargets(&targets);
    } else {
        targets = _Connections(property.As<UsdAttribute>());
    }
    return targets;
}

/// Every property of the stage that points at a prim of \p paths or below it.
SdfPathVector
_Pointing(const UsdStagePtr &stage, const SdfPathVector &paths)
{
    const auto found = _OfEach<SdfPathVector>(
        UsdPrimRange::Stage(stage, UsdPrimAllPrimsPredicate),
        [&](const UsdPrim &prim) {
            SdfPathVector of;
            for (const UsdProperty &property : prim.GetAuthoredProperties()) {
                const SdfPathVector targets = _PointsAt(property);
                if (std::any_of(
                        targets.begin(), targets.end(), [&](const SdfPath &t) {
                            return std::any_of(paths.begin(), paths.end(),
                                               [&](const SdfPath &path) {
                                                   return t.HasPrefix(path);
                                               });
                        })) {
                    of.push_back(property.GetPath());
                }
            }
            return of;
        });
    SdfPathVector pointing;
    for (const auto &[prim, of] : found) {
        pointing.insert(pointing.end(), of.begin(), of.end());
    }
    return pointing;
}

/// The ones of \p pointing that point at \p path now.
std::vector<_Referrer>
_ReferrersOf(const UsdStagePtr &stage, const SdfPath &path,
             const SdfPathVector &pointing)
{
    std::vector<_Referrer> referrers;
    for (const SdfPath &from : pointing) {
        const UsdProperty property = stage->GetPropertyAtPath(from);
        const SdfPathVector targets =
            property ? _PointsAt(property) : SdfPathVector();
        if (std::any_of(targets.begin(), targets.end(),
                        [&](const SdfPath &t) { return t.HasPrefix(path); })) {
            referrers.push_back({property, from.HasPrefix(path)});
        }
    }
    return referrers;
}

std::vector<_Referrer>
_ReferrersOf(const UsdStagePtr &stage, const SdfPath &path)
{
    return _ReferrersOf(stage, path, _Pointing(stage, {path}));
}

/// Whether \p spec, of a relationship or an attribute, may name a prim called
/// \p name: an arc can map the paths another layer holds, but not their names.
bool
_MayName(const SdfPropertySpecHandle &spec, const TfToken &name)
{
    SdfPathVector paths;
    if (const auto rel = TfDynamic_cast<SdfRelationshipSpecHandle>(spec)) {
        paths = rel->GetTargetPathList().GetAppliedItems();
    } else if (const auto attribute =
                   TfDynamic_cast<SdfAttributeSpecHandle>(spec)) {
        paths = attribute->GetConnectionPathList().GetAppliedItems();
    }
    for (const SdfPath &path : paths) {
        for (SdfPath at = path.GetPrimPath();
             !at.IsEmpty() && !at.IsAbsoluteRootPath();
             at = at.GetParentPath()) {
            if (at.GetNameToken() == name) {
                return true;
            }
        }
    }
    return false;
}

/// Whether every opinion on \p prim is in the edit target's layer.
bool
_OnlyInEditTarget(const UsdPrim &prim)
{
    const UsdStagePtr stage = prim.GetStage();
    const SdfLayerHandle &layer = stage->GetEditTarget().GetLayer();
    const SdfPath spec = RigExecEditSpecPath(stage, prim.GetPath());
    for (const SdfPrimSpecHandle &opinion : prim.GetPrimStack()) {
        if (opinion->GetLayer() != layer || opinion->GetPath() != spec) {
            return false;
        }
    }
    return true;
}

/// Removes \p prim, or deactivates it where another layer defines it.
void
_RemovePrim(const UsdStageRefPtr &stage, const UsdPrim &prim)
{
    const SdfPath path = prim.GetPath();
    if (_OnlyInEditTarget(prim)) {
        stage->RemovePrim(path);
    } else {
        prim.SetActive(false);
    }
    if (const UsdPrim left = stage->GetPrimAtPath(path)) {
        if (left.IsActive()) {
            _Hidden(path);
        }
    }
}

/// The shape that math mover \p mover multiplies or clamps what it moves by,
/// or empty when that is not another shape's weight.
SdfPath
_ShapeOperand(const UsdPrim &mover)
{
    TfToken operation;
    mover.GetAttribute(_tOperation).Get(&operation);
    const SdfPathVector sources =
        _Connections(mover.GetAttribute(operation == _tMultiply ? _tValue
                                        : operation == _tClamp  ? _tMax
                                                                : TfToken()));
    if (sources.size() != 1 || sources[0].GetNameToken() != _tWeight) {
        return SdfPath();
    }
    const UsdPrim shape =
        mover.GetStage()->GetPrimAtPath(sources[0].GetPrimPath());
    return shape && shape.GetTypeName() == _tInput ? shape.GetPath()
                                                   : SdfPath();
}

/// The shape a combination mover reads, or empty when \p mover is not one:
/// a multiply or clamp of a shape's weight by another shape's.
SdfPath
_CombinedShape(const UsdPrim &mover, const SdfPath &weight)
{
    return mover.GetTypeName() == _tFloatMath &&
                   _Targets(mover, _tMoves) == SdfPathVector{weight}
               ? _ShapeOperand(mover)
               : SdfPath();
}

/// The movers that combine other shapes into \p shape's weight, and the ones
/// beside them that keep a product from going below 0. \p among has every prim
/// that may be one of the former, each once.
template <class Prims>
std::vector<UsdPrim>
_CombinationAmong(const Prims &among, const SdfPath &shape)
{
    std::vector<UsdPrim> movers;
    std::set<UsdPrim> scopes;
    const SdfPath weight = shape.AppendProperty(_tWeight);
    for (const UsdPrim &prim : among) {
        if (!_CombinedShape(prim, weight).IsEmpty()) {
            movers.push_back(prim);
            scopes.insert(prim.GetParent());
        }
    }
    for (const UsdPrim &scope : scopes) {
        for (const UsdPrim &prim : scope.GetChildren()) {
            TfToken operation;
            if (prim.GetTypeName() == _tFloatMath &&
                _Targets(prim, _tMoves) == SdfPathVector{weight} &&
                prim.GetAttribute(_tOperation).Get(&operation) &&
                operation == _tClamp &&
                _Connections(prim.GetAttribute(_tMax)).empty()) {
                movers.push_back(prim);
            }
        }
    }
    return movers;
}

/// The same from \p movers, the rig's by what they move: a combination's
/// all move the shape's weight.
std::vector<UsdPrim>
_CombinationOf(const std::map<SdfPath, std::vector<UsdPrim>> &movers,
               const SdfPath &shape)
{
    const auto found = movers.find(shape.AppendProperty(_tWeight));
    return found == movers.end() ? std::vector<UsdPrim>()
                                 : _CombinationAmong(found->second, shape);
}

/// Removes \p movers, the combination of \p shape, and its chain, which
/// nothing else uses.
void
_RemoveCombination(const UsdStageRefPtr &stage, const UsdPrim &rig,
                   const SdfPath &shape, const std::vector<UsdPrim> &movers)
{
    if (movers.empty()) {
        return;
    }
    for (const UsdPrim &mover : movers) {
        const SdfPath chain = mover.GetPath().GetParentPath();
        _RemovePrim(stage, mover);
        const UsdPrim scope = stage->GetPrimAtPath(chain);
        if (scope && scope.GetTypeName() == "Scope" &&
            scope.GetParent() != rig && scope.GetAllChildren().empty() &&
            _OnlyInEditTarget(scope)) {
            stage->RemovePrim(chain);
        }
    }
    // The movers revised it from 1.
    RigExecBlendInputHandle(stage, shape).SetWeight(0.0f);
    _RequireValue(stage->GetPrimAtPath(shape), _tWeight, 0.0f);
}

/// The movers under \p rig of anything but points, by what they move.
std::map<SdfPath, std::vector<UsdPrim>>
_PropertyMovers(const UsdPrim &rig)
{
    std::map<SdfPath, std::vector<UsdPrim>> movers;
    for (const auto &[prim, targets] :
         _OfEach<SdfPathVector>(UsdPrimRange(rig), [](const UsdPrim &prim) {
             return _Targets(prim, _tMoves);
         })) {
        for (const SdfPath &target : targets) {
            if (target.IsPropertyPath() && target.GetNameToken() != _tPoints) {
                movers[target].push_back(prim);
            }
        }
    }
    return movers;
}

/// Whether \p property takes its value from \p weight, through connections
/// and \p movers.
bool
_DependsOn(const UsdStagePtr &stage,
           const std::map<SdfPath, std::vector<UsdPrim>> &movers,
           const SdfPath &property, const SdfPath &weight)
{
    std::set<SdfPath> seen;
    SdfPathVector open{property};
    while (!open.empty()) {
        const SdfPath at = open.back();
        open.pop_back();
        if (at == weight) {
            return true;
        }
        if (!seen.insert(at).second) {
            continue;
        }
        const SdfPathVector next = _Connections(stage->GetAttributeAtPath(at));
        open.insert(open.end(), next.begin(), next.end());
        const auto found = movers.find(at);
        if (found == movers.end()) {
            continue;
        }
        for (const UsdPrim &mover : found->second) {
            for (const UsdAttribute &a : mover.GetAuthoredAttributes()) {
                const SdfPathVector more = _Connections(a);
                open.insert(open.end(), more.begin(), more.end());
            }
        }
    }
    return false;
}

_EditFn
_Adding(RigExecShapeDeltas edit)
{
    return [edit = std::move(edit)](const RigExecShapeDeltas &old) {
        return _Merge(old, edit,
                      [](const GfVec3f &a, const GfVec3f &b) { return a + b; });
    };
}

_EditFn
_Replacing(RigExecShapeDeltas edit, bool wholeShape)
{
    return [edit = std::move(edit), wholeShape](const RigExecShapeDeltas &old) {
        return wholeShape
                   ? edit
                   : _Merge(old, edit, [](const GfVec3f &, const GfVec3f &b) {
                         return b;
                     });
    };
}

void
_CheckAmounts(const std::vector<int> &points, const std::vector<float> &amounts)
{
    if (!amounts.empty() && amounts.size() != points.size()) {
        throw std::invalid_argument(TfStringPrintf(
            "%zu points but %zu amounts", points.size(), amounts.size()));
    }
    for (float amount : amounts) {
        if (!(amount >= 0.0f && amount <= 1.0f)) {
            throw std::invalid_argument("an erase amount is outside [0, 1]");
        }
    }
}

_EditFn
_Erasing(const std::vector<int> &points, const std::vector<float> &amounts,
         size_t pointCount)
{
    std::vector<float> keep(pointCount, 1.0f);
    for (size_t k = 0; k < points.size(); ++k) {
        if (points[k] < 0 || size_t(points[k]) >= pointCount) {
            throw std::invalid_argument(
                TfStringPrintf("point %d is not on the mesh, which has %zu",
                               points[k], pointCount));
        }
        keep[size_t(points[k])] = 1.0f - (amounts.empty() ? 1.0f : amounts[k]);
    }
    return [keep = std::move(keep)](RigExecShapeDeltas next) {
        for (size_t k = 0; k < next.indices.size(); ++k) {
            next.offsets[k] *= keep[size_t(next.indices[k])];
        }
        return next;
    };
}

_EditFn
_Scaling(float factor, const std::vector<int> &points, size_t pointCount)
{
    return [factor, mask = _Mask(points, pointCount)](RigExecShapeDeltas next) {
        for (size_t k = 0; k < next.indices.size(); ++k) {
            if (mask[size_t(next.indices[k])]) {
                next.offsets[k] *= factor;
            }
        }
        return next;
    };
}

/// Reflects \p from's offsets into \p owner's. See RigExecMirrorShapeDeltas.
_Change
_PlanMirror(const _Owner &from, const _Owner &owner,
            const std::vector<int> &pointMap, int axis, RigExecShapeMirror mode,
            const std::vector<int> &sources, std::vector<int> *unmatched)
{
    const size_t count = owner.pointCount;
    if (from.pointCount != count) {
        _Refuse(owner.sample.GetPath(),
                TfStringPrintf("its mesh has %zu points, the other %zu", count,
                               from.pointCount));
    }
    if (axis < 0 || axis > 2) {
        throw std::invalid_argument("the mirror axis must be 0, 1 or 2");
    }
    if (pointMap.size() != count) {
        throw std::invalid_argument(
            TfStringPrintf("the point map has %zu points, the mesh %zu",
                           pointMap.size(), count));
    }
    for (size_t i = 0; i < count; ++i) {
        const int opposite = pointMap[i];
        if (opposite != -1 && (opposite < 0 || size_t(opposite) >= count ||
                               size_t(pointMap[size_t(opposite)]) != i)) {
            throw std::invalid_argument(TfStringPrintf(
                "the point map does not pair point %zu both ways", i));
        }
    }
    std::vector<char> source(count, 0);
    if (mode == RigExecShapeMirror::Mirror) {
        if (sources.empty()) {
            throw std::invalid_argument("mirroring needs the points of the "
                                        "side to copy from");
        }
        source = _Mask(sources, count);
        for (int point : sources) {
            const int opposite = pointMap[size_t(point)];
            if (opposite >= 0 && opposite != point &&
                source[size_t(opposite)]) {
                throw std::invalid_argument(TfStringPrintf(
                    "points %d and %d mirror each other and are both sources",
                    point, opposite));
            }
        }
    }
    const auto spread = [count](const RigExecShapeDeltas &deltas) {
        std::vector<GfVec3f> dense(count, GfVec3f(0.0f));
        for (size_t k = 0; k < deltas.indices.size(); ++k) {
            dense[size_t(deltas.indices[k])] = deltas.offsets[k];
        }
        return dense;
    };
    const std::vector<GfVec3f> dense = spread(_Read(from));
    if (unmatched) {
        unmatched->clear();
        for (size_t i = 0; i < count; ++i) {
            if (pointMap[i] < 0 && !_IsZero(dense[i]) &&
                (mode == RigExecShapeMirror::Flip || source[i])) {
                unmatched->push_back(int(i));
            }
        }
    }
    return _Plan(owner, [&](const RigExecShapeDeltas &old) {
        const std::vector<GfVec3f> kept = spread(old);
        RigExecShapeDeltas next;
        for (size_t i = 0; i < count; ++i) {
            const int opposite = pointMap[i];
            GfVec3f offset = kept[i];
            if (mode == RigExecShapeMirror::Flip) {
                if (opposite >= 0) {
                    offset = dense[size_t(opposite)];
                    offset[axis] = -offset[axis];
                }
            } else if (opposite == int(i)) {
                if (source[i]) {
                    offset = dense[i];
                    offset[axis] =
                        owner.sample == from.sample ? 0.0f : -offset[axis];
                }
            } else if (opposite >= 0 && source[size_t(opposite)]) {
                offset = dense[size_t(opposite)];
                offset[axis] = -offset[axis];
            }
            if (!_IsZero(offset)) {
                next.indices.push_back(int(i));
                next.offsets.push_back(offset);
            }
        }
        return next;
    });
}

void
_RequireEach(const SdfPathVector &samples, size_t count)
{
    if (samples.size() != count) {
        throw std::invalid_argument(TfStringPrintf(
            "%zu samples but offsets for %zu", samples.size(), count));
    }
}

} // namespace

std::vector<RigExecShapeInfo>
RigExecListShapes(const UsdStagePtr &stage, const SdfPath &mover)
{
    const UsdPrim prim = stage ? stage->GetPrimAtPath(mover) : UsdPrim();
    if (!prim ||
        (prim.GetTypeName() != _tMover && prim.GetTypeName() != _tMlMover)) {
        _Refuse(mover, "is not a blend shape mover");
    }
    SdfPathVector inputs = _Targets(prim, _tBlendInputs);
    const size_t on = inputs.size();
    SdfPathVector sorted = inputs;
    std::sort(sorted.begin(), sorted.end());
    for (const UsdPrim &child : prim.GetChildren()) {
        if (child.GetTypeName() == _tInput &&
            !std::binary_search(sorted.begin(), sorted.end(),
                                child.GetPath())) {
            inputs.push_back(child.GetPath());
        }
    }
    // One walk: what combines into each shape's weight.
    std::map<SdfPath, SdfPathVector> combined;
    for (const SdfPath &path : inputs) {
        combined[path];
    }
    for (const UsdPrim &p : UsdPrimRange(_RigOf(prim))) {
        if (p.GetTypeName() != _tFloatMath) {
            continue;
        }
        const SdfPathVector moves = _Targets(p, _tMoves);
        if (moves.size() != 1 || moves[0].GetNameToken() != _tWeight) {
            continue;
        }
        const auto shape = combined.find(moves[0].GetPrimPath());
        if (shape == combined.end()) {
            continue;
        }
        const SdfPath other = _ShapeOperand(p);
        if (!other.IsEmpty()) {
            shape->second.push_back(other);
        }
    }
    std::vector<RigExecShapeInfo> shapes;
    for (size_t k = 0; k < inputs.size(); ++k) {
        const SdfPath &path = inputs[k];
        const UsdPrim shape = stage->GetPrimAtPath(path);
        if (!shape) {
            continue;
        }
        RigExecShapeInfo info;
        info.path = path;
        info.on = k < on;
        const UsdAttribute weight = shape.GetAttribute(_tWeight);
        if (weight) {
            weight.Get(&info.weight);
        }
        const SdfPathVector sources = _Connections(weight);
        if (!sources.empty()) {
            info.weightSource = sources[0];
            const UsdPrim pose = stage->GetPrimAtPath(sources[0].GetPrimPath());
            if (pose && pose.GetTypeName() == _tPose &&
                pose.GetParent().GetTypeName() == _tInterpolator) {
                info.interpolator = pose.GetParent().GetPath();
            }
        }
        info.combinedShapes = combined[path];
        info.samples = _Samples(shape);
        shapes.push_back(std::move(info));
    }
    return shapes;
}

SdfPath
RigExecFindBlendShapeMover(const UsdStagePtr &stage, const SdfPath &rig,
                           const SdfPath &mesh)
{
    const UsdPrim root = _Typed(stage, rig, _tRoot);
    std::vector<UsdPrim> movers;
    _MoversInOrder(root, _MeshPoints(stage, mesh), &movers);
    for (const UsdPrim &mover : movers) {
        if (mover.GetTypeName() == _tMover) {
            return mover.GetPath();
        }
    }
    return SdfPath();
}

SdfPath
RigExecEnsureBlendShapeMover(const UsdStagePtr &stagePtr, const SdfPath &rig,
                             const SdfPath &mesh, const std::string &name)
{
    RigExecOneEdit once(stagePtr);
    const UsdStageRefPtr stage = _Stage(once.GetStage());
    const SdfPath found = RigExecFindBlendShapeMover(stage, rig, mesh);
    if (!found.IsEmpty()) {
        return found;
    }
    _RequireName(name);
    const SdfPath points = _MeshPoints(stage, mesh);
    std::vector<UsdPrim> movers;
    _MoversInOrder(stage->GetPrimAtPath(rig), points, &movers);

    const auto first = [&] {
        std::vector<UsdPrim> order;
        _MoversInOrder(stage->GetPrimAtPath(rig), points, &order);
        return order.empty() ? SdfPath() : order.front().GetPath();
    };
    if (movers.empty()) {
        RigExecStageEdit undo(stage, {rig});
        RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, rig);
        const std::string chain =
            _UniqueName(stage, rig.AppendChild(TfToken("Movers")), name);
        const SdfPath path = builder.NewMoverChain(chain, points)
                                 .AddBlendShapeMover(name)
                                 .GetPath();
        undo.Keep();
        once.Commit();
        return path;
    }
    // A layer weaker than the one that lists the siblings cannot put another
    // after them; a child still runs before its mover.
    for (const UsdPrim &parent : {movers.front().GetParent(), movers.front()}) {
        RigExecStageEdit undo(stage, {rig});
        const SdfPath path = parent.GetPath().AppendChild(
            TfToken(_UniqueName(stage, parent.GetPath(), name)));
        const RigExecSchemaPrim mover =
            RigExecSchemaPrim::Define(stage, path, _tMover);
        mover.ApplyAPI(_tMoverApi);
        mover.ApplyAPI(_tNodeGraphApi);
        mover.SetRelationship(_tMoves, {points});
        if (first() == path) {
            undo.Keep();
            once.Commit();
            return path;
        }
    }
    _Refuse(movers.front().GetPath(), "no mover this edit target makes can "
                                      "run before it");
}

SdfPath
RigExecCreateShape(const UsdStagePtr &stagePtr, const SdfPath &mover,
                   const std::string &name)
{
    RigExecOneEdit once(stagePtr);
    const UsdStageRefPtr stage = _Stage(once.GetStage());
    const UsdPrim prim = _Typed(stage, mover, _tMover);
    _RequireName(name);
    if (stage->GetPrimAtPath(mover.AppendChild(TfToken(name)))) {
        _Refuse(mover, "already has a shape named " + name);
    }
    RigExecStageEdit undo(stage, {mover});
    RigExecBlendShapeMoverHandle handle(stage, mover);
    const RigExecBlendInputHandle shape = handle.AddBlendInput(name, 0.0f);
    _AddSparseSample(stage, shape.GetPath(), "Full", 1.0f, {}, 0);
    if (!_Has(_Targets(prim, _tBlendInputs), shape.GetPath())) {
        _Hidden(mover.AppendProperty(_tBlendInputs));
    }
    undo.Keep();
    once.Commit();
    return shape.GetPath();
}

SdfPath
RigExecRenameShape(const UsdStagePtr &stagePtr, const SdfPath &shape,
                   const std::string &name)
{
    const UsdStageRefPtr stage = _Stage(stagePtr);
    const UsdPrim prim = _Typed(stage, shape, _tInput);
    _RequireName(name);
    const SdfPath renamed = shape.ReplaceName(TfToken(name));
    if (renamed == shape) {
        return shape;
    }
    if (stage->GetPrimAtPath(renamed)) {
        _Refuse(renamed, "already exists");
    }
    if (!_OnlyInEditTarget(prim)) {
        _Refuse(shape, "another layer defines it, and only the edit target's "
                       "can be renamed");
    }
    const SdfLayerHandle layer = stage->GetEditTarget().GetLayer();
    SdfPathVector touched{shape.GetParentPath()}, referrers;
    std::vector<SdfPropertySpecHandle> specs;
    for (const _Referrer &referrer : _ReferrersOf(stage, shape)) {
        for (const SdfPropertySpecHandle &spec :
             referrer.property.GetPropertyStack()) {
            if (spec->GetLayer() != layer) {
                if (!_MayName(spec, shape.GetNameToken())) {
                    continue;
                }
                _Refuse(referrer.property.GetPath(),
                        "points at the shape from " +
                            spec->GetLayer()->GetDisplayName());
            }
            specs.push_back(spec);
        }
        if (!referrer.inside) {
            touched.push_back(referrer.property.GetPrimPath());
        }
        referrers.push_back(referrer.property.GetPath());
    }

    RigExecStageEdit undo(stage, touched);
    const SdfPath oldSpec = RigExecEditSpecPath(stage, shape);
    const SdfPath from = oldSpec.StripAllVariantSelections();
    const SdfPath to = from.ReplaceName(TfToken(name));
    const auto retarget = [&](const SdfPath &path) -> std::optional<SdfPath> {
        return path.ReplacePrefix(from, to);
    };
    bool ok = true;
    {
        SdfChangeBlock block;
        for (const SdfPropertySpecHandle &spec : specs) {
            if (const auto rel =
                    TfDynamic_cast<SdfRelationshipSpecHandle>(spec)) {
                rel->GetTargetPathList().ModifyItemEdits(retarget);
            } else if (const auto attribute =
                           TfDynamic_cast<SdfAttributeSpecHandle>(spec)) {
                attribute->GetConnectionPathList().ModifyItemEdits(retarget);
            }
        }
        const SdfPrimSpecHandle spec = layer->GetPrimAtPath(oldSpec);
        if (const SdfPrimSpecHandle parent = spec->GetNameParent()) {
            parent->GetNameChildrenOrder().Replace(shape.GetNameToken(),
                                                   TfToken(name));
        }
        ok = spec->SetName(name);
    }
    if (!ok || !stage->GetPrimAtPath(renamed) ||
        !_ReferrersOf(stage, shape).empty() ||
        _ReferrersOf(stage, renamed).size() != referrers.size()) {
        throw std::runtime_error("could not rename " + shape.GetString());
    }
    undo.Keep();
    return renamed;
}

SdfPath
RigExecDuplicateShape(const UsdStagePtr &stagePtr, const SdfPath &shape,
                      const std::string &name)
{
    RigExecOneEdit once(stagePtr);
    const _Owner owner = _OwnerOfShape(once.GetStage(), shape);
    const UsdStageRefPtr &stage = owner.stage;
    const SdfPath mover = owner.mover.GetPath();
    _RequireName(name);
    if (stage->GetPrimAtPath(mover.AppendChild(TfToken(name)))) {
        _Refuse(mover, "already has a shape named " + name);
    }
    struct _Copy {
        std::string name;
        float activation;
        RigExecShapeDeltas deltas;
    };
    std::vector<_Copy> copies;
    for (const RigExecShapeSampleInfo &sample : _Samples(owner.shape)) {
        copies.push_back({sample.path.GetName(), sample.activation,
                          _Read(_OwnerOfSample(stage, sample.path))});
    }
    if (copies.empty()) {
        _Refuse(shape, "has no samples");
    }
    RigExecStageEdit undo(stage, {mover});
    RigExecBlendShapeMoverHandle handle(stage, mover);
    const SdfPath path = handle.AddBlendInput(name, 0.0f).GetPath();
    for (const _Copy &copy : copies) {
        _AddSparseSample(stage, path, _UniqueName(stage, path, copy.name),
                         copy.activation, copy.deltas, owner.pointCount);
    }
    if (!_Has(_Targets(owner.mover, _tBlendInputs), path)) {
        _Hidden(mover.AppendProperty(_tBlendInputs));
    }
    undo.Keep();
    once.Commit();
    return path;
}

namespace {

/// \p pointing has the properties that may read the shape.
void
_RemoveShape(const UsdStagePtr &stage, const SdfPath &shape,
             const SdfPathVector &pointing)
{
    const _Owner owner = _OwnerOfShape(stage, shape);
    const std::vector<_Referrer> referrers =
        _ReferrersOf(owner.stage, shape, pointing);
    // Its movers move the weight, so they are among what points at the shape.
    std::vector<UsdPrim> among;
    for (const _Referrer &referrer : referrers) {
        const UsdPrim prim = referrer.property.GetPrim();
        if (prim.GetPath().HasPrefix(owner.rig.GetPath()) &&
            (among.empty() || among.back() != prim)) {
            among.push_back(prim);
        }
    }
    const std::vector<UsdPrim> combination = _CombinationAmong(among, shape);
    for (const _Referrer &referrer : referrers) {
        const SdfPath prim = referrer.property.GetPrimPath();
        const bool own = referrer.inside ||
                         (prim == owner.mover.GetPath() &&
                          referrer.property.GetName() == _tBlendInputs) ||
                         std::any_of(combination.begin(), combination.end(),
                                     [&](const UsdPrim &mover) {
                                         return mover.GetPath() == prim;
                                     });
        if (!own) {
            _Refuse(shape,
                    "is read by " + referrer.property.GetPath().GetString());
        }
    }
    SdfPathVector inputs = _Targets(owner.mover, _tBlendInputs);
    inputs.erase(std::remove(inputs.begin(), inputs.end(), shape),
                 inputs.end());
    // Only what is touched is kept for undoing: the rig may be large.
    RigExecStageEdit undo(
        owner.stage, combination.empty() ? SdfPathVector{owner.mover.GetPath(),
                                                         shape.GetParentPath()}
                                         : SdfPathVector{owner.rig.GetPath()});
    _RemoveCombination(owner.stage, owner.rig, shape, combination);
    _SetTargets(owner.stage, owner.mover, _tBlendInputs, inputs);
    _RemovePrim(owner.stage, owner.shape);
    undo.Keep();
}

/// \p pointing has the properties that may read the sample.
void
_RemoveInBetween(const UsdStagePtr &stage, const SdfPath &sample,
                 const SdfPathVector &pointing)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    SdfPathVector samples = _Targets(owner.shape, _tSamples);
    samples.erase(std::remove(samples.begin(), samples.end(), sample),
                  samples.end());
    if (samples.empty()) {
        _Refuse(sample, "is the shape's only sample; remove the shape");
    }
    for (const _Referrer &referrer :
         _ReferrersOf(owner.stage, sample, pointing)) {
        if (!referrer.inside &&
            referrer.property.GetPath() !=
                owner.shape.GetPath().AppendProperty(_tSamples)) {
            _Refuse(sample,
                    "is read by " + referrer.property.GetPath().GetString());
        }
    }
    RigExecStageEdit undo(owner.stage,
                          {owner.shape.GetPath(), sample.GetParentPath()});
    _SetTargets(owner.stage, owner.shape, _tSamples, samples);
    _RemovePrim(owner.stage, owner.sample);
    undo.Keep();
}
} // namespace

void
RigExecRemoveShape(const UsdStagePtr &stage, const SdfPath &shape)
{
    RigExecOneEdit once(stage);
    _RemoveShape(once.GetStage(), shape, _Pointing(once.GetStage(), {shape}));
    once.Commit();
}

std::vector<RigExecShapeEdit>
RigExecRemoveShapes(const UsdStagePtr &stage, const SdfPathVector &paths)
{
    RigExecOneEdit once(_Stage(stage));
    const UsdStagePtr &trial = once.GetStage();
    std::vector<RigExecShapeEdit> out(paths.size());
    std::vector<size_t> left;
    for (size_t k = 0; k < paths.size(); ++k) {
        out[k].path = paths[k];
        left.push_back(k);
    }
    const SdfPathVector pointing = _Pointing(trial, paths);
    // What one of them reads may go once it has: again until none does.
    SdfPathVector gone;
    for (size_t before = 0; before != left.size();) {
        before = left.size();
        std::vector<size_t> refused;
        for (size_t k : left) {
            const SdfPath &path = paths[k];
            out[k].reason.clear();
            if (std::any_of(gone.begin(), gone.end(), [&](const SdfPath &p) {
                    return path.HasPrefix(p);
                })) {
                continue;
            }
            const UsdPrim prim = trial->GetPrimAtPath(path);
            try {
                if (prim && prim.GetTypeName() == _tSample) {
                    _RemoveInBetween(trial, path, pointing);
                } else {
                    _RemoveShape(trial, path, pointing);
                }
                gone.push_back(path);
            } catch (const std::exception &e) {
                out[k].reason = e.what();
                refused.push_back(k);
            }
        }
        left = std::move(refused);
    }
    once.Commit();
    return out;
}

std::vector<RigExecShapeEdit>
RigExecDuplicateShapes(
    const UsdStagePtr &stage,
    const std::vector<std::pair<SdfPath, std::string>> &shapes)
{
    SdfPathVector paths;
    for (const auto &shape : shapes) {
        paths.push_back(shape.first);
    }
    return _EachAsOne(
        stage, paths,
        [&](const UsdStagePtr &trial, size_t k, RigExecShapeEdit *edit) {
            edit->made =
                RigExecDuplicateShape(trial, shapes[k].first, shapes[k].second);
        });
}

std::vector<RigExecShapeEdit>
RigExecSetShapesOn(const UsdStagePtr &stage, const SdfPathVector &shapes,
                   bool on)
{
    return _EachAsOne(
        stage, shapes,
        [&](const UsdStagePtr &trial, size_t k, RigExecShapeEdit *) {
            const _Owner owner = _OwnerOfShape(trial, shapes[k]);
            SdfPathVector inputs = _Targets(owner.mover, _tBlendInputs);
            const auto at = std::find(inputs.begin(), inputs.end(), shapes[k]);
            if ((at != inputs.end()) == on) {
                return;
            }
            if (on) {
                // Ahead of the first one that follows it among the children.
                SdfPathVector after;
                bool found = false;
                for (const UsdPrim &child : owner.mover.GetChildren()) {
                    if (found) {
                        after.push_back(child.GetPath());
                    }
                    found = found || child == owner.shape;
                }
                inputs.insert(std::find_first_of(inputs.begin(), inputs.end(),
                                                 after.begin(), after.end()),
                              shapes[k]);
            } else {
                inputs.erase(at);
            }
            RigExecStageEdit undo(trial, {owner.mover.GetPath()});
            _SetTargets(owner.stage, owner.mover, _tBlendInputs, inputs);
            undo.Keep();
        });
}

SdfPath
RigExecAddInBetween(const UsdStagePtr &stagePtr, const SdfPath &shape,
                    float activation, const std::string &name)
{
    RigExecOneEdit once(stagePtr);
    const _Owner owner = _OwnerOfShape(once.GetStage(), shape);
    if (!std::isfinite(activation) || activation <= 0.0f) {
        _Refuse(shape, "an in-between needs an activation above 0");
    }
    const std::vector<RigExecShapeSampleInfo> samples = _Samples(owner.shape);
    const RigExecShapeSampleInfo *below = nullptr, *above = nullptr;
    for (const RigExecShapeSampleInfo &sample : samples) {
        if (sample.activation == activation) {
            _Refuse(sample.path, "already stands at that activation");
        }
        if (sample.activation < activation) {
            below = &sample;
        } else if (!above) {
            above = &sample;
        }
    }
    const auto read = [&](const RigExecShapeSampleInfo *sample) {
        return sample ? _Read(_OwnerOfSample(owner.stage, sample->path))
                      : RigExecShapeDeltas();
    };
    // The evaluator holds the last sample past its activation, and starts
    // from no offset at 0.
    RigExecShapeDeltas deltas = read(below);
    if (above) {
        const float lower = below ? below->activation : 0.0f;
        const float t = (activation - lower) / (above->activation - lower);
        for (GfVec3f &offset : deltas.offsets) {
            offset *= 1.0f - t;
        }
        deltas = _Merge(deltas, read(above),
                        [t](const GfVec3f &old, const GfVec3f &upper) {
                            return old + upper * t;
                        });
    }
    _DropZeros(&deltas);
    std::string unique = name;
    if (unique.empty()) {
        unique = _UniqueName(
            owner.stage, shape,
            TfStringPrintf("At%03ld", std::lround(activation * 100.0f)));
    }
    _RequireName(unique);
    if (owner.stage->GetPrimAtPath(shape.AppendChild(TfToken(unique)))) {
        _Refuse(shape, "already has a sample named " + unique);
    }
    RigExecStageEdit undo(owner.stage, {shape});
    const SdfPath path = _AddSparseSample(owner.stage, shape, unique,
                                          activation, deltas, owner.pointCount);
    undo.Keep();
    once.Commit();
    return path;
}

void
RigExecRemoveInBetween(const UsdStagePtr &stage, const SdfPath &sample)
{
    RigExecOneEdit once(stage);
    _RemoveInBetween(once.GetStage(), sample,
                     _Pointing(once.GetStage(), {sample}));
    once.Commit();
}

RigExecShapeDeltas
RigExecReadShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample)
{
    RigExecShapeDeltas deltas = _Read(_OwnerOfSample(stage, sample));
    _DropZeros(&deltas);
    return deltas;
}

size_t
RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                      const RigExecShapeDeltas &deltas)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    const RigExecShapeDeltas edit = _Sorted(deltas, owner.pointCount);
    return _Edit(owner, _Adding(edit));
}

std::vector<RigExecShapeEdit>
RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                      const RigExecShapeDeltas &deltas)
{
    return _EditAll(
        stage, samples, [&](size_t, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(owner, _Adding(_Sorted(deltas, owner.pointCount)));
        });
}

std::vector<RigExecShapeEdit>
RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                      const std::vector<RigExecShapeDeltas> &deltas)
{
    _RequireEach(samples, deltas.size());
    return _EditAll(
        stage, samples, [&](size_t k, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(owner, _Adding(_Sorted(deltas[k], owner.pointCount)));
        });
}

size_t
RigExecReplaceShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                          const RigExecShapeDeltas &deltas, bool wholeShape)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    const RigExecShapeDeltas edit = _Sorted(deltas, owner.pointCount);
    return _Edit(owner, _Replacing(edit, wholeShape));
}

std::vector<RigExecShapeEdit>
RigExecReplaceShapeDeltas(const UsdStagePtr &stage,
                          const SdfPathVector &samples,
                          const std::vector<RigExecShapeDeltas> &deltas,
                          bool wholeShape)
{
    _RequireEach(samples, deltas.size());
    return _EditAll(
        stage, samples, [&](size_t k, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(owner, _Replacing(_Sorted(deltas[k], owner.pointCount),
                                           wholeShape));
        });
}

size_t
RigExecEraseShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                        const std::vector<int> &points,
                        const std::vector<float> &amounts)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    _CheckAmounts(points, amounts);
    return _Edit(owner, _Erasing(points, amounts, owner.pointCount));
}

std::vector<RigExecShapeEdit>
RigExecEraseShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        const std::vector<int> &points,
                        const std::vector<float> &amounts)
{
    _CheckAmounts(points, amounts);
    return _EditAll(
        stage, samples, [&](size_t, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(owner, _Erasing(points, amounts, owner.pointCount));
        });
}

size_t
RigExecScaleShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                        float factor, const std::vector<int> &points)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    if (!std::isfinite(factor)) {
        throw std::invalid_argument("the scale is not finite");
    }
    return _Edit(owner, _Scaling(factor, points, owner.pointCount));
}

std::vector<RigExecShapeEdit>
RigExecScaleShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        float factor, const std::vector<int> &points)
{
    if (!std::isfinite(factor)) {
        throw std::invalid_argument("the scale is not finite");
    }
    return _EditAll(
        stage, samples, [&](size_t, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(owner, _Scaling(factor, points, owner.pointCount));
        });
}

size_t
RigExecMirrorShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                         const std::vector<int> &pointMap, int axis,
                         RigExecShapeMirror mode,
                         const std::vector<int> &sources, const SdfPath &to,
                         std::vector<int> *unmatched)
{
    const _Owner from = _OwnerOfSample(stage, sample);
    const _Owner owner = to.IsEmpty() ? from : _OwnerOfSample(stage, to);
    const _Change change =
        _PlanMirror(from, owner, pointMap, axis, mode, sources, unmatched);
    _Author(owner.stage, change);
    return change.next.indices.size();
}

std::vector<RigExecShapeEdit>
RigExecMirrorShapeDeltas(const UsdStagePtr &stage,
                         const std::vector<RigExecShapeMirrorPair> &pairs,
                         const std::vector<int> &pointMap, int axis,
                         RigExecShapeMirror mode,
                         const std::vector<int> &sources)
{
    SdfPathVector samples;
    for (const RigExecShapeMirrorPair &pair : pairs) {
        samples.push_back(pair.sample);
    }
    return _EditAll(stage, samples,
                    [&](size_t k, const _Owner &from, RigExecShapeEdit *edit) {
                        return _PlanMirror(
                            from,
                            pairs[k].to.IsEmpty()
                                ? from
                                : _OwnerOfSample(stage, pairs[k].to),
                            pointMap, axis, mode, sources, &edit->unmatched);
                    });
}

size_t
RigExecCopyShapeDeltas(const UsdStagePtr &stage, const SdfPath &from,
                       const SdfPath &to, bool add,
                       const std::vector<int> &points)
{
    const _Owner source = _OwnerOfSample(stage, from);
    const _Owner owner = _OwnerOfSample(stage, to);
    if (source.pointCount != owner.pointCount) {
        _Refuse(to, TfStringPrintf("its mesh has %zu points, the other %zu",
                                   owner.pointCount, source.pointCount));
    }
    const std::vector<char> mask = _Mask(points, owner.pointCount);
    const RigExecShapeDeltas all = _Read(source);
    RigExecShapeDeltas edit;
    for (size_t k = 0; k < all.indices.size(); ++k) {
        if (mask[size_t(all.indices[k])]) {
            edit.indices.push_back(all.indices[k]);
            edit.offsets.push_back(all.offsets[k]);
        }
    }
    return _Edit(owner, [&](RigExecShapeDeltas next) {
        if (!add) {
            for (size_t k = 0; k < next.indices.size(); ++k) {
                if (mask[size_t(next.indices[k])]) {
                    next.offsets[k] = GfVec3f(0.0f);
                }
            }
        }
        return _Merge(next, edit,
                      [](const GfVec3f &a, const GfVec3f &b) { return a + b; });
    });
}

size_t
RigExecPruneShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                        float tolerance)
{
    const _Owner owner = _OwnerOfSample(stage, sample);
    if (!std::isfinite(tolerance) || tolerance < 0.0f) {
        throw std::invalid_argument("the prune tolerance must be 0 or more");
    }
    return _Edit(
        owner, [](const RigExecShapeDeltas &old) { return old; }, tolerance);
}

std::vector<RigExecShapeEdit>
RigExecPruneShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        float tolerance)
{
    if (!std::isfinite(tolerance) || tolerance < 0.0f) {
        throw std::invalid_argument("the prune tolerance must be 0 or more");
    }
    return _EditAll(
        stage, samples, [&](size_t, const _Owner &owner, RigExecShapeEdit *) {
            return _Plan(
                owner, [](const RigExecShapeDeltas &old) { return old; },
                tolerance);
        });
}

size_t
RigExecMakeShapeSparse(const UsdStagePtr &stagePtr, const SdfPath &sample,
                       float tolerance)
{
    RigExecOneEdit once(stagePtr);
    const _Owner owner = _OwnerOfSample(once.GetStage(), sample);
    if (!std::isfinite(tolerance) || tolerance < 0.0f) {
        throw std::invalid_argument("the prune tolerance must be 0 or more");
    }
    if (_SourceOf(owner.sample).shape) {
        _Refuse(sample, "already has a UsdSkelBlendShape");
    }
    RigExecShapeDeltas deltas = _Read(owner);
    _DropZeros(&deltas, tolerance);
    RigExecStageEdit undo(owner.stage, {sample});
    const SdfPath path =
        sample.AppendChild(TfToken(_UniqueName(owner.stage, sample, "Shape")));
    _WriteSparse(
        RigExecSchemaPrim::Define(owner.stage, path, _tShapeType).GetPrim(),
        deltas, owner.pointCount);
    // An explicit empty list also covers a weaker layer's target points.
    _SetTargets(owner.stage, owner.sample, _tTargetPoints, {});
    _SetTargets(owner.stage, owner.sample, _tBlendShape, {path});
    undo.Keep();
    once.Commit();
    return deltas.indices.size();
}

void
RigExecDriveShape(const UsdStagePtr &stagePtr, const SdfPath &shape,
                  const SdfPath &source)
{
    RigExecOneEdit once(stagePtr);
    const _Owner owner = _OwnerOfShape(once.GetStage(), shape);
    const UsdStageRefPtr &stage = owner.stage;
    const SdfPath weight = shape.AppendProperty(_tWeight);
    const auto movers = _PropertyMovers(owner.rig);
    if (!source.IsEmpty()) {
        const UsdAttribute attribute = stage->GetAttributeAtPath(source);
        if (!attribute || attribute.GetTypeName() != SdfValueTypeNames->Float) {
            _Refuse(source, "is not a float property");
        }
        if (_DependsOn(stage, movers, source, weight)) {
            _Refuse(source, "already takes its value from the shape's weight");
        }
    }
    RigExecStageEdit undo(stage, {owner.rig.GetPath()});
    _RemoveCombination(stage, owner.rig, shape, _CombinationOf(movers, shape));
    const UsdAttribute attribute = owner.shape.GetAttribute(_tWeight);
    if (!source.IsEmpty()) {
        RigExecBlendInputHandle(stage, shape).ConnectWeight(source);
    } else if (attribute && !_Connections(attribute).empty()) {
        attribute.ClearConnections();
        if (!_Connections(attribute).empty()) {
            // A weaker layer's connection still composes: block it.
            attribute.SetConnections({});
        }
    }
    if (_Connections(attribute) !=
        (source.IsEmpty() ? SdfPathVector() : SdfPathVector{source})) {
        _Hidden(weight);
    }
    undo.Keep();
    once.Commit();
}

void
RigExecCombineShapes(const UsdStagePtr &stagePtr, const SdfPath &shape,
                     const SdfPathVector &shapes, RigExecShapeCombine mode)
{
    RigExecOneEdit once(stagePtr);
    const _Owner owner = _OwnerOfShape(once.GetStage(), shape);
    const UsdStageRefPtr &stage = owner.stage;
    const SdfPath weight = shape.AppendProperty(_tWeight);
    if (shapes.size() < 2) {
        _Refuse(shape, "a combination needs two or more shapes");
    }
    const auto movers = _PropertyMovers(owner.rig);
    for (const SdfPath &other : shapes) {
        const UsdPrim prim = _Typed(stage, other, _tInput);
        if (std::count(shapes.begin(), shapes.end(), other) > 1) {
            _Refuse(other, "is named twice");
        }
        if (_RigOf(prim) != owner.rig) {
            _Refuse(other, "is in another rig");
        }
        if (_DependsOn(stage, movers, other.AppendProperty(_tWeight), weight)) {
            _Refuse(other,
                    "already takes its weight from " + shape.GetString());
        }
    }
    RigExecStageEdit undo(stage, {owner.rig.GetPath()});
    _RemoveCombination(stage, owner.rig, shape, _CombinationOf(movers, shape));
    const UsdAttribute attribute = owner.shape.GetAttribute(_tWeight);
    if (attribute && !_Connections(attribute).empty()) {
        _Refuse(weight, "is connected; clear what drives it first");
    }
    if (attribute && (attribute.ValueMightBeTimeVarying() ||
                      attribute.GetNumTimeSamples() > 0)) {
        _Refuse(weight, "is animated; clear its keys first");
    }
    RigExecBlendInputHandle(stage, shape).SetWeight(1.0f);
    _RequireValue(owner.shape, _tWeight, 1.0f);

    RigExecRigBuilder builder =
        RigExecRigBuilder::Create(stage, owner.rig.GetPath());
    RigExecMoverChain chain = builder.NewMoverChain(
        _UniqueName(stage, owner.rig.GetPath().AppendChild(TfToken("Movers")),
                    shape.GetName() + "Weight"),
        weight);
    const bool product = mode == RigExecShapeCombine::Product;
    for (const SdfPath &other : shapes) {
        if (product) {
            // Runs after the multiply added below it: a weight can overshoot
            // below 0, and two such would make a positive product.
            chain
                .AddFloatMathMover(_UniqueName(stage, chain.GetScopePath(),
                                               other.GetName() + "Floor"),
                                   _tClamp, 0.0f)
                .SetBounds(0.0f, std::numeric_limits<float>::max());
        }
        RigExecFloatMathMoverHandle mover = chain.AddFloatMathMover(
            _UniqueName(stage, chain.GetScopePath(), other.GetName()),
            product ? _tMultiply : _tClamp, 1.0f);
        if (!product) {
            mover.SetBounds(0.0f, 1.0f);
        }
        const TfToken &operand = product ? _tValue : _tMax;
        // Without it the read stops at the authored value of a weight that a
        // pose or another combination drives, which is 0.
        mover.SetReadPhase(operand, "final");
        if (!mover.GetPrim().GetAttribute(operand).SetConnections(
                {other.AppendProperty(_tWeight)})) {
            throw std::runtime_error("could not connect " +
                                     mover.GetPath().GetString());
        }
    }
    undo.Keep();
    once.Commit();
}

} // namespace rigExec
