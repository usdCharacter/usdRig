// Input reads, interactive overrides, and value-cache invalidation.

#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/evaluationObserver.h"
#include "rigExec/internal/bakedHeldEdits.h"
#include "rigExec/internal/rigEvaluatorInternal.h"
#include "rigExec/internal/rigEvaluatorPropertyBindings.h"
#include "rigExec/api/moverRegistry.h"

#include "pxr/base/tf/staticTokens.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primDefinition.h"
#include "pxr/usd/usd/primTypeInfo.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <set>

namespace rigExec {

TF_DEFINE_PRIVATE_TOKENS(
    _tokens,
    ((restSpace, SchemaAttrText::restSpace))
    ((restTx, SchemaAttrText::restTx))
    ((restTy, SchemaAttrText::restTy))
    ((restTz, SchemaAttrText::restTz))
    ((restRx, SchemaAttrText::restRx))
    ((restRy, SchemaAttrText::restRy))
    ((restRz, SchemaAttrText::restRz))
);

using namespace evaluatorDetail;

namespace {

const TfToken _restPointsAttr(SchemaAttrText::rigExecRestPoints);
const TfToken _poseSeedReadPhase("rigExecReadPhase");
const TfToken _poseSeedInputElement("rigExecInputElement");

// What one notice reaches, in the terms the value caches ask it.
// A notice names a composed change at every stage path that depends on the
// edited spec -- through references, inherits and every other arc -- so a
// cache keyed by the stage path it read is reached exactly where one of those
// paths covers its key: the property itself for a changed-info or a property
// resync, and everything at or under a prim for a prim resync or a prim's own
// changed-info (a clip or a layer offset can move every value beneath it).
// Three kinds of notice reach everything instead:
//   * one at the absolute root, which is how a sublayer, a mute or layer
//     metadata arrives;
//   * a resolved-asset resync, which re-reads asset contents under paths
//     that need not name what moved;
//   * anything inside a prototype, because what the caches read through an
//     instance proxy is keyed by the proxy's path and the notice names the
//     prototype's.
struct _NoticeReach {
    bool everything = false;
    std::vector<SdfPath> paths;

    explicit _NoticeReach(const UsdNotice::ObjectsChanged &notice)
    {
        everything = !notice.GetResolvedAssetPathsResyncedPaths().empty();
        const auto note = [this](const SdfPath &path) {
            if (path.IsAbsoluteRootPath() ||
                UsdPrim::IsPathInPrototype(path.GetPrimPath())) {
                everything = true;
            }
            paths.push_back(path);
        };
        for (const SdfPath &path : notice.GetResyncedPaths()) {
            note(path);
        }
        for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
            note(path);
        }
    }

    // Whether the notice moved \p path: named it, or named a prim above it.
    bool Reaches(const SdfPath &path) const
    {
        if (everything) {
            return true;
        }
        for (const SdfPath &p : paths) {
            if (path.HasPrefix(p)) {
                return true;
            }
        }
        return false;
    }

    // Whether the notice moved anything of the prim \p prim: the prim, any
    // property or prim under it, or a prim above it.
    bool ReachesPrim(const SdfPath &prim) const
    {
        if (everything) {
            return true;
        }
        for (const SdfPath &p : paths) {
            if (p.HasPrefix(prim) || prim.HasPrefix(p)) {
                return true;
            }
        }
        return false;
    }
};

} // namespace

namespace evaluatorDetail {

// Composed connections for an attribute, skipping the composition entirely
// when the attribute carries no authored connection opinion.
// UsdAttribute::GetConnections builds a Pcp property index and then a target
// index for the attribute on every call, and PcpBuildTargetIndex derives its
// targets from authored ConnectionPaths opinions alone -- so on an attribute
// that has no such opinion anywhere in its composition the whole index build
// can only ever come back empty. Compile and evaluate ask nearly every
// attribute on the rig for its connections while only a small minority are
// connected at all, so the cheap authored-metadata test comes first.
SdfPathVector
_AuthoredConnections(const UsdAttribute &attribute)
{
    SdfPathVector sources;
    if (attribute && attribute.HasAuthoredConnections()) {
        attribute.GetConnections(&sources);
    }
    return sources;
}

// usdview presents a prim's composed children from top to bottom. Movers use
// that namespace as a stack, so the bottom branch executes first, each mover
// parent executes after all of its descendants, and the top branch executes
// last. This is therefore post-order within a branch and REVERSE composed
// child order between sibling branches.
// Keep this as the one traversal primitive for both the structural digest and
// compilation. If those walks ever disagree, an order edit can retain the old
// compiled rig signature while executing a different chain.
std::vector<UsdPrim>
_GetPoseStackOrder(const UsdPrim &root)
{
    std::vector<UsdPrim> ordered;
    if (root) {
        // Reversing an ordinary composed pre-order yields exactly the stack
        // walk: reversed sibling branches, recursively, with each parent
        // after its descendants. Using UsdPrimRange here also preserves its
        // standard traversal predicate and instance behavior.
        for (const UsdPrim &prim : UsdPrimRange(root)) {
            RigExecPollStageReading();
            ordered.push_back(prim);
        }
        std::reverse(ordered.begin(), ordered.end());
    }
    return ordered;
}

/// The same walk over the whole RIG ROOT, which is what numbers the mover
/// stack. A mover is any prim beneath the rig that carries rigExec:moves --
/// what it IS, not where it sits: `Movers` is the conventional scope for
/// them, exactly as `Solvers` is for solvers (no membership
/// lists), and a mover under `Ops`, under a control, or straight under the
/// rig root is discovered the same way. The identical walk numbers the
/// UNIFIED POSE STACK -- joint-writing aggregate solvers and pose-domain
/// frame constraints in one order -- and the mover order is a
/// restriction of it, so a scope's position among its siblings orders the
/// movers inside it against every other scope's.
std::vector<UsdPrim>
_GetMoverExecutionOrder(const UsdPrim &rig)
{
    return _GetPoseStackOrder(rig);
}

namespace {

// Type names the predicates below compare against, interned once at load:
// they are asked per weight object per frame, and token comparison is a
// pointer comparison while literal comparison is not.
const TfToken _kSphereWeightType(SchemaTypeName::RigExecSphereWeight);
const TfToken _kPlaneWeightType(SchemaTypeName::RigExecPlaneWeight);
const TfToken _kCurveWeightType(SchemaTypeName::RigExecCurveWeight);
const TfToken _kJointType(SchemaTypeName::RigExecJoint);
const TfToken _kControlType(SchemaTypeName::RigExecControl);
const TfToken _kStaticWeightType(SchemaTypeName::RigExecStaticWeight);
const TfToken _kDynamicWeightType(SchemaTypeName::RigExecDynamicWeight);
const TfToken _kCombineWeightType(SchemaTypeName::RigExecCombineWeight);

} // namespace

/// True for the schema types that GENERATE a weight field from a placed
/// volume, as opposed to storing or modulating one.
bool
_IsVolumeWeightType(const TfToken &typeName)
{
    return typeName == _kSphereWeightType || typeName == _kPlaneWeightType ||
           typeName == _kCurveWeightType;
}

// Types whose frames participate in namespace-based pose dependencies.
bool
_IsFrameProviderType(const TfToken &type)
{
    return type == _kJointType || type == _kControlType ||
           _IsVolumeWeightType(type);
}

bool
_IsFrameProvider(const UsdPrim &prim)
{
    return prim && _IsFrameProviderType(prim.GetTypeName());
}

bool
_IsPoseInputSeed(const UsdAttribute &attribute)
{
    const UsdPrim prim = attribute.GetPrim();
    if (!_IsFrameProvider(prim) || !attribute.IsCustom() ||
        attribute.HasAuthoredConnections() ||
        attribute.HasAuthoredMetadata(_poseSeedReadPhase) ||
        attribute.HasAuthoredMetadata(_poseSeedInputElement) ||
        TfStringStartsWith(attribute.GetName().GetString(),
                           SchemaNamePrefix::attribute)) {
        return true;
    }
    // Reserved engine properties include deprecated inputs compile rejects.
    const UsdPrimDefinition &definition = prim.GetPrimDefinition();
    // Missing schema registration cannot establish that a custom property
    // is unrelated. Applied schemas may declare custom inputs too.
    return prim.GetPrimTypeInfo().GetSchemaTypeName() != prim.GetTypeName() ||
           bool(definition.GetAttributeDefinition(attribute.GetName()));
}

std::set<size_t>
_PointCardinalities(const UsdAttribute &points)
{
    std::set<size_t> cardinalities;
    if (!points) {
        return cardinalities;
    }
    VtVec3fArray value;
    bool resolved = false;
    if (points.GetResolveInfo(UsdTimeCode::Default()).GetSource() ==
            UsdResolveInfoSourceDefault &&
        points.Get(&value, UsdTimeCode::Default())) {
        cardinalities.insert(value.size());
        resolved = true;
    }
    std::vector<double> times;
    points.GetTimeSamples(&times);
    for (double sampleTime : times) {
        if (points.Get(&value, UsdTimeCode(sampleTime))) {
            cardinalities.insert(value.size());
            resolved = true;
        }
    }
    if (!resolved && points.Get(&value, UsdTimeCode::Default())) {
        cardinalities.insert(value.size());
    }
    return cardinalities;
}

int
_SampleState(const UsdAttribute &attribute)
{
    return (attribute.HasAuthoredValue() ? 1 : 0) |
           (attribute.GetResolveInfo(UsdTimeCode::Default()).ValueIsBlocked()
                ? 2
                : 0) |
           (int(attribute.GetVariability()) << 2);
}

/// True for every schema that publishes computeWeightPacket.
///
/// The volumetric types are NOT RigExecWeightObject subclasses -- a typed
/// schema gets exactly one base and they spend it on RigExecXformable, to
/// be placeable (see the RigExecVolumeWeight schema doc) -- so weight-object
/// identity is a type-name question here rather than an IsA one. That is
/// what the rest of this file already does for RigExecDynamicWeight.
bool
_IsWeightObjectType(const TfToken &typeName)
{
    return typeName == _kStaticWeightType || typeName == _kDynamicWeightType ||
           typeName == _kCombineWeightType || _IsVolumeWeightType(typeName);
}

std::vector<TfToken>
_MakeRestInputNames()
{
    return {_tokens->restSpace, _tokens->restTx, _tokens->restTy,
            _tokens->restTz,    _tokens->restRx, _tokens->restRy,
            _tokens->restRz};
}

bool
_IsRestInputName(const std::vector<TfToken> &names, const TfToken &name)
{
    return std::find(names.begin(), names.end(), name) != names.end();
}

// Whether any rest channel of \p provider can move within a compiled rig.
// Three ways it can, and the compiled rig constant rest path is refused for all
// three: an authored connection (which can reach anything, including an
// animated avar, so it counts without being followed); time samples anywhere
// in the composition -- BOTH tests, because ValueMightBeTimeVarying() is
// false for exactly one sample of a non-composable type while Default and a
// numeric read still disagree about it; and a property chain writing the
// attribute, which recomputes it every generation (the same guard the skin
// layout already applies to its own three attributes).
bool
_ProviderRestMightVary(const UsdStageRefPtr &stage,
                       const std::vector<TfToken> &restInputNames,
                       const SdfPath &provider,
                       const std::set<SdfPath> &chainTargets)
{
    RigExecPollStageReading();
    const UsdPrim prim = stage ? stage->GetPrimAtPath(provider) : UsdPrim();
    if (!prim) {
        return true;
    }
    for (const TfToken &name : restInputNames) {
        if (chainTargets.count(provider.AppendProperty(name))) {
            return true;
        }
        const UsdAttribute attribute = prim.GetAttribute(name);
        if (!attribute) {
            continue;
        }
        if (attribute.HasAuthoredConnections() ||
            attribute.ValueMightBeTimeVarying() ||
            attribute.GetNumTimeSamples() > 0) {
            return true;
        }
    }
    return false;
}

// Appends the interactive overrides to \p overrides, replacing any entry
// already standing on the same key, and mirrors the attribute ones into
// _resolvedInputs.
// Replacing rather than appending is not a tidiness preference: exec is given
// a vector of key/value pairs and which of two entries on one key wins is not
// a promise anything here should rely on. Removing the loser makes the answer
// a property of this function.
void
_ApplyInteractiveOverrides(const std::vector<RigExecValueOverride> &interactive,
                           std::vector<RigExecValueOverride> *overrides,
                           RigExecResolvedInputs *resolved)
{
    for (const RigExecValueOverride &o : interactive) {
        if (overrides) {
            overrides->erase(
                std::remove_if(overrides->begin(), overrides->end(),
                               [&o](const RigExecValueOverride &existing) {
                                   return existing.prim == o.prim &&
                                          existing.attribute == o.attribute &&
                                          existing.computation == o.computation;
                               }),
                overrides->end());
            overrides->push_back(o);
        }
        // Only an ATTRIBUTE override has a property path to resolve; a
        // computation override names no property and the static readers never
        // look for one.
        if (resolved && !o.attribute.IsEmpty()) {
            resolved->SetProperty(o.prim.AppendProperty(o.attribute), o.value);
        }
    }
}

} // namespace evaluatorDetail

void
RigExecRigEvaluator::_ClearValueCachesWholesale(bool avarValuesOnly)
{
    // The static cache holds authored values, so it is dropped even for an
    // avar-only notice: it holds the edited avar's OLD authored value, and
    // it is the one cache below that can.
    _staticInputs.Clear();
    // Property chains can read numeric avars through scalar connections.
    // Their cached result must be dropped even for an avar-only notice.
    _propertyChainBindings.reset();
    // Blend samples and base geometry cannot hold avar values,
    // and no avar is an array.
    if (avarValuesOnly) {
        return;
    }
    _upstreamCounts.clear();
}

void
RigExecRigEvaluator::_ClearValueCaches(const UsdNotice::ObjectsChanged &notice,
                                       bool avarValuesOnly)
{
    if (_wholesaleValueClears) {
        _ClearValueCachesWholesale(avarValuesOnly);
        return;
    }
    const _NoticeReach reach(notice);
    if (reach.everything) {
        _ClearValueCachesWholesale(avarValuesOnly);
        return;
    }
    // The static inputs, keyed by the attribute read: a property the notice
    // names is erased by key, and a prim it names takes everything beneath
    // it in one pass. Both re-stamp the cache's owner as Clear() does.
    {
        std::vector<SdfPath> prefixes;
        for (const SdfPath &path : reach.paths) {
            if (path.IsPropertyPath()) {
                _staticInputs.Erase(path);
            } else {
                prefixes.push_back(path);
            }
        }
        _staticInputs.ErasePrefixes(prefixes);
    }
    // A property chain answers from what it bound and from the value it
    // cached last run, so it is marked stale -- and rebound, and re-run, by
    // the next frame -- when the notice reaches anything that answer came
    // from, in ANY field: an input or an attribute along an input's
    // connection walk (a default edit on an unconnected input moves the
    // constant it captured), a connection source the walk could not find,
    // the target, and the mover prim with everything on it, the
    // weight-object relationship included. Never scoped to the connection
    // fields alone: that is how a default edit on inputs:value would replay
    // a stale value.
    if (_propertyChainBindings) {
        for (RigExecPropertyChainBindings::Chain &chain :
             _propertyChainBindings->chains) {
            if (chain.stale) {
                continue;
            }
            bool hit = reach.Reaches(chain.targetPath);
            for (size_t k = 0; !hit && k < chain.watch.size(); ++k) {
                hit = reach.Reaches(chain.watch[k]);
            }
            for (size_t k = 0; !hit && k < chain.missingSources.size(); ++k) {
                hit = reach.Reaches(chain.missingSources[k]);
            }
            for (size_t k = 0; !hit && k < chain.moverPaths.size(); ++k) {
                hit = reach.ReachesPrim(chain.moverPaths[k]);
            }
            if (hit) {
                chain.stale = true;
                _propertyChainBindings->anyStale = true;
            }
        }
    }
    // Avar-only edits may invalidate a property chain above, but cannot
    // change skin layouts, blend offsets or base geometry below.
    if (avarValuesOnly) {
        return;
    }
    // Upstream admission's stage counts (condition 4), by the same reach.
    for (auto it = _upstreamCounts.begin(); it != _upstreamCounts.end();) {
        it = reach.Reaches(it->first) ? _upstreamCounts.erase(it)
                                      : std::next(it);
    }
}

std::vector<RigExecValueOverride>
RigExecRigEvaluator::GetHoldOverrides(const SdfPath &property,
                                      const VtValue &value)
{
    _AssertOwnerThread();
    std::vector<RigExecValueOverride> overrides(1);
    overrides[0].prim = property.GetPrimPath();
    overrides[0].attribute = property.GetNameToken();
    overrides[0].value = value;
    const auto turnOff = [&overrides](const UsdPrim &mover) {
        if (!mover || !mover.GetAttribute(_enabledAttr))
            return;
        RigExecValueOverride off;
        off.prim = mover.GetPath();
        off.attribute = _enabledAttr;
        off.value = VtValue(false);
        overrides.push_back(std::move(off));
    };
    if (_rigState.Compiled() &&
        (!_rigState.StructureDirty() || TakeUpEdits())) {
        const auto chain = _propertyChains.find(property);
        if (chain != _propertyChains.end())
            for (const _PropertyRevision &revision : chain->second)
                turnOff(_stage->GetPrimAtPath(revision.moverPath));
        return overrides;
    }
    const UsdPrim rig = _stage->GetPrimAtPath(_rigPath);
    if (!rig)
        return overrides;
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        SdfPathVector moved;
        if (const UsdRelationship rel = prim.GetRelationship(_movesRel))
            rel.GetTargets(&moved);
        if (std::find(moved.begin(), moved.end(), property) != moved.end())
            turnOff(prim);
    }
    return overrides;
}

void
RigExecRigEvaluator::SetInteractiveOverrides(
    std::vector<RigExecValueOverride> overrides)
{
    _AssertOwnerThread();
    _Notify([&](RigExecEvaluationObserver &observer) {
        observer.InteractiveOverridesChanging(*this, &overrides);
    });
    _generationStands = false;
    _interactiveOverrides = std::move(overrides);
    _RebuildValueInputs();
    // The static-input cache is NOT dropped here. A manipulator calls this on
    // EVERY MOUSE SAMPLE, not once per drag, so dropping it would start every
    // drag frame with a cold cache and re-read every static input (blend-sample
    // activations and other authored constants) from the stage.
    // It is not a correctness requirement, and the three ways it could
    // matter are each closed by construction:
    //   * an overridden attribute is written into the resolved inputs before
    //     anything reads, and GetAttribute consults the resolved map FIRST,
    //     so an override never reaches the cache -- and is never put in it;
    //   * an override on a connection SOURCE cannot leave a stale reader,
    //     because the cache refuses any attribute with an authored
    //     connection and that reader goes the long way every time;
    //   * lifting an override is safe, because the cache only ever holds the
    //     authored value it read from the stage.
    // Authored edits still clear it: every notice does.
    // _propertyChainBindings not dropped: overrides are applied before any
    // chain reads. Invalidated by a stage edit (_OnObjectsChanged) and by
    // recompile.
    // Nothing to invalidate: the program is asked to PLACE these at the top
    // of every generation (Evaluate), and it runs only for a set it can place
    // exactly. An override it cannot place -- one standing on a value folded
    // into bake state, or a computation only exec can answer -- makes that
    // generation dynamic instead, which is the same answer more slowly.
}

void
RigExecRigEvaluator::ClearInteractiveOverrides()
{
    _AssertOwnerThread();
    _Notify([&](RigExecEvaluationObserver &observer) {
        observer.InteractiveOverridesChanging(*this, nullptr);
    });
    _generationStands = false;
    _interactiveOverrides.clear();
    _RebuildValueInputs();
    // Both halves of a drag treat the caches the same way. The static-input
    // cache is kept on the way out for the same reasons it is kept on the
    // way in (see SetInteractiveOverrides): it never holds an override, so
    // there is nothing of the drag's in it to forget.
}

void
RigExecRigEvaluator::SetHeldEdits(std::vector<RigExecHeldEdit> edits)
{
    _AssertOwnerThread();
    _Notify([&](RigExecEvaluationObserver &observer) {
        observer.HeldEditsChanging(*this, edits);
    });
    if (edits == _heldEdits)
        return;
    _generationStands = false;
    _heldEdits = std::move(edits);
    // Now, for whoever snapshots the program next; one an edit has yet to
    // reach takes them when it is settled.
    if (!_rigState.StructureDirty())
        _PlaceHeldEdits();
}

std::vector<std::string>
RigExecRigEvaluator::GetHeldEditRefusals() const
{
    // One that stands clean was handed the list when it was set.
    const auto &held = _bakedProgram ? _bakedProgram->_impl->held : nullptr;
    if (!held || _programState.Stale() || _rigState.StructureDirty())
        return {};
    return held->refused;
}

void
RigExecRigEvaluator::_PlaceHeldEdits(bool built)
{
    if (!_bakedProgram || _programState.Stale())
        return;
    std::vector<SdfPath> changed;
    const bool placed = RigExecBakedPlaceHeldEdits(
        _bakedProgram->_impl.get(), _heldEdits, _StageNotices(), &changed);
    if (!placed) {
        _programState.Transition(_ProgramState::Edge::NoticeStaled);
        _bakedProgram->BumpProgramStamp();
    }
    if (built || changed.empty())
        return;
    ++_stageEditSerial;
    ++_heldEditChanges;
    _NoteValueEdit(std::move(changed));
}

void
RigExecRigEvaluator::_ApplyInteractiveOverridesToResolved(
    RigExecResolvedInputs *resolved) const
{
    _ApplyInteractiveOverrides(_interactiveOverrides, /* overrides = */
                               nullptr, resolved);
}

void
RigExecRigEvaluator::_ApplyValueInputsToResolved(
    RigExecResolvedInputs *resolved) const
{
    _ApplyInteractiveOverrides(_valueInputs, /* overrides = */ nullptr,
                               resolved);
}

void
RigExecRigEvaluator::_RebuildValueInputs()
{
    // With no upstream value the list IS the interactive one, entry for
    // entry, so every reader sees exactly what it saw before.
    if (_upstreamAdmitted.empty()) {
        _valueInputs = _interactiveOverrides;
        return;
    }
    _valueInputs = _upstreamAdmitted;
    _ApplyInteractiveOverrides(_interactiveOverrides, &_valueInputs,
                               /* resolved = */ nullptr);
}

void
RigExecRigEvaluator::SetUpstreamInputs(std::vector<RigExecValueOverride> inputs)
{
    _AssertOwnerThread();
    _Notify([&](RigExecEvaluationObserver &observer) {
        observer.UpstreamInputsChanging(*this, inputs);
    });
    _generationStands = false;
    _upstreamRequested = std::move(inputs);
    _AdmitUpstreamInputs();
}

std::vector<SdfPath>
RigExecRigEvaluator::GetUpstreamInputPaths() const
{
    std::vector<SdfPath> paths;
    paths.reserve(_upstreamAdmitted.size());
    for (const RigExecValueOverride &o : _upstreamAdmitted) {
        paths.push_back(o.prim.AppendProperty(o.attribute));
    }
    return paths;
}

void
RigExecRigEvaluator::_AdmitUpstreamInputs()
{
    _AdmitUpstreamInputs(_upstreamAdmissionTime);
}

void
RigExecRigEvaluator::_AdmitUpstreamInputs(UsdTimeCode time)
{
    _upstreamAdmissionTime = time;
    std::vector<RigExecValueOverride> admitted;
    std::vector<std::string> dropLines;
    if (_upstreamRequested.empty()) {
        _SetUpstreamAdmitted(std::move(admitted), std::move(dropLines));
        return;
    }
    // RigExecUpstreamDropReason condition 3 against the standing program. With
    // none (a compiled rig that cannot bake, or a mode that runs no program)
    // conditions 1 and 2 decide: the walk reads every attribute through the
    // same overlay, and such a compiled rig has no file to agree with.
    const std::map<SdfPath, TfType> *listed =
        _bakedProgram ? &_bakedProgram->GetUpstreamAdmissible() : nullptr;
    // The array part, from the compiled rig in every mode (program or
    // none), and only while array admission is on and an array is given.
    std::map<SdfPath, TfType> arrays;
    if (RigExecUpstreamArrayAdmission() &&
        std::any_of(_upstreamRequested.begin(), _upstreamRequested.end(),
                    [](const RigExecValueOverride &o) {
                        return o.value.IsArrayValued();
                    })) {
        for (const RigExecUpstreamArrayRow &row :
             RigExecBakedUpstreamAdmissibleArrays(*this)) {
            arrays.emplace_hint(arrays.end(), row.path, row.type);
        }
    }
    // One entry per attribute, the last given winning, sorted by path.
    std::map<SdfPath, const RigExecValueOverride *> byPath;
    for (const RigExecValueOverride &o : _upstreamRequested) {
        const SdfPath path = o.attribute.IsEmpty() || o.prim.IsEmpty()
                                 ? SdfPath()
                                 : o.prim.AppendProperty(o.attribute);
        const auto drop = [&](const std::string &reason) {
            dropLines.push_back(
                "upstream input " +
                (path.IsEmpty() ? o.prim.GetString() : path.GetString()) +
                ": " + reason + "; ignored");
        };
        if (path.IsEmpty() || !o.computation.IsEmpty()) {
            drop("names no attribute");
            continue;
        }
        const std::string reason = RigExecUpstreamDropReason(
            _stage, listed, path, o.value, time, &_upstreamCounts, &arrays);
        if (!reason.empty()) {
            drop(reason);
            continue;
        }
        byPath[path] = &o;
    }
    admitted.reserve(byPath.size());
    for (const auto &[path, o] : byPath) {
        admitted.push_back(*o);
    }
    _SetUpstreamAdmitted(std::move(admitted), std::move(dropLines));
}

void
RigExecRigEvaluator::_SetUpstreamAdmitted(
    std::vector<RigExecValueOverride> admitted,
    std::vector<std::string> dropLines)
{
    _upstreamDropLines = std::move(dropLines);
    if (admitted == _upstreamAdmitted) {
        return;
    }
    _upstreamAdmitted = std::move(admitted);
    _RebuildValueInputs();
    // The chain bases answer from the upstream values alone; a base placed,
    // moved or lifted is re-read by the next generation.
    _upstreamValues.clear();
    for (const RigExecValueOverride &o : _upstreamAdmitted) {
        _upstreamValues[o.prim.AppendProperty(o.attribute)] = o.value;
    }
}

} // namespace rigExec
