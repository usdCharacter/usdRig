// USD notice classification and compiled rig invalidation.

#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/rigEvaluatorInternal.h"
#include "rigExec/internal/compileMemo.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/movers/frameMeasure.h"
#include "rigExec/internal/projectorCaptureNotice.h"
#include "rigExec/internal/rigEvaluatorPropertyBindings.h"
#include "rigExec/internal/rigEvaluatorDependencies.h"
#include "rigExec/internal/rigEvaluatorConstraints.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <optional>
#include <set>

namespace rigExec {

TF_DEFINE_PRIVATE_TOKENS(_tokens,
    ((defaultToken, "default"))
    (timeSamples)
    (spline)
    (typeName)
    (custom)
    (variability)
    (targetPaths)
    (connectionPaths)
    (RigExecJoint)
    (RigExecControl)
    (RigExecPoseInterpolator)
    ((rigExecJointElements, SchemaAttrText::rigExecJointElements))
    ((rigExecInputWeights, SchemaAttrText::rigExecInputWeights))
    ((rigExecBaseWeight, SchemaAttrText::rigExecBaseWeight))
    ((rigExecValues, SchemaAttrText::rigExecValues))
    ((rigExecIndices, SchemaAttrText::rigExecIndices))
    ((rigExecDefaultWeight, SchemaAttrText::rigExecDefaultWeight))
    ((rigExecRepresentation, SchemaAttrText::rigExecRepresentation))
    ((rigExecRangePolicy, SchemaAttrText::rigExecRangePolicy))
    ((avarsTx, SchemaAttrText::avarsTx))
    ((avarsTy, SchemaAttrText::avarsTy))
    ((avarsTz, SchemaAttrText::avarsTz))
    ((avarsSx, SchemaAttrText::avarsSx))
    ((avarsSy, SchemaAttrText::avarsSy))
    ((avarsSz, SchemaAttrText::avarsSz))
    ((avarsRx, SchemaAttrText::avarsRx))
    ((avarsRy, SchemaAttrText::avarsRy))
    ((avarsRz, SchemaAttrText::avarsRz))
    ((avarsRspin, SchemaAttrText::avarsRspin))
    ((avarsUnitScaleFactor, SchemaAttrText::avarsUnitScaleFactor)));

using namespace evaluatorDetail;

namespace {

// RIGEXEC_VERIFY_DIGEST_GATE=1: every notice the digest gate calls neutral,
// on a compiled rig nothing has dirtied since its last commit or settle, has the
// digest recomputed there and then, and moving it is fatal.
const bool _kDigestGateVerifyRequested =
    TfGetenvBool("RIGEXEC_VERIFY_DIGEST_GATE", false);

const TfToken _kAvarChannels[] = {_tokens->avarsTx,
                                  _tokens->avarsTy,
                                  _tokens->avarsTz,
                                  _tokens->avarsSx,
                                  _tokens->avarsSy,
                                  _tokens->avarsSz,
                                  _tokens->avarsRx,
                                  _tokens->avarsRy,
                                  _tokens->avarsRz,
                                  _tokens->avarsRspin,
                                  _tokens->avarsUnitScaleFactor};

// Whether \p notice is provably nothing but new VALUES on the numeric avar
// channels (see _OnObjectsChanged): the gate for the in-place patch path.
// Shared by the notice handler and ClassifyNoticeDisposition, so the two
// can never disagree about which branch a notice takes.
bool
_NoticeIsAvarValuesOnly(const UsdNotice::ObjectsChanged &notice)
{
    if (!notice.GetResolvedAssetPathsResyncedPaths().empty()) {
        return false;
    }
    const TfToken &kDefault = _tokens->defaultToken;
    const TfToken &kTimeSamples = _tokens->timeSamples;
    const TfToken &kSpline = _tokens->spline;
    const TfToken &kTypeName = _tokens->typeName;
    // The numeric channels only. avars:defaultSpace,
    // avars:rotationOrder and avars:rotationSign choose how a frame is
    // composed, which is structure, so they are not in this list -- the
    // baked program captures the sign once per slot and only a recompile
    // can move it.
    const auto isChannel = [](const TfToken &name) {
        return _IsAvarValueChannel(name);
    };
    bool sawAvar = false;
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!path.IsPropertyPath() || !isChannel(path.GetNameToken())) {
            return false;
        }
        for (const TfToken &field : notice.GetChangedFields(path)) {
            if (field != kTypeName && field != kDefault &&
                field != kTimeSamples && field != kSpline) {
                return false;
            }
        }
        sawAvar = true;
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (path.IsPrimPath()) {
            continue; // ancestor info around the edit
        }
        if (!isChannel(path.GetNameToken())) {
            return false;
        }
        for (const TfToken &field : notice.GetChangedFields(path)) {
            if (field != kDefault && field != kTimeSamples &&
                field != kSpline) {
                return false;
            }
        }
        sawAvar = true;
    }
    return sawAvar;
}

// Built while the library loads, so a notice on any thread compares without
// a guarded static.
const TfToken _mlMoverType(SchemaTypeName::RigExecMlMover);
const TfToken _animatedMapsType(SchemaTypeName::RigExecAnimatedMaps);

// The types whose prims the digest writes the path of for the type alone,
// wherever under the rig they sit: the discovered joints, controls, volume
// weights and pose interpolators, and every aggregate solver.
bool
_IsDigestDiscoveredType(const TfToken &type)
{
    const TfToken &kJoint = _tokens->RigExecJoint;
    const TfToken &kControl = _tokens->RigExecControl;
    const TfToken &kInterpolator = _tokens->RigExecPoseInterpolator;
    return type == kJoint || type == kControl || type == kInterpolator ||
           type == _mlMoverType || type == _animatedMapsType ||
           _IsVolumeWeightType(type) || _IsAggregateSolverType(type);
}

} // namespace

namespace evaluatorDetail {

bool
_IsAvarValueChannel(const TfToken &name)
{
    for (const TfToken &avar : _kAvarChannels) {
        if (name == avar) {
            return true;
        }
    }
    return false;
}

_CertainStructuralCounts *
_CertainStructuralVerifyCounts()
{
    static _CertainStructuralCounts *const counts =
        []() -> _CertainStructuralCounts * {
        if (!TfGetenvBool("RIGEXEC_VERIFY_CERTAIN_STRUCTURAL", false)) {
            return nullptr;
        }
        // Never freed: the exit hook reads it after statics may be gone.
        static _CertainStructuralCounts *const created =
            std::make_unique<_CertainStructuralCounts>().release();
        std::atexit([]() {
            std::fprintf(stderr,
                         "RIGEXEC_VERIFY_CERTAIN_STRUCTURAL: %zu certainly "
                         "structural edit(s), %zu false positive(s); %zu "
                         "structural edit(s) found by the digest\n",
                         created->tagged.load(), created->falsePositives.load(),
                         created->digestFound.load());
            std::fflush(stderr);
        });
        return created;
    }();
    return counts;
}

} // namespace evaluatorDetail

// A channel's spec that goes names no field, and may have held a connection:
// the undo of a wire drawn into the channel. Whether a resynced property is
// connected now, or was when the digest was written.
bool
RigExecRigEvaluator::_NoticeRewiresChannel(
    const UsdNotice::ObjectsChanged &notice) const
{
    const _DigestGate &gate = _rigState.digestGate;
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!path.IsPropertyPath()) {
            continue;
        }
        if (gate.connected.count(path)) {
            return true;
        }
        for (const _CertainFootprint &certain : gate.certain) {
            if (certain.closureConnections.count(path)) {
                return true;
            }
        }
        const UsdAttribute attribute =
            _stage ? _stage->GetAttributeAtPath(path) : UsdAttribute();
        if (attribute && attribute.HasAuthoredConnections()) {
            return true;
        }
    }
    return false;
}

// Whether a property the notice names has another type, number of time
// samples or sample state than the digest wrote of it. A notice of nothing
// but a channel's values can be that: a default given over the samples of
// a channel something is connected to makes their number 0.
bool
RigExecRigEvaluator::_NoticeMovesCountedSamples(
    const UsdNotice::ObjectsChanged &notice) const
{
    using SampleRead = _CertainFootprint::SampleRead;
    const auto moved = [this](const SdfPath &path) {
        if (!path.IsPropertyPath()) {
            return false;
        }
        const UsdAttribute attribute = _stage->GetAttributeAtPath(path);
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            const auto found = certain.sampleCountReads.find(path);
            if (found == certain.sampleCountReads.end()) {
                continue;
            }
            const bool live = found->second.samples == SampleRead::kLive;
            SampleRead now;
            if (attribute) {
                now.type = attribute.GetTypeName().GetAsToken();
                now.samples =
                    live ? SampleRead::kLive : attribute.GetNumTimeSamples();
                if (found->second.state >= 0) {
                    now.state = _SampleState(attribute);
                }
            }
            if (!(now == found->second)) {
                return true;
            }
        }
        return false;
    };
    if (!_stage || !_rigState.digestGate.valid) {
        return false;
    }
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (moved(path)) {
            return true;
        }
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (moved(path)) {
            return true;
        }
    }
    return false;
}

bool
RigExecRigEvaluator::DigestCountsSamplesOf(const SdfPath &attribute) const
{
    const _DigestGate &gate = _rigState.digestGate;
    if (!gate.valid) {
        return true;
    }
    for (const _CertainFootprint &certain : gate.certain) {
        const auto found = certain.sampleCountReads.find(attribute);
        if (found != certain.sampleCountReads.end() &&
            found->second.samples != _CertainFootprint::SampleRead::kLive) {
            return true;
        }
    }
    return false;
}

RigExecNoticeDisposition
RigExecRigEvaluator::ClassifyNoticeDisposition(
    const UsdNotice::ObjectsChanged &notice,
    std::vector<SdfPath> *patchedPaths) const
{
    if (patchedPaths) {
        patchedPaths->clear();
    }
    if (!_bakedProgram) {
        return RigExecNoticeDisposition::None;
    }
    // Routed to nothing: a value no step reads.
    if (RigExecNoticeIsDisplayOnly(notice)) {
        return RigExecNoticeDisposition::Edited;
    }
    std::vector<SdfPath> paths;
    if (_NoticeIsAvarValuesOnly(notice) && !_NoticeRewiresChannel(notice) &&
        _bakedProgram->DryRunAvarValueEdits(notice, &paths)) {
        if (patchedPaths) {
            *patchedPaths = std::move(paths);
        }
        return RigExecNoticeDisposition::Patched;
    }
    if (_bakedProgram->DryRunMixedValueEdits(notice, &paths)) {
        if (patchedPaths) {
            *patchedPaths = std::move(paths);
        }
        return RigExecNoticeDisposition::Edited;
    }
    // Avar values in the rebuild index beside edits nothing captured: the
    // values are patched and the rest owes one whole run, not a rebuild. A
    // captured array changed beside them is replaced by neither.
    std::set<SdfPath> replaced;
    _bakedProgram->DryRunPinnedValueEdits(notice, &replaced);
    const RigExecNoticeDisposition wholeRun =
        replaced.empty() ? RigExecNoticeDisposition::StampBumped
                         : RigExecNoticeDisposition::Stale;
    if (_bakedProgram->DryRunAvarValuesBesideOthers(notice)) {
        return wholeRun;
    }
    if (_bakedProgram->IsInvalidatedBy(notice)) {
        return RigExecNoticeDisposition::Stale;
    }
    if (_bakedProgram->DryRunValueEdits(notice, &paths)) {
        if (patchedPaths) {
            *patchedPaths = std::move(paths);
        }
        return RigExecNoticeDisposition::Edited;
    }
    return wholeRun;
}

RigExecRigEvaluator::_DigestGate
RigExecRigEvaluator::_MakeDigestGate(
    _DigestFootprint (&parts)[_DigestSegmentCount])
{
    _DigestGate gate;
    gate.valid = true;
    // Kept per segment rather than merged: each is asked by lookup, and
    // three lookups cost less than building one table out of three.
    gate.connected = std::move(parts[0].connected);
    gate.connectedAt = parts[0].connectedAt;
    for (_DigestFootprint &part : parts) {
        gate.Cover(part);
        gate.certain.push_back(std::move(part.certain));
    }
    for (_DigestFootprint &part : parts) {
        for (_BlendBlock &block : part.blends) {
            gate.Cover(*block.footprint);
            gate.certain.push_back(std::move(block.footprint->certain));
            block.parts = std::move(block.footprint->parts);
            block.footprint.reset();
            gate.blends.push_back(std::move(block));
        }
    }
    for (_DigestFootprint &part : parts) {
        for (_MoverBlock &block : part.movers) {
            if (block.footprint) {
                gate.Cover(*block.footprint);
                gate.chainCertain[block.mover] =
                    std::move(block.footprint->certain);
                block.footprint.reset();
            }
            gate.movers.push_back(std::move(block));
        }
    }
    gate.chainsCertain = gate.certain.size();
    gate.certain.emplace_back();
    gate.JoinChainCertain();
    gate.drivesAt = parts[0].drivesAt;
    _CertainFootprint drives;
    if (parts[0].drives) {
        gate.Cover(*parts[0].drives);
        drives = std::move(parts[0].drives->certain);
        gate.driveParts = std::move(parts[0].drives->parts);
    }
    gate.drivesCertain = gate.certain.size();
    gate.certain.push_back(std::move(drives));
    return gate;
}

namespace {

constexpr size_t _pathBits = size_t(1) << 22;

/// What the paths of the digest's text are made of, the slashes aside.
bool
_InName(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           (c >= '0' && c <= '9') || c == '_' || (unsigned char)c >= 0x80;
}

constexpr uint64_t _pathSeed = 0xcbf29ce484222325ull;

uint64_t
_NextPathHash(uint64_t hash, char c)
{
    return (hash ^ (unsigned char)c) * 0x100000001b3ull;
}

size_t
_PathBit(uint64_t hash)
{
    return size_t((hash ^ (hash >> 32)) % _pathBits);
}

} // namespace

void
RigExecRigEvaluator::_DigestGate::IndexPaths(const std::string &root)
{
    pathRoot = root;
    paths.assign(_pathBits / 64, 0);
    for (const std::string &segment : text)
        AddPaths(segment);
}

void
RigExecRigEvaluator::_DigestGate::AddPaths(const std::string &written)
{
    if (paths.empty())
        return;
    const auto spelled = [this](uint64_t hash) {
        const size_t bit = _PathBit(hash);
        paths[bit / 64] |= uint64_t(1) << (bit % 64);
    };
    for (size_t at = written.find(pathRoot); at != std::string::npos;
         at = written.find(pathRoot, at + 1)) {
        // Every prim on the way is spelled too.
        uint64_t hash = _pathSeed;
        for (size_t end = at + pathRoot.size();
             end < written.size() &&
             (written[end] == '/' || _InName(written[end]));
             ++end) {
            if (written[end] == '/')
                spelled(hash);
            hash = _NextPathHash(hash, written[end]);
        }
        spelled(hash);
    }
}

bool
RigExecRigEvaluator::_DigestGate::MaySpell(const std::string &path) const
{
    if (paths.empty() || path.compare(0, pathRoot.size(), pathRoot) != 0)
        return true;
    uint64_t hash = _pathSeed;
    for (size_t i = pathRoot.size(); i < path.size(); ++i)
        hash = _NextPathHash(hash, path[i]);
    const size_t bit = _PathBit(hash);
    return (paths[bit / 64] >> (bit % 64)) & 1;
}

void
RigExecRigEvaluator::_DigestGate::AddChainCertain(
    const _CertainFootprint &wrote)
{
    certain[chainsCertain].Add(wrote);
}

void
RigExecRigEvaluator::_CertainFootprint::Add(const _CertainFootprint &wrote)
{
    _CertainFootprint &all = *this;
    all.prims.insert(wrote.prims.begin(), wrote.prims.end());
    for (const auto &[key, targets] : wrote.targets) {
        const auto held = all.targets.emplace(key, targets);
        held.first->second.sorted = held.first->second.sorted && targets.sorted;
    }
    all.jointElements.insert(wrote.jointElements.begin(),
                             wrote.jointElements.end());
    all.closurePrims.insert(wrote.closurePrims.begin(),
                            wrote.closurePrims.end());
    all.closureConnections.insert(wrote.closureConnections.begin(),
                                  wrote.closureConnections.end());
    all.closureAttributes.insert(wrote.closureAttributes.begin(),
                                 wrote.closureAttributes.end());
    all.valueReads.insert(wrote.valueReads.begin(), wrote.valueReads.end());
    all.sampleCountReads.insert(wrote.sampleCountReads.begin(),
                                wrote.sampleCountReads.end());
    all.pointCounts.insert(wrote.pointCounts.begin(), wrote.pointCounts.end());
}

void
RigExecRigEvaluator::_DigestGate::JoinChainCertain()
{
    certain[chainsCertain] = _CertainFootprint();
    for (const auto &[mover, wrote] : chainCertain)
        AddChainCertain(wrote);
}

void
RigExecRigEvaluator::_DigestGate::Cover(const _DigestFootprint &part)
{
    // Every recorded prim and every ancestor of one, walked up only until a
    // path already present: that path's own ancestors went in with it.
    const auto cover = [this](const SdfPath &prim) {
        for (SdfPath path = prim; !path.IsEmpty();
             path = path.GetParentPath()) {
            if (!covered.insert(path).second || path.IsAbsoluteRootPath()) {
                break;
            }
        }
    };
    for (const SdfPath &prim : part.read) {
        read.insert(prim);
        cover(prim);
    }
    for (const SdfPath &prim : part.ancestors) {
        cover(prim);
    }
}

bool
RigExecRigEvaluator::_NoticeIsDigestSuspect(
    const UsdNotice::ObjectsChanged &notice) const
{
    if (!_rigState.digestGate.valid ||
        !notice.GetResolvedAssetPathsResyncedPaths().empty()) {
        return true;
    }
    // Judged per prim: a property path answers for its prim, which is the
    // grain the footprint was recorded at.
    const auto suspect = [this](const SdfPath &path, bool resync) {
        const SdfPath prim = path.GetPrimPath();
        // Anything in the rig: the digest reads the rig whole.
        if (prim.HasPrefix(_rigPath)) {
            return true;
        }
        // A resync at or above the rig recomposes all of it.
        if (resync && _rigPath.HasPrefix(prim)) {
            return true;
        }
        // Changed info on a prim outside the rig, rather than on one of its
        // properties. The digest reads no prim metadata there, and USD
        // reports the fields that could move it -- active, kind, specifier,
        // typeName, apiSchemas -- as resyncs. It is also what every edit
        // under a prim says about the prim itself: defining a child raises
        // it on the parent, which is an ancestor every chain walks through.
        if (!resync && path.IsPrimPath()) {
            return false;
        }
        // The digest follows instance proxies, and an edit behind one is
        // reported on the prototype, not on the proxy path it read.
        if (UsdPrim::IsPathInPrototype(prim)) {
            return true;
        }
        // On or above a prim the digest read or walked through.
        if (_rigState.digestGate.covered.count(prim)) {
            return true;
        }
        // Under a prim it read. Not under an ancestor it only walked
        // through: nothing below an ancestor is read by way of it.
        for (SdfPath above = prim.GetParentPath();
             !above.IsEmpty() && !above.IsAbsoluteRootPath();
             above = above.GetParentPath()) {
            if (_rigState.digestGate.read.count(above)) {
                return true;
            }
        }
        return false;
    };
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (suspect(path, true)) {
            return true;
        }
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (suspect(path, false)) {
            return true;
        }
    }
    return false;
}

bool
RigExecRigEvaluator::_NoticeIsDigestValueNeutral(
    const UsdNotice::ObjectsChanged &notice) const
{
    if (!_rigState.digestGate.valid || !_stage ||
        !notice.GetResolvedAssetPathsResyncedPaths().empty()) {
        return false;
    }
    const TfToken &kDefault = _tokens->defaultToken;
    const TfToken &kTimeSamples = _tokens->timeSamples;
    const TfToken &kSpline = _tokens->spline;
    const TfToken &kTypeName = _tokens->typeName;
    const TfToken &kCustom = _tokens->custom;
    const TfToken &kVariability = _tokens->variability;
    // The digest wrote the size of a painted weight's values, and an edit
    // the program takes in place keeps it.
    std::set<SdfPath> replaced;
    if (_bakedProgram)
        _bakedProgram->DryRunPinnedValueEdits(notice, &replaced);
    const auto valueRead = [this, &replaced](const SdfPath &path) {
        if (replaced.count(path)) {
            return false;
        }
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            if (certain.valueReads.count(path)) {
                return true;
            }
        }
        return false;
    };
    // Whether a walk wrote this attribute's sample count and type, and
    // whether either could have moved: a sample authored or removed, or the
    // attribute not having the type the walk wrote (including appearing
    // where the walk wrote "missing").
    const auto samplesMoved = [this](const SdfPath &path,
                                     const std::vector<TfToken> &fields,
                                     const UsdAttribute &attribute) {
        const TfToken &kSamples = _tokens->timeSamples;
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            const auto found = certain.sampleCountReads.find(path);
            if (found == certain.sampleCountReads.end()) {
                continue;
            }
            // Of a live channel the digest wrote no count at all.
            using SampleRead = _CertainFootprint::SampleRead;
            const bool live = found->second.samples == SampleRead::kLive;
            if (!live && std::find(fields.begin(), fields.end(), kSamples) !=
                             fields.end()) {
                return true;
            }
            // A default given over samples in a weaker layer, or taken
            // away from over them, names no sample and moves the count.
            _CertainFootprint::SampleRead now;
            if (attribute) {
                now.type = attribute.GetTypeName().GetAsToken();
                now.samples =
                    live ? SampleRead::kLive : attribute.GetNumTimeSamples();
                if (found->second.state >= 0)
                    now.state = _SampleState(attribute);
            }
            if (!(now == found->second)) {
                return true;
            }
        }
        return false;
    };
    // Whether the digest wrote the sizes of these points, and they are no
    // longer the sizes it wrote: a point added or taken, a sample of another
    // size, or the attribute coming or going.
    const auto countsMoved = [this](const SdfPath &path) {
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            const auto found = certain.pointCounts.find(path);
            if (found != certain.pointCounts.end() &&
                found->second !=
                    _PointCardinalities(_stage->GetAttributeAtPath(path))) {
                return true;
            }
        }
        return false;
    };
    // What the digest wrote about this attribute's prim: whether it listed
    // the prim's attributes, and the type it wrote for this one if so.
    const auto listed = [this](const SdfPath &path, const TfToken **type,
                               const SdfPathVector **sources) {
        *type = nullptr;
        *sources = nullptr;
        bool prim = false;
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            prim = prim || certain.closurePrims.count(path.GetPrimPath()) > 0;
            const auto found = certain.closureAttributes.find(path);
            if (found != certain.closureAttributes.end()) {
                *type = &found->second;
            }
            const auto connected = certain.closureConnections.find(path);
            if (connected != certain.closureConnections.end()) {
                *sources = &connected->second;
            }
        }
        return prim;
    };
    // A spec that goes names no field, and may have held a connection. What
    // the digest wrote of every connected input that is this attribute, or
    // is led through it to its source, is written again and must read the
    // same; and it may not be a connected input the digest has not seen.
    const auto rewired = [this](const UsdAttribute &attribute) {
        const std::map<SdfPath, std::string> &connected =
            _rigState.digestGate.connected;
        const SdfPath path = attribute.GetPath();
        if (attribute.HasAuthoredConnections() && !connected.count(path)) {
            return true;
        }
        const std::string &name = path.GetString();
        for (const auto &[input, text] : connected) {
            if (text.find(name) == std::string::npos) {
                continue;
            }
            const auto now = _DigestConnectedInputs(
                _stage->GetPrimAtPath(input.GetPrimPath()), nullptr);
            const auto found = now.find(input);
            if (found == now.end() || found->second != text) {
                return true;
            }
        }
        return false;
    };
    bool sawValue = false;
    // A property resync is a spec appearing or going away under a value --
    // the first value a layer authors for a channel, or the undo removing
    // it. It may restate the spec's own fields, never a connection. Only on
    // the walk of an input read the long way every frame, or on an avar the
    // program patches from the attribute itself: anything else may hold a
    // query pinned to the spec it resolved, which the settle refreshes.
    // Or on the points a chain starts from, of which the digest wrote the
    // sizes alone (countsMoved) and whose query the program makes again: a
    // first stroke on a mesh in a layer that said nothing of it, and its
    // undo.
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!path.IsPropertyPath() || valueRead(path) || !_bakedProgram ||
            !(replaced.count(path) || _bakedProgram->ReadsLive(path) ||
              _bakedProgram->ReadsThroughQueries(path) ||
              _bakedProgram->IsPatchableAvarPath(path) ||
              _bakedProgram->ReadsAsBasePoints(path))) {
            return false;
        }
        for (const TfToken &field : notice.GetChangedFields(path)) {
            if (field != kDefault && field != kTimeSamples &&
                field != kSpline && field != kTypeName && field != kCustom &&
                field != kVariability) {
                return false;
            }
        }
        const UsdAttribute attribute = _stage->GetAttributeAtPath(path);
        if (!attribute ||
            samplesMoved(path, notice.GetChangedFields(path), attribute) ||
            countsMoved(path) || rewired(attribute)) {
            return false;
        }
        const TfToken *type = nullptr;
        const SdfPathVector *sources = nullptr;
        if (listed(path, &type, &sources)) {
            // Retyped, or one the listing would hold now and did not. The
            // listing holds a prim's pose-input seeds, so one that is none,
            // a dial of the rig's own that nothing is connected into, was
            // not in it and is not: its first opinion in a layer, and the
            // last one going, leave the digest where it was.
            if (type ? *type != attribute.GetTypeName().GetAsToken()
                     : _IsPoseInputSeed(attribute)) {
                return false;
            }
            // And connected as the listing has it.
            if (_AuthoredConnections(attribute) !=
                (sources ? *sources : SdfPathVector())) {
                return false;
            }
        }
        sawValue = true;
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (path.IsPrimPath()) {
            // The empty info every ancestor of an edited spec reports.
            if (!notice.GetChangedFields(path).empty()) {
                return false;
            }
            continue;
        }
        if (valueRead(path)) {
            return false;
        }
        const std::vector<TfToken> fields = notice.GetChangedFields(path);
        for (const TfToken &field : fields) {
            if (field != kDefault && field != kTimeSamples &&
                field != kSpline) {
                return false;
            }
        }
        if (samplesMoved(path, fields, _stage->GetAttributeAtPath(path)) ||
            countsMoved(path)) {
            return false;
        }
        sawValue = true;
    }
    return sawValue;
}

void
RigExecRigEvaluator::_VerifyNeutralNotice(
    const UsdNotice::ObjectsChanged &notice) const
{
    // Nothing since the last commit or settle was suspect, so the committed
    // digest is the digest of the stage this notice found; recomputed now,
    // on the stage it left behind, it must not have moved.
    const size_t digest = _SettleStructureDigest();
    if (digest == _structureDigest) {
        return;
    }
    std::string paths;
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        paths += " resync:" + path.GetString();
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        paths += " info:" + path.GetString();
    }
    const std::string message = TfStringPrintf(
        "RIGEXEC_VERIFY_DIGEST_GATE: a notice the digest gate called neutral "
        "moved the structure digest of <%s>; it named%s",
        _rigPath.GetText(), paths.c_str());
    // Written out first as well: a fatal error's own text was measured not
    // to reach a Windows test's stderr before the abort, and a violation
    // nobody can read names no path to fix.
    std::fputs((message + "\n").c_str(), stderr);
    std::fflush(stderr);
    TF_FATAL_ERROR("%s", message.c_str());
}

void
RigExecRigEvaluator::_NoteCertainStructuralCandidates(
    const UsdNotice::ObjectsChanged &notice)
{
    // Judged against the committed footprint, so there is nothing to note
    // without one: the settle computes the digest either way.
    if (!_rigState.digestGate.valid || _rigState.certainCandidatesOverflowed) {
        return;
    }
    // A bound on what one settle judges. An edit past it -- a layer swap, a
    // reference retargeted -- is one whose digest has to be computed to be
    // sure of anything, and it gets exactly that.
    static constexpr size_t kMaxCandidates = 256;
    const auto note = [this](const SdfPath &path) {
        if (_rigState.certainCandidates.size() == kMaxCandidates) {
            _rigState.certainCandidatesOverflowed = true;
            _rigState.certainCandidates.clear();
            return false;
        }
        _rigState.certainCandidates.push_back(path);
        return true;
    };
    // Whether the committed footprint recorded anything the property could
    // change: its targets, a solver's jointElements, or an attribute of a
    // pose-input closure prim.
    const auto recorded = [this](const SdfPath &property) {
        const _CertainFootprint::PropertyKey key{property.GetPrimPath(),
                                                 property.GetNameToken()};
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            if (certain.targets.count(key) ||
                certain.jointElements.count(key.prim) ||
                certain.closurePrims.count(key.prim)) {
                return true;
            }
        }
        return false;
    };
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        // A prim resync strictly inside the rig: at or above the rig root,
        // everything recomposes, and that is the digest's to judge.
        const bool candidate =
            path.IsPrimPath() ? path != _rigPath && path.HasPrefix(_rigPath)
                              : path.IsPropertyPath() && recorded(path);
        if (candidate && !note(path)) {
            return;
        }
    }
    const TfToken &kTargetPaths = _tokens->targetPaths;
    const TfToken &kConnectionPaths = _tokens->connectionPaths;
    const TfToken &kJointElements = _tokens->rigExecJointElements;
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (!path.IsPropertyPath()) {
            continue;
        }
        bool listEdit = path.GetNameToken() == kJointElements;
        for (const TfToken &field : notice.GetChangedFields(path)) {
            listEdit =
                listEdit || field == kTargetPaths || field == kConnectionPaths;
        }
        if (listEdit && recorded(path) && !note(path)) {
            return;
        }
    }
}

bool
RigExecRigEvaluator::_EditIsCertainlyStructural() const
{
    if (!_rigState.digestGate.valid || _rigState.certainCandidatesOverflowed ||
        _rigState.certainCandidates.empty() || !_stage) {
        return false;
    }
    // The digest walks the rig with the default predicate, so a rig that no
    // longer passes it is a rig whose every list has changed shape, which is
    // the digest's to say.
    const UsdPrim rig = _stage->GetPrimAtPath(_rigPath);
    if (!rig || rig.IsInstanceProxy() || !UsdPrimDefaultPredicate(rig)) {
        return false;
    }
    const TfToken &kJoint = _tokens->RigExecJoint;
    const TfToken &kJointElements = _tokens->rigExecJointElements;
    // A prim's state as the digest's discovery walks see it now: its type,
    // when it is in the walk and of a discovered type; empty when it is not
    // written for its type at all; nothing when that cannot be told. A joint
    // outside the walk is the case that cannot: a solver's rigExec:joints
    // still unions it into the joint set, so leaving the walk need not move
    // the digest.
    const auto stateNow =
        [this](const SdfPath &path) -> std::optional<TfToken> {
        const UsdPrim prim = _stage->GetPrimAtPath(path);
        if (!prim) {
            return TfToken();
        }
        const TfToken type = prim.GetTypeName();
        if (!_IsDigestDiscoveredType(type)) {
            return TfToken();
        }
        bool walked = !prim.IsInstanceProxy();
        for (UsdPrim at = prim; walked && at.GetPath() != _rigPath;
             at = at.GetParent()) {
            walked = UsdPrimDefaultPredicate(at);
        }
        if (walked) {
            return type;
        }
        if (type == _tokens->RigExecJoint) {
            return std::nullopt;
        }
        return TfToken();
    };
    const auto changed = [&stateNow](const SdfPath &path,
                                     const TfToken &recorded) {
        const std::optional<TfToken> now = stateNow(path);
        return now && *now != recorded;
    };
    for (const SdfPath &path : _rigState.certainCandidates) {
        if (path.IsPrimPath()) {
            // The resynced prim and every recorded prim below it: a prim
            // resync recomposes the whole subtree, so it can remove, retype
            // or deactivate anything the last digest listed there. A prim
            // it creates below itself is not looked for.
            bool recordedHere = false;
            for (const _CertainFootprint &certain :
                 _rigState.digestGate.certain) {
                for (auto it = certain.prims.lower_bound(path);
                     it != certain.prims.end() && it->first.HasPrefix(path);
                     ++it) {
                    recordedHere = recordedHere || it->first == path;
                    if (changed(it->first, it->second)) {
                        return true;
                    }
                }
            }
            if (!recordedHere && changed(path, TfToken())) {
                return true;
            }
            continue;
        }
        // A property: its owner must still stand for the digest to reach it
        // where it did.
        const UsdPrim owner = _stage->GetPrimAtPath(path.GetPrimPath());
        if (!owner) {
            continue;
        }
        const _CertainFootprint::PropertyKey key{path.GetPrimPath(),
                                                 path.GetNameToken()};
        for (const _CertainFootprint &certain : _rigState.digestGate.certain) {
            const auto targets = certain.targets.find(key);
            if (targets != certain.targets.end()) {
                SdfPathVector now;
                if (const UsdRelationship rel =
                        owner.GetRelationship(key.name)) {
                    rel.GetTargets(&now);
                }
                SdfPathVector before = targets->second.targets;
                if (targets->second.sorted) {
                    std::sort(now.begin(), now.end());
                    std::sort(before.begin(), before.end());
                }
                if (now != before) {
                    return true;
                }
            }
            const auto elements = certain.jointElements.find(key.prim);
            if (elements != certain.jointElements.end() &&
                key.name == kJointElements) {
                VtIntArray values;
                size_t samples = 0;
                if (const UsdAttribute attr = owner.GetAttribute(key.name)) {
                    attr.Get(&values);
                    samples = attr.GetNumTimeSamples();
                }
                if (values != elements->second.values ||
                    samples != elements->second.samples) {
                    return true;
                }
            }
            if (certain.closurePrims.count(key.prim)) {
                // Every attribute of a closure prim is written with its
                // sources, so its sources now are compared with the ones
                // recorded -- none, where it was not recorded as connected.
                // One that is gone was certainly written only if it was
                // recorded: an unconnected one may never have existed.
                const auto connected = certain.closureConnections.find(path);
                const bool wasConnected =
                    connected != certain.closureConnections.end();
                const UsdAttribute attr = owner.GetAttribute(key.name);
                if (!attr) {
                    if (wasConnected) {
                        return true;
                    }
                } else if (_AuthoredConnections(attr) !=
                           (wasConnected ? connected->second
                                         : SdfPathVector())) {
                    return true;
                }
            }
        }
    }
    return false;
}

/// Whether \p notice names more than values: a prim or a property that came or
/// went, the targets of a relationship, or a mover's mode.
static bool
RewiresAnything(const UsdNotice::ObjectsChanged &notice)
{
    const auto resynced = notice.GetResyncedPaths();
    if (resynced.begin() != resynced.end())
        return true;
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (!path.IsPropertyPath())
            continue;
        if (path.GetNameToken() == SchemaAttrText::rigExecMode)
            return true;
        for (const TfToken &field : notice.GetChangedFields(path))
            if (field != _tokens->defaultToken &&
                field != _tokens->timeSamples && field != _tokens->spline)
                return true;
    }
    return false;
}

// The movers whose weight's data, or whose wire's bind coordinates, an edit can
// reach.
struct RigExecRigEvaluator::_WeightReaders {
    /// By the path of each weight object, one read through others too, and of
    /// each attribute of bind coordinates.
    std::map<SdfPath, std::vector<SdfPath>> of;
    std::map<SdfPath, _WeightedDomain> domains;
};

const RigExecRigEvaluator::_WeightReaders &
RigExecRigEvaluator::_GetWeightReaders() const
{
    if (_weightReaders)
        return *_weightReaders;
    const auto made = std::make_shared<_WeightReaders>();
    auto &readers = made->of;
    const auto add = [&](const SdfPath &path) {
        const UsdPrim mover = _stage->GetPrimAtPath(path);
        SdfPathVector targets;
        _WeightedDomain domain;
        std::string error;
        if (!mover || !RigExecMoverTargets(mover, &targets) ||
            !_ResolveWeightedDomain(_stage, mover, targets, &domain, &error))
            return;
        if (domain.weight.IsEmpty() && domain.wireBinds.IsEmpty())
            return;
        if (!domain.wireBinds.IsEmpty())
            readers[domain.wireBinds].push_back(path);
        std::set<SdfPath> seen;
        SdfPathVector weights;
        if (!domain.weight.IsEmpty())
            weights.push_back(domain.weight);
        while (!weights.empty()) {
            const UsdPrim weight = _stage->GetPrimAtPath(weights.back());
            weights.pop_back();
            if (!weight || !seen.insert(weight.GetPath()).second)
                continue;
            readers[weight.GetPath()].push_back(path);
            for (const TfToken &name :
                 {_tokens->rigExecInputWeights, _tokens->rigExecBaseWeight})
                for (const SdfPath &input :
                     RigExecRelationshipTargets(weight, name))
                    weights.push_back(input);
        }
        made->domains.emplace(path, std::move(domain));
    };
    for (const RigExecMoverRecord &mover : _movers)
        add(mover.moverPath);
    for (const auto &[mover, reason] : _skippedOperations)
        add(mover);
    _weightReaders = made;
    return *made;
}

// Whether an input a mover takes only as a held value is now one that a
// compile answers otherwise: time samples come over a delta mush's rest
// points and the compile leaves the mover out, or go and it takes it again.
// Told by the names a notice holds, so an edit of anything else costs a
// lookup of its prim's type.
bool
RigExecRigEvaluator::_NoticeMovesStaticInput(
    const UsdNotice::ObjectsChanged &notice) const
{
    std::set<SdfPath> asked;
    // \p name is the input that is named, or empty for all of the mover.
    const auto moves = [&](const SdfPath &mover, const TfToken &name) {
        const UsdPrim prim = _stage->GetPrimAtPath(mover);
        const RigExecMoverHandler *handler =
            prim ? RigExecFindMoverHandler(prim.GetTypeName()) : nullptr;
        if (!handler || !handler->validate)
            return false;
        const std::vector<TfToken> &names = handler->staticAttributes;
        if (names.empty() ||
            (!name.IsEmpty() &&
             std::find(names.begin(), names.end(), name) == names.end()) ||
            !asked.insert(mover).second)
            return false;
        const auto skipped = _skippedOperations.find(mover);
        const bool left = skipped != _skippedOperations.end();
        if (!left && std::none_of(_movers.begin(), _movers.end(),
                                  [&](const RigExecMoverRecord &record) {
                                      return record.moverPath == mover;
                                  }))
            return false;
        SdfPathVector targets;
        if (!RigExecMoverTargets(prim, &targets) || targets.empty())
            return false;
        std::string error;
        const RigExecMoverValidateContext context{_stage, prim, targets,
                                                  handler};
        if (handler->validate(context, &error))
            error.clear();
        return left ? error != skipped->second : !error.empty();
    };
    const auto named = [&](const SdfPath &path) {
        return path.IsPropertyPath() &&
               moves(path.GetPrimPath(), path.GetNameToken());
    };
    // A prim's spec that goes takes what it said of the inputs with it, and
    // the notice names the prim, or one above it.
    const auto under = [&](const SdfPath &path) {
        if (path.IsPropertyPath())
            return named(path);
        for (const auto &operation : _skippedOperations)
            if (operation.first.HasPrefix(path) &&
                moves(operation.first, TfToken()))
                return true;
        return std::any_of(_movers.begin(), _movers.end(),
                           [&](const RigExecMoverRecord &record) {
                               return record.moverPath.HasPrefix(path) &&
                                      moves(record.moverPath, TfToken());
                           });
    };
    const auto resynced = notice.GetResyncedPaths();
    const auto changed = notice.GetChangedInfoOnlyPaths();
    return std::any_of(resynced.begin(), resynced.end(), under) ||
           std::any_of(changed.begin(), changed.end(), named);
}

bool
RigExecRigEvaluator::_NoticeMovesOperation(
    const UsdNotice::ObjectsChanged &notice, bool absorbs) const
{
    if (!_rigState.Compiled() || !_stage)
        return false;
    if (_NoticeMovesStaticInput(notice))
        return true;
    // The movers whose weight, or a wire's bind coordinates, it names.
    std::set<SdfPath> weighted;
    const TfType coordinates = TfType::Find<VtVec2fArray>();
    const auto weighs = [&](const SdfPath &path) {
        if (!path.IsPropertyPath()) {
            const auto &readers = _GetWeightReaders().of;
            for (auto at = readers.lower_bound(path);
                 at != readers.end() && at->first.HasPrefix(path); ++at)
                weighted.insert(at->second.begin(), at->second.end());
            return;
        }
        const TfToken &name = path.GetNameToken();
        const bool data = name == _tokens->rigExecValues ||
                          name == _tokens->rigExecIndices ||
                          name == _tokens->rigExecDefaultWeight ||
                          name == _tokens->rigExecRepresentation ||
                          name == _tokens->rigExecRangePolicy;
        // Told by its type, so that no other edit looks for the readers.
        if (!data) {
            const UsdAttribute attribute = _stage->GetAttributeAtPath(path);
            if (attribute && attribute.GetTypeName().GetType() != coordinates)
                return;
        }
        const auto &readers = _GetWeightReaders().of;
        const auto found = readers.find(data ? path.GetPrimPath() : path);
        if (found != readers.end())
            weighted.insert(found->second.begin(), found->second.end());
    };
    for (const SdfPath &path : notice.GetResyncedPaths())
        weighs(path);
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths())
        if (path.IsPropertyPath())
            weighs(path);
    if (weighted.empty() && absorbs && _skippedOperations.empty())
        return false;
    const auto names = [&notice](const SdfPath &path) {
        for (const SdfPath &moved : notice.GetResyncedPaths())
            if (path.HasPrefix(moved))
                return true;
        for (const SdfPath &moved : notice.GetChangedInfoOnlyPaths())
            if (path == moved)
                return true;
        return false;
    };
    // What a compile would say of the mover's data now, empty for nothing,
    // when the notice names some of it. How many points the mesh has is
    // structure, which the digest covers.
    const auto says = [&](const SdfPath &mover, std::string *error) {
        error->clear();
        const UsdPrim prim = _stage->GetPrimAtPath(mover);
        const RigExecMoverHandler *handler =
            prim && prim.GetTypeName() == SchemaTypeName::RigExecSkinMover
                ? RigExecFindMoverHandler(prim.GetTypeName())
                : nullptr;
        SdfPathVector targets;
        if (!prim || !RigExecMoverTargets(prim, &targets))
            return false;
        const bool layout =
            handler && handler->validate &&
            std::any_of(handler->layoutAttributes.begin(),
                        handler->layoutAttributes.end(),
                        [&](const TfToken &name) {
                            return names(mover.AppendProperty(name));
                        });
        const bool weight = weighted.count(mover) != 0;
        if (!layout && !weight)
            return false;
        // In the compile's order. A skipped skin's reason may be its layout's
        // while the notice names its weight.
        if (handler && handler->validate &&
            (layout || _IsSkippedOperation(mover))) {
            const RigExecMoverValidateContext context{_stage, prim, targets,
                                                      handler};
            if (!handler->validate(context, error))
                return true;
            error->clear();
        }
        const auto &domains = _GetWeightReaders().domains;
        if (const auto domain = domains.find(mover); domain != domains.end())
            _ValidateMoverWeight(_stage, prim, domain->second, error);
        return true;
    };
    std::string error;
    for (const auto &[mover, reason] : _skippedOperations)
        if (says(mover, &error) && error != reason)
            return true;
    for (const SdfPath &mover : weighted)
        if (!_IsSkippedOperation(mover) && says(mover, &error) &&
            !error.empty())
            return true;
    if (absorbs || !_bakedProgram)
        return false;
    for (const auto &chain : _bakedProgram->_impl->chains)
        for (const auto &revision : chain.revisions)
            if (revision.op == RigExecRevisionOp::Skin &&
                says(revision.moverPath, &error) && !error.empty())
                return true;
    return false;
}

void
RigExecRigEvaluator::_NoteRoundedSkins()
{
    for (const auto &[mover, target] : _bakedProgram->_impl->roundedSkins)
        if (_roundedSkinsNoted.insert(mover).second)
            _splicedNotes.push_back(RigExecRoundedSkinLine(mover, target));
}

bool
RigExecRigEvaluator::_NamesWeightList(const UsdNotice::ObjectsChanged &notice)
{
    const auto named = [](const auto &paths) {
        return std::any_of(paths.begin(), paths.end(), [](const SdfPath &path) {
            return path.IsPropertyPath() &&
                   path.GetNameToken() == _tokens->rigExecIndices;
        });
    };
    return named(notice.GetResyncedPaths()) ||
           named(notice.GetChangedInfoOnlyPaths());
}

void
RigExecRigEvaluator::_WriteWeightLists(const UsdNotice::ObjectsChanged &notice)
{
    _DigestGate &gate = _rigState.digestGate;
    // What waits for the settle may have changed the movers otherwise too:
    // the settle computes the digest, finds the list moved, and compiles.
    if (_rigState.StructureDirty())
        return _ReleaseSplice();
    std::set<SdfPath> movers;
    const auto collect = [&](const auto &paths) {
        for (const SdfPath &path : paths) {
            if (!path.IsPropertyPath() ||
                path.GetNameToken() != _tokens->rigExecIndices)
                continue;
            const auto &readers = _GetWeightReaders().of;
            const auto found = readers.find(path.GetPrimPath());
            if (found != readers.end())
                movers.insert(found->second.begin(), found->second.end());
        }
    };
    collect(notice.GetResyncedPaths());
    collect(notice.GetChangedInfoOnlyPaths());
    if (movers.empty())
        return;
    std::string &text = gate.text[_DigestSegmentCount - 1];
    for (const SdfPath &mover : movers) {
        const auto block = std::find_if(
            gate.movers.begin(), gate.movers.end(),
            [&mover](const _MoverBlock &held) { return held.mover == mover; });
        if (!gate.valid || block == gate.movers.end())
            return _rigState.Transition(
                _CompiledRigState::Edge::StructureSuspect);
        const auto next = std::next(block);
        const size_t from = block->at;
        const size_t size =
            (next == gate.movers.end() ? text.size() : next->at) - from;
        const std::string now = _ComputeStructureDigest(
            _DigestMovers | _DigestOneMover, nullptr, mover);
        text.replace(from, size, now);
        const auto shift = [&](size_t *at) {
            if (*at > from)
                *at += now.size() - size;
        };
        for (_MoverBlock &held : gate.movers)
            shift(&held.at);
        for (_BlendBlock &held : gate.blends)
            shift(&held.at);
    }
    _structureDigest = _JoinStructureDigest(gate.text);
}

RigExecRigEvaluator::_NoticeVerdict
RigExecRigEvaluator::_ClassifyNotice(
    const UsdNotice::ObjectsChanged &notice) const
{
    _NoticeVerdict verdict;
    // The same query the registry's notice adapter consumes: the handler's
    // branch and the adapter's retire/re-resolve decision read one
    // disposition.
    verdict.disposition =
        ClassifyNoticeDisposition(notice, &verdict.patchedPaths);
    // Showing or hiding prims: no step reads visibility, so nothing the rig
    // holds is touched -- above all not the controls' parent transform,
    // which the bake reads whole.
    verdict.displayOnly = RigExecNoticeIsDisplayOnly(notice);
    if (verdict.displayOnly) {
        return verdict;
    }
    // Rebuild the immutable raw Default meshWorldInverse capture, not
    // unrelated sampled provider xforms. The new compile also rechecks the
    // static-transform admission when time samples are added or removed.
    for (const auto &entry : _graphDerivedChains)
        for (const auto &revision : entry.second)
            if ((revision.op == RigExecRevisionOp::SurfaceProjector ||
                 revision.op == RigExecRevisionOp::ShaderDials) &&
                RigExecProjectorMeshCaptureAffected(notice,
                                                    revision.binding.base))
                verdict.captureMoved = true;
    // ... nor one that moves a number of time samples the digest wrote.
    verdict.avarValuesOnly = _NoticeIsAvarValuesOnly(notice) &&
                             !_NoticeRewiresChannel(notice) &&
                             !_NoticeMovesCountedSamples(notice);
    // ... unless the avar the notice names is one a property chain READS.
    //
    // A chain's inputs:value may be connected to a control's avar -- that is
    // how every "distance from rest, from the control's own translate" chain
    // in this rig is built -- and a binding that was resolved before the
    // avar moved is resolved against a stale number. The bindings' own dirty
    // test watches interactive overrides and upstream chains, not authored
    // values, so without this a drag would update such a chain and
    // AUTHORING the same avar would not.
    verdict.chainReadsAvar =
        verdict.avarValuesOnly && !_propertyChainInputs.empty() &&
        [this, &notice]() {
            for (const SdfPath &path : notice.GetResyncedPaths()) {
                if (_propertyChainInputs.count(path))
                    return true;
            }
            for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
                if (_propertyChainInputs.count(path))
                    return true;
            }
            return false;
        }();
    // A notice that moves only values the digest never writes -- a switch,
    // a dial, a space index on a control -- cannot move it, so it is not
    // suspect even inside the rig, where every other notice is: a suspect
    // notice's settle recomputes the whole digest, which would dominate a
    // switch flip.
    // So is one of the points a weight lists, unless the program takes them.
    verdict.structureSuspect =
        !verdict.avarValuesOnly &&
        (!_NoticeIsDigestValueNeutral(notice) ||
         (!verdict.ValueEdits() && _NamesWeightList(notice))) &&
        _NoticeIsDigestSuspect(notice);
    if (!verdict.avarValuesOnly &&
        _NoticeMovesOperation(notice,
                              verdict.Patched() || verdict.ValueEdits())) {
        verdict.operationMoved = true;
        verdict.disposition = RigExecNoticeDisposition::Stale;
    }
    return verdict;
}

void
RigExecRigEvaluator::_OnObjectsChanged(const UsdNotice::ObjectsChanged &notice,
                                       const UsdStageWeakPtr &)
{
    _AssertOwnerThread();
    RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Notice.Evaluator", "notice");
    _compileMemo->NoteEdits(notice);
    _NoticeVerdict verdict = _ClassifyNotice(notice);
    _rigState.lastNoticeDisposition = verdict.disposition;
    _rigState.lastNoticePatchedPaths = std::move(verdict.patchedPaths);
    if (verdict.displayOnly) {
        return;
    }
    ++_stageEditSerial;
    // Never evaluate in a notice callback. External inputs can live anywhere
    // on the stage, so retain conservative structural checks after edits.
    // EXCEPT for a notice that is provably nothing but new VALUES on the
    // numeric avar channels: an Avar Editor slider tick, a typed value, a
    // key moved, a released gizmo. The structure digest never reads an
    // avar's value (only rigExec:* attributes, and the time-sample COUNT of
    // a handful of those), and the rest frames the compiled rig refresh on an edit
    // are rest:*, not avars -- so re-deriving both on every slider tick would
    // only answer "nothing changed". Anything else in the
    // notice -- a resync, a non-avar property, a field other than a value --
    // keeps the conservative path.
    // A RESYNC on one of those channels still qualifies when it is on the
    // property alone. The first value a layer holds for an avar creates its
    // property spec, which USD reports as a property resync carrying only
    // typeName, and undoing it removes the spec, a resync carrying nothing.
    // Every released gizmo drag and its undo is exactly that pair, and
    // treating it as structure would rebake the program on every release.
    // A prim resync is never a value edit and keeps the conservative path.
    // And a notice that is not avar values reaches the digest only when it
    // could move it: _NoticeIsDigestSuspect is the prim-granular gate over
    // what the committed digest read outside the rig. An edit on a material
    // beside the rig, or on another rig, leaves the digest where it was and
    // costs the next settle nothing. The digest itself still trusts no
    // incremental invalidation: a suspect notice recomputes it whole.
    // A suspect notice also names, for the settle to judge, the paths that
    // could make it CERTAINLY structural: a prim whose path the digest
    // writes because of its type, a relationship whose targets it writes, a
    // connection inside a pose-input closure. When one of them has changed,
    // the digest has moved, and the settle compiles without computing it.
    // What an earlier notice left for the settle to judge is no splice's.
    const bool spliceable = !_rigState.StructureDirty() || _pendingSplice.any;
    if (verdict.captureMoved || verdict.operationMoved) {
        _rigState.Transition(_CompiledRigState::Edge::CaptureMoved);
    }
    if (verdict.chainReadsAvar) {
        // The one thing an avar-only notice CAN invalidate, dropped on its
        // own so the rest of the fast path is untouched: an Avar Editor tick
        // still skips the skin layouts, the blend samples and the rest.
        _propertyChainBindings.reset();
    }
    if (!verdict.avarValuesOnly) {
        if (verdict.structureSuspect) {
            _rigState.Transition(_CompiledRigState::Edge::StructureSuspect);
            _NoteCertainStructuralCandidates(notice);
        } else if (!_rigState.StructureDirty() && _rigState.Compiled() &&
                   _kDigestGateVerifyRequested && !_NamesWeightList(notice)) {
            _VerifyNeutralNotice(notice);
        }
    }
    // Who reads a weight goes by prims and by relationships: a value moves
    // neither, and a compile finds them again.
    if (_weightReaders && !verdict.avarValuesOnly && RewiresAnything(notice))
        _weightReaders.reset();
    // The compiled rig's rest frames answer to their own gate, not to the
    // digest: the digest reads no rest:* value, so a rest:rx edit is not a
    // structural edit and never recompiles.
    _NoteRestEdits(notice);
    // The value caches that outlive a generation hold authored values and
    // where they come from, so an edit has to reach the very next read of
    // anything it moved -- and only that: dropping them whole on every
    // notice would re-bind and re-read, on the first frame after any edit,
    // chains, layouts and shapes the edit never touched.
    _ClearValueCaches(notice, verdict.avarValuesOnly);
    // Signature excludes values; the bake read-index decides rebuilds.
    bool held = false;
    if (verdict.captureMoved || verdict.operationMoved) {
        _ReleaseSplice();
    } else if (!verdict.avarValuesOnly && verdict.structureSuspect) {
        held = spliceable && _HoldForSplice(notice, verdict.disposition);
    }
    if (_bakedProgram && held) {
        // Where the settle finds the rig as it was, the program runs on.
        if (verdict.disposition != RigExecNoticeDisposition::Stale)
            _bakedProgram->ReselectQueries(notice);
    } else if (_bakedProgram) {
        if (verdict.Patched()) {
            // Patched in place: the program's avar table already holds the
            // new constants, and its by-value slot comparison re-runs only
            // their cone. No rebuild, and no stamp bump -- the bump would
            // mark the whole program dirty for one run to find what the
            // comparison already finds. The dry run inside the
            // classification already passed, so this applies; a refusal
            // (impossible on this thread, but fail-closed) falls back to
            // the stamp bump.
            if (!_bakedProgram->ApplyAvarValueEdits(notice)) {
                _bakedProgram->BumpProgramStamp();
            }
        } else if (verdict.ValueEdits()) {
            // Routed like an override placed for one run and lifted: the
            // inputs the edit reached are marked, and the next run re-runs
            // the cone of the steps that read them instead of everything.
            // Whatever else the notice named is compared by value where it
            // is read, or read by nothing. A mixed notice (patchable avars
            // beside routed values) is applied as the classification decided
            // it. A refusal (impossible after the classification, but
            // fail-closed) may leave part of the edit written, which no run
            // of this program can put right: it is rebuilt.
            if (!_bakedProgram->ApplyMixedValueEdits(notice) &&
                !_bakedProgram->ApplyValueEdits(notice)) {
                _programState.Transition(_ProgramState::Edge::NoticeStaled);
                _bakedProgram->BumpProgramStamp();
                verdict.disposition = RigExecNoticeDisposition::Stale;
                _rigState.lastNoticeDisposition = verdict.disposition;
                if (_NamesWeightList(notice))
                    _rigState.Transition(
                        _CompiledRigState::Edge::StructureSuspect);
            } else if (_NamesWeightList(notice)) {
                _WriteWeightLists(notice);
                if (_kDigestGateVerifyRequested && !_rigState.StructureDirty())
                    _VerifyNeutralNotice(notice);
            }
            _NoteRoundedSkins();
        } else if (verdict.disposition == RigExecNoticeDisposition::Stale) {
            // The rebuild is allowed to refuse where the standing program did
            // not, and a refusal remembered from before this notice would
            // otherwise answer for a stage that has since changed.
            _programState.Transition(_ProgramState::Edge::NoticeStaled);
            // Input sampling may precede the lazy rebuild. Retire held raw
            // reads too; a structural notice has no routed leaf edits.
            _bakedProgram->BumpProgramStamp();
        } else {
            // The other half of the same index, and the reason the program
            // may skip work at all. A notice that misses the index and that
            // the program could not route is a value edit on something the
            // frame path re-reads through a reader no dirty set names -- or
            // a resync, or layer metadata -- so the program is still right
            // about its structure and may be wrong about any value it cached
            // from the last frame. Saying so here is what makes the next
            // generation run everything once; the program compares its own
            // sources by value from then on. Avars the bake captured and the
            // notice also moved take their new values here.
            _bakedProgram->ApplyAvarValuesBesideOthers(notice);
            // The whole run reads through the queries, and a value that came
            // or went in a spec that stays moves what they resolved.
            _bakedProgram->ReselectQueries(notice);
            _bakedProgram->BumpProgramStamp();
        }
    }
    // The serial moves on the verdict alone: whatever the program does not
    // absorb as a value edit is a structure edit to a consumer.
    if (verdict.BumpsStructureSerial()) {
        ++_stageStructureSerial;
    }
    _LogValueEdit(notice);
    if (!_rigState.StructureDirty())
        _PlaceHeldEdits();
}

void
RigExecRigEvaluator::_LogValueEdit(const UsdNotice::ObjectsChanged &notice)
{
    const bool absorbed =
        _rigState.lastNoticeDisposition == RigExecNoticeDisposition::Patched ||
        _rigState.lastNoticeDisposition == RigExecNoticeDisposition::Edited;
    std::vector<SdfPath> paths;
    // A property resync -- a spec appearing or going away under a value, as
    // a first key or its undo does -- names its path like a value edit. A
    // read reaching a property that did not exist lists that path among its
    // hops too (RigExecRevisionLeafHops), so the path is all a consumer needs.
    bool covered = absorbed;
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!covered) {
            break;
        }
        covered = path.IsPropertyPath();
        paths.push_back(path);
    }
    // Changed info on a PRIM -- an `over` authored above a first value, or
    // metadata -- moves no attribute value: every field that could change
    // what a property composes to is reported as a resync instead.
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        if (!covered) {
            break;
        }
        if (path.IsPrimPath()) {
            continue;
        }
        covered = path.IsPropertyPath();
        paths.push_back(path);
    }
    if (!covered) {
        _valueEdits.clear();
        _valueEditsFloor = _stageEditSerial;
        return;
    }
    _NoteValueEdit(std::move(paths));
}

void
RigExecRigEvaluator::_NoteValueEdit(std::vector<SdfPath> paths)
{
    constexpr size_t kMaxValueEdits = 64;
    _ValueEdit edit;
    edit.serial = _stageEditSerial;
    edit.paths = std::move(paths);
    if (_valueEdits.size() == kMaxValueEdits) {
        _valueEditsFloor = _valueEdits.front().serial;
        _valueEdits.erase(_valueEdits.begin());
    }
    _valueEdits.push_back(std::move(edit));
}

bool
RigExecRigEvaluator::GetValueEditsSince(uint64_t serial,
                                        std::vector<SdfPath> *paths) const
{
    paths->clear();
    if (serial < _valueEditsFloor || serial > _stageEditSerial) {
        return false;
    }
    for (const _ValueEdit &edit : _valueEdits) {
        if (edit.serial > serial) {
            paths->insert(paths->end(), edit.paths.begin(), edit.paths.end());
        }
    }
    std::sort(paths->begin(), paths->end());
    paths->erase(std::unique(paths->begin(), paths->end()), paths->end());
    return true;
}

} // namespace rigExec
