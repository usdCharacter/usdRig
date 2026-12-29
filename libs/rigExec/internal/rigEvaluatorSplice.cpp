// Edits of blend shape movers' shapes taken up without a compile. A shape
// that appears, goes or changes is known to the compiled rig through its
// mover alone: the mover's binding, its part of the digest and what the
// program holds of it. When the notices name nothing else, and nothing else
// names the prims they do, the settle changes just those (bakedSplice.h).
// Any doubt is a compile's.

#include "rigExec/internal/rigEvaluatorInternal.h"
#include "rigExec/internal/rigEvaluatorSpliceDrives.h"

#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/bakedProgramCompare.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSplice.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/internal/movers/frameMeasure.h"
#include "rigExecBuiltins/builtins.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>

namespace rigExec {

using namespace evaluatorDetail;

namespace {

const TfToken _blendInputs(SchemaAttrText::rigExecBlendInputs);
const TfToken _samples(SchemaAttrText::rigExecSamples);
const TfToken _weight(SchemaAttrText::inputsWeight);
const TfToken _moves(SchemaAttrText::rigExecMoves);
const TfToken _poseInputs(SchemaAttrText::rigExecPoseInputs);
const TfToken _readPhase(RigExecReadPhaseMetadataName);
const TfToken _inputElement(RigExecInputElementMetadataName);
const TfToken _targetPaths("targetPaths");
// What a shape is made of, and what it may be sorted into.
const TfToken _blendInput(SchemaTypeName::RigExecBlendInput);
const TfToken _blendSample(SchemaTypeName::RigExecBlendSample);
const TfToken _blendShape("BlendShape");
const TfToken _scope("Scope");
const TfToken _pose(SchemaTypeName::RigExecPose);
const TfToken _poseInterpolator(SchemaTypeName::RigExecPoseInterpolator);
const std::array<TfToken, 7> _shapeTypes = {
    _blendInput, _blendSample,      _blendShape, _scope,
    _pose,       _poseInterpolator, TfToken()};

const bool _verifySplice = TfGetenvBool("RIGEXEC_VERIFY_COMPILE_SPLICE", false);

/// Whether \p path is at or under one of \p prims.
bool
_Under(const std::set<SdfPath> &prims, const SdfPath &path)
{
    return std::any_of(
        prims.begin(), prims.end(),
        [&path](const SdfPath &prim) { return path.HasPrefix(prim); });
}

/// The paths of some prims, to look for in the digest's text all at once.
class _PrimNames {
public:
    explicit _PrimNames(const std::set<SdfPath> &prims)
    {
        SdfPath common;
        for (const SdfPath &prim : prims) {
            common = common.IsEmpty() ? prim : common.GetCommonPrefix(prim);
            _paths.insert(prim.GetString());
        }
        _common = common.GetString();
    }

    /// Whether \p text spells one of them or a path under one.
    bool In(const std::string &text) const
    {
        for (size_t at = _paths.empty() ? std::string::npos
                                        : text.find(_common);
             at != std::string::npos; at = text.find(_common, at + 1)) {
            size_t end = at + _common.size();
            while (end < text.size() && _InPath(text[end]))
                ++end;
            for (std::string path = text.substr(at, end - at);
                 path.size() >= _common.size() && path.size() > 1;
                 path.resize(path.rfind('/')))
                if (_paths.count(path))
                    return true;
        }
        return false;
    }

private:
    static bool _InPath(char c)
    {
        return std::isalnum((unsigned char)c) || c == '_' || c == '/' ||
               (unsigned char)c >= 0x80;
    }
    std::set<std::string> _paths;
    std::string _common;
};

/// Whether the prims at and under \p prim now are parts of shapes and
/// nothing a compile looks for beside them.
bool
_OnlyShapes(const UsdPrim &prim)
{
    for (const UsdPrim &part : UsdPrimRange::AllPrims(prim)) {
        if (std::find(std::begin(_shapeTypes), std::end(_shapeTypes),
                      part.GetTypeName()) == std::end(_shapeTypes) ||
            !part.IsActive() || part.IsAbstract() || part.IsInstance() ||
            part.GetRelationship(_moves) || part.GetRelationship(_poseInputs))
            return false;
        // A pose stands in its interpolator, which nothing drives.
        const bool pose = part.GetTypeName() == _pose;
        if ((pose && part.GetParent().GetTypeName() != _poseInterpolator) ||
            ((pose || part.GetTypeName() == _poseInterpolator) &&
             !RigExecIsPlainDrive(part)))
            return false;
        for (const UsdProperty &property : part.GetAuthoredProperties())
            if (property.HasAuthoredMetadata(_readPhase) ||
                property.HasAuthoredMetadata(_inputElement))
                return false;
    }
    return true;
}

} // namespace

bool
RigExecRigEvaluator::_HoldForSplice(const UsdNotice::ObjectsChanged &notice,
                                    RigExecNoticeDisposition disposition)
{
    const auto refuse = [this]() {
        _ReleaseSplice();
        return false;
    };
    // The caller has marked the structure dirty for this notice already.
    if (!_bakedProgram || !_stage || !_rigState.Compiled() ||
        !_rigState.digestGate.valid || _programState.Stale() ||
        !_skippedOperations.empty() ||
        !notice.GetResolvedAssetPathsResyncedPaths().empty())
        return refuse();
    _PendingSplice pending = _pendingSplice;
    const auto property = [&](const SdfPath &path, bool targets) {
        if (_Under(pending.resynced, path))
            return true;
        if (const SdfPath drive = RigExecDriveOfProperty(_stage, path);
            !drive.IsEmpty()) {
            pending.drives.insert(drive);
            return true;
        }
        if (!targets)
            return false;
        const TfToken &name = path.GetNameToken();
        if (name == _blendInputs)
            pending.movers.insert(path.GetPrimPath());
        else if (name == _samples)
            pending.renewed.insert(path.GetPrimPath());
        else if (name == _weight && _stage->GetPrimAtPath(path.GetPrimPath()))
            // Its first or last spec in a layer: the shape is read anew, if
            // that is all it is.
            pending.resynced.insert(path.GetPrimPath());
        else
            return false;
        return true;
    };
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!path.IsPrimPath())
            continue;
        if (path == _rigPath || !path.HasPrefix(_rigPath))
            return refuse();
        pending.resynced.insert(path);
    }
    for (const SdfPath &path : notice.GetResyncedPaths())
        if (!path.IsPrimPath() && !property(path, true))
            return refuse();
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        const std::vector<TfToken> fields = notice.GetChangedFields(path);
        if (path.IsPrimPath()) {
            // What every ancestor of an edited spec reports.
            if (!fields.empty() && !_Under(pending.resynced, path))
                return refuse();
            continue;
        }
        const bool targets =
            !fields.empty() &&
            std::all_of(fields.begin(), fields.end(),
                        [](const TfToken &f) { return f == _targetPaths; });
        if (!property(path, targets))
            return refuse();
    }
    pending.any = true;
    pending.staleOwed =
        pending.staleOwed || disposition == RigExecNoticeDisposition::Stale;
    pending.bumpOwed = true;
    _pendingSplice = std::move(pending);
    return true;
}

void
RigExecRigEvaluator::_ReleaseSplice()
{
    if (!_pendingSplice.any)
        return;
    if (_pendingSplice.staleOwed)
        _programState.Transition(_ProgramState::Edge::NoticeStaled);
    if (_bakedProgram && _pendingSplice.bumpOwed)
        _bakedProgram->BumpProgramStamp();
    _pendingSplice = _PendingSplice();
}

bool
RigExecRigEvaluator::_SpliceCompiledRig()
{
    if (!_pendingSplice.any)
        return false;
    RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice", "compile");
    _DigestGate &gate = _rigState.digestGate;
    if (!_bakedProgram || !gate.valid || _programState.Stale())
        return false;
    RigExecBakedProgramImpl &B = *_bakedProgram->_impl;
    // Nothing but shapes there now, and nothing else that knew them. What
    // they are connected to they may read plainly.
    std::set<SdfPath> resynced;
    std::map<SdfPath, std::string> connected = gate.connected;
    // One turned off over the layer that has it is as gone as one deleted.
    const auto there = [this](const SdfPath &prim) {
        const UsdPrim now = _stage->GetPrimAtPath(prim);
        return now && now.IsActive() ? now : UsdPrim();
    };
    for (const SdfPath &prim : _pendingSplice.resynced) {
        if (_Under(resynced, prim))
            continue;
        resynced.insert(prim);
        const UsdPrim now = there(prim);
        if (now && !_OnlyShapes(now))
            return false;
        connected.erase(connected.lower_bound(prim),
                        std::find_if(connected.lower_bound(prim),
                                     connected.end(), [&prim](const auto &at) {
                                         return !at.first.HasPrefix(prim);
                                     }));
    }
    _DriveSplice drives;
    if (!_GatherDrives(resynced, &drives))
        return false;
    for (const SdfPath &prim : resynced)
        if (RigExecBakedReadBesideShapes(B, prim, resynced, drives.weights))
            return false;
    const _PrimNames names(resynced);
    if (std::any_of(
            std::begin(gate.text), std::end(gate.text),
            [&names](const std::string &text) { return names.In(text); }))
        return false;
    // What is connected to one of them says of it what it said.
    for (const auto &[path, text] : connected) {
        if (!names.In(text))
            continue;
        const auto now = _DigestConnectedInputs(
            _stage->GetPrimAtPath(path.GetPrimPath()), nullptr);
        const auto found = now.find(path);
        if (found == now.end() || found->second != text)
            return false;
    }
    for (const SdfPath &prim : resynced)
        for (auto &[path, text] :
             _DigestConnectedInputs(there(prim), nullptr)) {
            if (!path.HasPrefix(prim) || _ReadsPropertyChain(path))
                return false;
            connected[path] = std::move(text);
        }
    // Whose digest wrote about one of them, by any road.
    std::vector<size_t> blocks;
    for (size_t i = 0; i < gate.blends.size(); ++i) {
        const auto touches = [&]() {
            if (_pendingSplice.movers.count(gate.blends[i].mover))
                return true;
            const _CertainFootprint &wrote =
                gate.certain[_DigestSegmentCount + i];
            for (const auto &[key, targets] : wrote.targets) {
                if (_pendingSplice.renewed.count(key.prim) ||
                    _Under(resynced, key.prim))
                    return true;
                for (const SdfPath &target : targets.targets)
                    if (_Under(resynced, target))
                        return true;
            }
            for (const auto &[path, type] : wrote.sampleCountReads)
                if (_Under(resynced, path))
                    return true;
            return false;
        };
        if (touches())
            blocks.push_back(i);
    }
    for (const SdfPath &mover : _pendingSplice.movers)
        if (std::none_of(blocks.begin(), blocks.end(), [&](size_t i) {
                return gate.blends[i].mover == mover;
            }))
            return false;
    std::vector<RigExecBakedBlendSplice> splices;
    std::vector<_GraphRevision *> revisions;
    for (const size_t i : blocks) {
        const SdfPath &path = gate.blends[i].mover;
        const UsdPrim mover = _stage->GetPrimAtPath(path);
        const RigExecMoverHandler *handler =
            mover ? RigExecFindMoverHandler(mover.GetTypeName()) : nullptr;
        if (!handler || !handler->validate)
            return false;
        SdfPathVector targets;
        std::string error;
        std::vector<std::string> notes;
        // What a compile would refuse or remark on, it is to say itself.
        if (!RigExecMoverTargets(mover, &targets) ||
            !handler->validate({_stage, mover, targets, handler, &notes},
                               &error) ||
            !notes.empty())
            return false;
        size_t found = 0;
        for (auto &[target, chain] : _graphChains)
            for (_GraphRevision &revision : chain) {
                if (revision.moverPath != path)
                    continue;
                ++found;
                RigExecBakedBlendSplice splice;
                splice.binding =
                    RigExecResolveRevisionBinding(mover, target, {});
                for (auto &[input, samples] : splice.binding.blendSamples)
                    for (RigExecBlendSampleBinding &sample : samples) {
                        // A sample measured on what another chain moves is
                        // bound to a place in it.
                        if (_graphChains.count(sample.points))
                            return false;
                        sample.phase = RigExecReadPhase();
                        if (_Under(resynced, sample.sample) ||
                            _Under(resynced, sample.points) ||
                            _Under(resynced, sample.blendShape))
                            splice.renewed.insert(input);
                    }
                for (const SdfPath &input : splice.binding.blendInputs)
                    if (!input.HasPrefix(_rigPath))
                        return false;
                for (const SdfPath &input : splice.binding.blendInputs)
                    if (_Under(resynced, input) ||
                        _pendingSplice.renewed.count(input))
                        splice.renewed.insert(input);
                RigExecRevisionBinding before = revision.binding;
                before.blendInputs = splice.binding.blendInputs;
                before.blendSamples = splice.binding.blendSamples;
                if (!(before == splice.binding))
                    return false;
                for (size_t c = 0; c < B.chains.size(); ++c)
                    for (size_t r = 0; B.chains[c].target == target &&
                                       r < B.chains[c].revisions.size();
                         ++r)
                        if (B.chains[c].revisions[r].moverPath == path) {
                            splice.chain = int(c);
                            splice.revision = int(r);
                        }
                splices.push_back(std::move(splice));
                revisions.push_back(&revision);
            }
        if (!found)
            return false;
    }
    bool touched = false;
    std::string why;
    {
        RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice.Program",
                                  "compile");
        // The poses first: the shapes they drive read them.
        if (!_SpliceDrives(&drives, &touched) ||
            !RigExecBakedSpliceBlends(&B, splices, &touched, &why)) {
            // Half an edit: the program is good for nothing but replacing.
            if (touched)
                _pendingSplice.staleOwed = true;
            return false;
        }
    }
    for (size_t i = 0; i < splices.size(); ++i)
        revisions[i]->binding = std::move(splices[i].binding);
    {
        RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice.Digest", "compile");
        for (const size_t i : blocks) {
            _BlendBlock &block = gate.blends[i];
            _DigestFootprint wrote;
            const std::string hash =
                _ComputeStructureDigest(0, &wrote, block.mover);
            // The movers' segment is the last.
            gate.text[_DigestSegmentCount - 1].replace(block.at, hash.size(),
                                                       hash);
            gate.Cover(wrote);
            gate.certain[_DigestSegmentCount + i] = std::move(wrote.certain);
        }
        if (!drives.splices.empty()) {
            _DigestFootprint wrote;
            const std::string hash =
                _ComputeStructureDigest(0, &wrote, SdfPath(), true);
            gate.text[0].replace(gate.drivesAt, hash.size(), hash);
            gate.Cover(wrote);
            gate.certain.back() = std::move(wrote.certain);
        }
        const std::string hash = _HashConnectedInputs(connected);
        gate.text[0].replace(gate.connectedAt, hash.size(), hash);
        gate.connected = std::move(connected);
        _structureDigest = _JoinStructureDigest(gate.text);
    }
    _splicedNotes.insert(_splicedNotes.end(), drives.notes.begin(),
                         drives.notes.end());
    _pendingSplice = _PendingSplice();
    ++_bakedProgramSplices;
    _spliceUnverified = _verifySplice;
    return true;
}

bool
RigExecRigEvaluator::TakeUpEdits()
{
    if (!_rigState.Compiled())
        return false;
    if (_rigState.StructureDirty()) {
        if (!_SpliceCompiledRig()) {
            _ReleaseSplice();
            return false;
        }
        _rigState.Transition(_CompiledRigState::Edge::Settled);
    }
    return _bakedProgram && !_programState.Stale();
}

bool
RigExecRigEvaluator::_ReadsPropertyChain(const SdfPath &input) const
{
    SdfPathVector walked{input};
    for (;;) {
        if (_propertyChains.count(walked.back()))
            return true;
        const SdfPathVector sources =
            _AuthoredConnections(_stage->GetAttributeAtPath(walked.back()));
        if (std::any_of(sources.begin(), sources.end(),
                        [this](const SdfPath &source) {
                            return _propertyChains.count(source) > 0;
                        }))
            return true;
        if (sources.size() != 1 ||
            std::find(walked.begin(), walked.end(), sources[0]) != walked.end())
            return false;
        walked.push_back(sources[0]);
    }
}

void
RigExecRigEvaluator::_VerifySplice(UsdTimeCode time, const RigExecRigPose &pose)
{
    _spliceUnverified = false;
    RigExecRigEvaluator fresh(_stage, _rigPath);
    std::string differs;
    if (!fresh.Compile(nullptr) || !fresh._bakedProgram)
        differs = "a compile of the stage fails\n";
    // Run as this one was: a run settles which leaves vary.
    RigExecRigPose reference = fresh.Evaluate(time);
    if (fresh._structureDigest != _structureDigest)
        differs += "the digest differs\n";
    const auto same = [](const auto &a, const auto &b) {
        return a.first == b.first &&
               std::equal(a.second.begin(), a.second.end(), b.second.begin(),
                          b.second.end(),
                          [](const _GraphRevision &x, const _GraphRevision &y) {
                              return x.moverPath == y.moverPath &&
                                     x.op == y.op && x.binding == y.binding;
                          });
    };
    if (_poseWeightProperties != fresh._poseWeightProperties)
        differs += "the pose weights differ\n";
    if (!std::equal(_graphChains.begin(), _graphChains.end(),
                    fresh._graphChains.begin(), fresh._graphChains.end(), same))
        differs += "the graph's bindings differ\n";
    // A program built under a drag pins what the drag leaves alone.
    if (fresh._bakedProgram && _interactiveOverrides.empty() &&
        _upstreamAdmitted.empty()) {
        differs += RigExecBakedProgramDifference(*_bakedProgram->_impl,
                                                 *fresh._bakedProgram->_impl);
        // What a generation reports of its own work differs.
        RigExecRigPose ours = pose, compared;
        ours.diagnostics.clear();
        reference.diagnostics.clear();
        RigExecComparePoses(reference, ours, &compared);
        for (const std::string &line : compared.diagnostics)
            differs += line + '\n';
    }
    if (differs.empty())
        return;
    const std::string message = "RIGEXEC_VERIFY_COMPILE_SPLICE: the spliced "
                                "rig <" +
                                _rigPath.GetString() +
                                "> is not the one a compile makes:\n" + differs;
    // A fatal error's text does not always reach a Windows test's output.
    std::fputs(message.c_str(), stderr);
    std::fflush(stderr);
    TF_FATAL_ERROR("%s", message.c_str());
}

} // namespace rigExec
