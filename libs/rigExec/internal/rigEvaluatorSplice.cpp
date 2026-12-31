// Edits of blend shape movers' shapes taken up without a compile. A shape
// that appears, goes or changes is known to the compiled rig through its
// mover alone: the mover's binding, its part of the digest and what the
// program holds of it. When the notices name nothing else, and nothing else
// names the prims they do, the settle changes just those (bakedSplice.h).
// So with a combination, a shape whose weight a chain of float math movers
// makes (rigEvaluatorSpliceChains.cpp). Any doubt is a compile's.

#include "rigExec/internal/rigEvaluatorInternal.h"
#include "rigExec/internal/rigEvaluatorSpliceDrives.h"

#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/bakedProgramCompare.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedSplice.h"
#include "rigExec/internal/rigEvaluatorSpliceChains.h"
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
#include <functional>
#include <unordered_map>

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
const TfToken _default("default");
const TfToken _floatMath(SchemaTypeName::RigExecFloatMathMover);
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
    bool In(std::string_view text) const
    {
        // A few are looked for one by one: what they have in common may well
        // be what every path of the rig has.
        if (_paths.size() <= 8) {
            for (const std::string &path : _paths)
                for (size_t at = text.find(path); at != std::string::npos;
                     at = text.find(path, at + 1)) {
                    const size_t end = at + path.size();
                    if (end == text.size() || text[end] == '/' ||
                        !_InPath(text[end]))
                        return true;
                }
            return false;
        }
        for (size_t at = _paths.empty() ? std::string::npos
                                        : text.find(_common);
             at != std::string::npos; at = text.find(_common, at + 1)) {
            size_t end = at + _common.size();
            while (end < text.size() && _InPath(text[end]))
                ++end;
            for (std::string path(text.substr(at, end - at));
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

/// Sorts \p prims as a walk of \p stage meets them.
void
_SortPreorder(const UsdStageRefPtr &stage, SdfPathVector *prims)
{
    // Where each stands among its siblings, for the parents of these alone.
    std::map<SdfPath, std::unordered_map<SdfPath, size_t, SdfPath::Hash>>
        places;
    const auto place = [&](const SdfPath &prim) {
        const auto [found, made] = places.try_emplace(prim.GetParentPath());
        if (made)
            if (const UsdPrim parent = stage->GetPrimAtPath(found->first))
                for (const UsdPrim &child : parent.GetAllChildren())
                    found->second.emplace(child.GetPath(),
                                          found->second.size());
        const auto at = found->second.find(prim);
        return at == found->second.end() ? found->second.size() : at->second;
    };
    std::vector<std::pair<std::vector<size_t>, SdfPath>> order;
    for (const SdfPath &prim : *prims) {
        std::vector<size_t> way;
        for (const SdfPath &above : prim.GetPrefixes())
            way.push_back(place(above));
        order.emplace_back(std::move(way), prim);
    }
    std::sort(order.begin(), order.end());
    for (size_t i = 0; i < order.size(); ++i)
        (*prims)[i] = std::move(order[i].second);
}

/// Whether the prims at and under \p prim now are parts of shapes, or
/// float math movers, listed in \p movers, and nothing a compile looks for
/// beside them.
bool
_OnlyShapes(const UsdPrim &prim, std::vector<UsdPrim> *movers)
{
    for (const UsdPrim &part : UsdPrimRange::AllPrims(prim)) {
        const bool mover = part.GetTypeName() == _floatMath;
        if ((!mover &&
             std::find(std::begin(_shapeTypes), std::end(_shapeTypes),
                       part.GetTypeName()) == std::end(_shapeTypes)) ||
            !part.IsActive() || part.IsAbstract() || part.IsInstance() ||
            bool(part.GetRelationship(_moves)) != mover ||
            part.GetRelationship(_poseInputs))
            return false;
        if (mover) {
            // What it authors is its chain's to judge.
            movers->push_back(part);
            continue;
        }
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

/// Whether \p input reads, through its connections, what one of \p chains
/// writes.
template <class Chains>
bool
_ReadsChain(const UsdStageRefPtr &stage, const SdfPath &input,
            const Chains &chains)
{
    SdfPathVector walked{input};
    for (;;) {
        if (chains.count(walked.back()))
            return true;
        const SdfPathVector sources =
            _AuthoredConnections(stage->GetAttributeAtPath(walked.back()));
        if (std::any_of(sources.begin(), sources.end(),
                        [&chains](const SdfPath &source) {
                            return chains.count(source) > 0;
                        }))
            return true;
        if (sources.size() != 1 ||
            std::find(walked.begin(), walked.end(), sources[0]) != walked.end())
            return false;
        walked.push_back(sources[0]);
    }
}

} // namespace

bool
RigExecRigEvaluator::_HoldForSplice(const UsdNotice::ObjectsChanged &notice,
                                    RigExecNoticeDisposition disposition)
{
    const auto refuse = [this](const char *why) {
        _spliceRefusal = why;
        _ReleaseSplice();
        return false;
    };
    // The caller has marked the structure dirty for this notice already.
    if (!_bakedProgram || !_stage || !_rigState.Compiled() ||
        !_rigState.digestGate.valid || _programState.Stale() ||
        !_skippedOperations.empty() ||
        !notice.GetResolvedAssetPathsResyncedPaths().empty())
        return refuse("no program to edit, or one that is stale already");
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
        else if (_propertyChainMoverInputs.count(path.GetPrimPath()))
            // A chain's mover that gained or lost a property is read anew
            // with its chain, which judges what it has now.
            pending.resynced.insert(path.GetPrimPath());
        else
            return false;
        return true;
    };
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        if (!path.IsPrimPath())
            continue;
        if (path == _rigPath || !path.HasPrefix(_rigPath))
            return refuse("a prim outside the rig changed");
        pending.resynced.insert(path);
    }
    for (const SdfPath &path : notice.GetResyncedPaths())
        if (!path.IsPrimPath() && !property(path, true))
            return refuse("a property came or went that is no shape's");
    // Values alone are no edit to hold: they go the way values go.
    bool more = !notice.GetResyncedPaths().empty();
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        const std::vector<TfToken> fields = notice.GetChangedFields(path);
        if (path.IsPrimPath()) {
            // What every ancestor of an edited spec reports.
            if (!fields.empty() && !_Under(pending.resynced, path))
                return refuse("a prim's own fields changed");
            continue;
        }
        const bool targets =
            !fields.empty() &&
            std::all_of(fields.begin(), fields.end(),
                        [](const TfToken &f) { return f == _targetPaths; });
        // A shape's weight set with the rest, as a combination sets it: a
        // notice held back moves no value, so the shape is read anew.
        const UsdPrim shape = _stage->GetPrimAtPath(path.GetPrimPath());
        if (path.GetNameToken() == _weight && shape &&
            shape.GetTypeName() == _blendInput && fields.size() == 1 &&
            fields[0] == _default) {
            pending.renewed.insert(path.GetPrimPath());
            pending.weighed.insert(path.GetPrimPath());
        } else if (!property(path, targets)) {
            return refuse("a property changed that is no shape's");
        } else {
            more = true;
        }
    }
    if (!more)
        return refuse("a property changed that is no shape's");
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
    _spliceRefusal.clear();
    RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice", "compile");
    _DigestGate &gate = _rigState.digestGate;
    if (!_bakedProgram || !gate.valid || _programState.Stale()) {
        _spliceRefusal = "no program to edit, or one that is stale already";
        return false;
    }
    RigExecBakedProgramImpl &B = *_bakedProgram->_impl;
    const auto refuse = [this](const char *why) {
        _spliceRefusal = why;
        return false;
    };
    // The chains that go whatever comes: what the program holds for them
    // alone is no one else's read.
    const std::set<SdfPath> reached =
        _ChainsReached(_pendingSplice.resynced, _pendingSplice.weighed);
    std::vector<UsdPrim> movers;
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
        if (now && !_OnlyShapes(now, &movers))
            return refuse("more than shapes and float math movers changed");
        connected.erase(connected.lower_bound(prim),
                        std::find_if(connected.lower_bound(prim),
                                     connected.end(), [&prim](const auto &at) {
                                         return !at.first.HasPrefix(prim);
                                     }));
    }
    _DriveSplice drives;
    if (!_GatherDrives(resynced, &drives))
        return refuse("a pose or its interpolator changed beyond what is "
                      "taken in place");
    for (const SdfPath &prim : resynced)
        if (RigExecBakedReadBesideShapes(B, prim, resynced, drives.weights,
                                         reached))
            return refuse("the program reads more of a changed prim than "
                          "its shapes and chains");
    _ChainSplice chains;
    if (!reached.empty() || !movers.empty()) {
        RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice.Chains", "compile");
        if (!B.editRoom)
            return refuse("the program keeps no room for chains");
        if (const char *why =
                _PlanChainSplice(resynced, reached, movers, &chains))
            return refuse(why);
        if (!RigExecBakedChainsFit(B, chains.gone, chains.made))
            return refuse("the program's room does not fit the chains");
        for (const auto *set : {&chains.out, &chains.in})
            for (const SdfPath &mover : *set)
                connected.erase(
                    connected.lower_bound(mover),
                    std::find_if(connected.lower_bound(mover), connected.end(),
                                 [&mover](const auto &at) {
                                     return !at.first.HasPrefix(mover);
                                 }));
    }
    const std::map<SdfPath, std::vector<_PropertyRevision>> &chainsThen =
        chains.any ? chains.chains : _propertyChains;
    const _PrimNames names(resynced);
    // The chains reached are written anew, so what they say of the prims
    // does not count.
    const std::string &moversText = gate.text[_DigestSegmentCount - 1];
    const auto inMovers = [&](const _PrimNames &sought) {
        if (!chains.any)
            return sought.In(moversText);
        for (const auto &[from, size] : chains.kept)
            if (sought.In(std::string_view(moversText).substr(from, size)))
                return true;
        return false;
    };
    const bool mayName =
        std::any_of(resynced.begin(), resynced.end(), [&](const SdfPath &prim) {
            return gate.MaySpell(prim.GetString());
        });
    for (size_t i = 0;
         (mayName || _verifySplice) && i + 1 < _DigestSegmentCount; ++i)
        if (names.In(gate.text[i])) {
            TF_VERIFY(mayName, "the digest's index lacks a path its text has");
            return refuse("the digest names a changed prim");
        }
    if ((mayName || _verifySplice) && inMovers(names)) {
        TF_VERIFY(mayName, "the digest's index lacks a path its text has");
        return refuse("the digest names a changed prim");
    }
    // What is connected to one of them says of it what it said.
    for (const auto &[path, text] : connected) {
        if (!names.In(text))
            continue;
        const auto now = _DigestConnectedInputs(
            _stage->GetPrimAtPath(path.GetPrimPath()), nullptr);
        const auto found = now.find(path);
        if (found == now.end() || found->second != text)
            return refuse("an input is connected to a changed prim");
    }
    // No one else may read a weight a chain comes to write or stops
    // writing: that read is bound to the chain, or to none.
    if (chains.any) {
        const _PrimNames weighed(chains.shapes);
        if (inMovers(weighed) || std::any_of(connected.begin(), connected.end(),
                                             [&weighed](const auto &at) {
                                                 return weighed.In(at.second);
                                             }))
            return refuse("another input reads a weight a chain changes");
    }
    for (const SdfPath &prim : resynced)
        for (auto &[path, text] :
             _DigestConnectedInputs(there(prim), nullptr)) {
            if (chains.in.count(path.GetPrimPath()))
                continue;
            if (!path.HasPrefix(prim) || _ReadsChain(_stage, path, chainsThen))
                return refuse("a changed shape reads a property chain");
            connected[path] = std::move(text);
        }
    for (auto &[path, text] : chains.connected)
        connected[path] = std::move(text);
    std::set<SdfPath> renewed = _pendingSplice.renewed;
    renewed.insert(chains.shapes.begin(), chains.shapes.end());
    // Whose digest wrote about one of them, by any road.
    const auto wroteOf = [&](const _CertainFootprint &wrote) {
        for (const auto &[key, targets] : wrote.targets) {
            if (renewed.count(key.prim) || _Under(resynced, key.prim))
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
    // Whether nothing a shape's digest part tells of changed.
    const auto shapeStands = [&](const SdfPath &shape,
                                 const _DigestPart &part) {
        return !renewed.count(shape) && !_Under(resynced, shape) &&
               !wroteOf(part.certain);
    };
    std::vector<size_t> blocks;
    for (size_t i = 0; i < gate.blends.size(); ++i) {
        if (_pendingSplice.movers.count(gate.blends[i].mover) ||
            wroteOf(gate.certain[_DigestSegmentCount + i]))
            blocks.push_back(i);
    }
    for (const SdfPath &mover : _pendingSplice.movers)
        if (std::none_of(blocks.begin(), blocks.end(), [&](size_t i) {
                return gate.blends[i].mover == mover;
            }))
            return refuse("a mover whose shapes changed is none the digest "
                          "knows");
    std::vector<RigExecBakedBlendSplice> splices;
    std::vector<_GraphRevision *> revisions;
    for (const size_t i : blocks) {
        const SdfPath &path = gate.blends[i].mover;
        const UsdPrim mover = _stage->GetPrimAtPath(path);
        const RigExecMoverHandler *handler =
            mover ? RigExecFindMoverHandler(mover.GetTypeName()) : nullptr;
        if (!handler || !handler->validate)
            return refuse("a mover has no shapes to judge");
        _BlendBlock &block = gate.blends[i];
        const std::function<bool(const SdfPath &)> settled =
            [&](const SdfPath &shape) {
                const auto part = block.parts.find(shape);
                return part != block.parts.end() &&
                       shapeStands(shape, *part->second);
            };
        SdfPathVector targets;
        std::string error;
        std::vector<std::string> notes;
        // What a compile would refuse or remark on, it is to say itself.
        if (!RigExecMoverTargets(mover, &targets) ||
            !handler->validate({_stage, mover, targets, handler, &notes,
                                block.judged ? &settled : nullptr},
                               &error) ||
            !notes.empty())
            return refuse("a compile has something to say of a mover");
        block.judged = true;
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
                            return refuse("a sample is measured on what a "
                                          "mover moves");
                        sample.phase = RigExecReadPhase();
                        if (_Under(resynced, sample.sample) ||
                            _Under(resynced, sample.points) ||
                            _Under(resynced, sample.blendShape))
                            splice.renewed.insert(input);
                    }
                for (const SdfPath &input : splice.binding.blendInputs)
                    if (!input.HasPrefix(_rigPath))
                        return refuse("a shape is outside the rig");
                for (const SdfPath &input : splice.binding.blendInputs)
                    if (_Under(resynced, input) || renewed.count(input))
                        splice.renewed.insert(input);
                RigExecRevisionBinding before = revision.binding;
                before.blendInputs = splice.binding.blendInputs;
                before.blendSamples = splice.binding.blendSamples;
                if (!(before == splice.binding))
                    return refuse("more of a mover changed than its shapes");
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
            return refuse("a mover whose shapes changed moves nothing");
    }
    bool touched = false;
    std::string why;
    {
        RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice.Program",
                                  "compile");
        // The poses first: the shapes they drive read them. Then the
        // chains: a shape's weight is read from the one that makes it.
        // Last, whether all that reads one reads it so.
        const auto spliceChains = [&]() {
            if (!chains.any)
                return true;
            touched = true;
            return RigExecBakedSpliceChains(&B, chains.gone, chains.made, &why);
        };
        if (!_SpliceDrives(&drives, &touched) || !spliceChains() ||
            !RigExecBakedSpliceBlends(&B, splices, &touched, &why) ||
            (chains.any &&
             !RigExecBakedChainReadersSettled(&B, chains.targets, &why))) {
            // Half an edit: the program is good for nothing but replacing.
            if (touched)
                _pendingSplice.staleOwed = true;
            _spliceRefusal =
                why.empty() ? "the program took only part of the edit" : why;
            return false;
        }
    }
    for (size_t i = 0; i < splices.size(); ++i)
        revisions[i]->binding = std::move(splices[i].binding);
    {
        RIGEXEC_PROFILE_SCOPE_CAT(_profiler, "Settle.Splice.Digest", "compile");
        if (chains.any)
            _CommitChainSplice(&chains);
        for (const size_t i : blocks) {
            _BlendBlock &block = gate.blends[i];
            _DigestFootprint wrote;
            const _DigestKept kept{&block.parts, shapeStands};
            const std::string hash =
                _ComputeStructureDigest(0, &wrote, block.mover, false, &kept);
            // The movers' segment is the last.
            gate.text[_DigestSegmentCount - 1].replace(block.at, hash.size(),
                                                       hash);
            gate.Cover(wrote);
            gate.certain[_DigestSegmentCount + i] = std::move(wrote.certain);
            block.parts = std::move(wrote.parts);
        }
        if (!drives.splices.empty()) {
            _DigestFootprint wrote;
            const auto changed = [&](const SdfPath &path) {
                return std::any_of(
                    drives.splices.begin(), drives.splices.end(),
                    [&path](const RigExecBakedDriveSplice &splice) {
                        return splice.path == path;
                    });
            };
            _DigestKept kept{&gate.driveParts,
                             [&](const SdfPath &path, const _DigestPart &) {
                                 return !changed(path);
                             }};
            for (const auto &[path, part] : gate.driveParts)
                if (!changed(path))
                    kept.order.push_back(path);
            for (const RigExecBakedDriveSplice &splice : drives.splices)
                if (there(splice.path))
                    kept.order.push_back(splice.path);
            _SortPreorder(_stage, &kept.order);
            const std::string hash =
                _ComputeStructureDigest(0, &wrote, SdfPath(), true, &kept);
            gate.text[0].replace(gate.drivesAt, hash.size(), hash);
            gate.Cover(wrote);
            gate.certain[gate.drivesCertain] = std::move(wrote.certain);
            gate.driveParts = std::move(wrote.parts);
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
    const _Entry entry(this);
    if (entry.refused)
        return false;
    if (!_rigState.Compiled())
        return false;
    if (_rigState.StructureDirty()) {
        if (!_SpliceCompiledRig()) {
            _ReleaseSplice();
            return false;
        }
        _rigState.Transition(_CompiledRigState::Edge::Settled);
        _PlaceHeldEdits();
    }
    return _bakedProgram && !_programState.Stale();
}

bool
RigExecRigEvaluator::_ReadsPropertyChain(const SdfPath &input) const
{
    return _ReadsChain(_stage, input, _propertyChains);
}

void
RigExecRigEvaluator::_VerifySplice(UsdTimeCode time, const RigExecRigPose &pose)
{
    _spliceUnverified = false;
    RigExecRigEvaluator fresh(_stage, _rigPath);
    // A wire writes the groups beside its own only with room.
    fresh.SetEditRoom(_editRoom);
    fresh.SetHeldEdits(_heldEdits);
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
    // The property chains and the movers, as a compile lists them.
    if (!std::equal(_propertyChains.begin(), _propertyChains.end(),
                    fresh._propertyChains.begin(), fresh._propertyChains.end(),
                    [](const auto &a, const auto &b) {
                        return a.first == b.first &&
                               std::equal(
                                   a.second.begin(), a.second.end(),
                                   b.second.begin(), b.second.end(),
                                   [](const _PropertyRevision &x,
                                      const _PropertyRevision &y) {
                                       return x.moverPath == y.moverPath &&
                                              x.schemaType == y.schemaType;
                                   });
                    }) ||
        _propertyChainOrder != fresh._propertyChainOrder ||
        _propertyChainInputs != fresh._propertyChainInputs ||
        _propertyChainMoverInputs != fresh._propertyChainMoverInputs ||
        _phasedConnections.size() != fresh._phasedConnections.size())
        differs += "the property chains differ\n";
    if (!std::equal(
            _movers.begin(), _movers.end(), fresh._movers.begin(),
            fresh._movers.end(),
            [](const RigExecMoverRecord &a, const RigExecMoverRecord &b) {
                return a.moverPath == b.moverPath &&
                       a.schemaType == b.schemaType && a.handler == b.handler &&
                       a.targets == b.targets && a.ordinal == b.ordinal &&
                       a.enabledFallback == b.enabledFallback;
            }))
        differs += "the movers differ\n";
    // Where the digest holds what, for the next splice to go by.
    {
        const _DigestGate &ours = _rigState.digestGate;
        const _DigestGate &theirs = fresh._rigState.digestGate;
        const auto placed = [](const auto &a, const auto &b) {
            return a.mover == b.mover && a.at == b.at;
        };
        const auto sameParts = [](const _DigestParts &a,
                                  const _DigestParts &b) {
            return std::equal(
                a.begin(), a.end(), b.begin(), b.end(),
                [](const auto &x, const auto &y) {
                    const _CertainFootprint &p = x.second->certain;
                    const _CertainFootprint &q = y.second->certain;
                    return x.first == y.first &&
                           x.second->hash == y.second->hash &&
                           p.targets.size() == q.targets.size() &&
                           p.valueReads == q.valueReads &&
                           p.sampleCountReads == q.sampleCountReads &&
                           p.pointCounts == q.pointCounts;
                });
        };
        if (!std::equal(std::begin(ours.text), std::end(ours.text),
                        std::begin(theirs.text), std::end(theirs.text)) ||
            !std::equal(ours.movers.begin(), ours.movers.end(),
                        theirs.movers.begin(), theirs.movers.end(), placed) ||
            !std::equal(ours.blends.begin(), ours.blends.end(),
                        theirs.blends.begin(), theirs.blends.end(),
                        [&](const _BlendBlock &a, const _BlendBlock &b) {
                            return placed(a, b) && sameParts(a.parts, b.parts);
                        }) ||
            !sameParts(ours.driveParts, theirs.driveParts) ||
            ours.connected != theirs.connected ||
            ours.connectedAt != theirs.connectedAt ||
            ours.chainCertain.size() != theirs.chainCertain.size() ||
            !std::equal(ours.chainCertain.begin(), ours.chainCertain.end(),
                        theirs.chainCertain.begin(),
                        [](const auto &a, const auto &b) {
                            return a.first == b.first &&
                                   a.second.valueReads == b.second.valueReads &&
                                   a.second.sampleCountReads ==
                                       b.second.sampleCountReads &&
                                   a.second.pointCounts == b.second.pointCounts;
                        }))
            differs += "the digest's parts differ\n";
    }
    // A program built under a drag pins what the drag leaves alone.
    if (fresh._bakedProgram && _interactiveOverrides.empty() &&
        _upstreamAdmitted.empty()) {
        // A promoted avar keeps the facts of the constant it was built
        // with; the poses below are held against the compile's all the same.
        const RigExecBakedProgramImpl &program = *_bakedProgram->_impl;
        std::vector<SdfPath> promoted;
        for (const size_t binding : program.promotedAvars)
            promoted.push_back(
                program.avarConstantBindings[binding].input.head.GetPath());
        differs += RigExecBakedDifferenceBeyondPromotedAvars(
            RigExecBakedProgramDifference(program, *fresh._bakedProgram->_impl),
            promoted);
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
