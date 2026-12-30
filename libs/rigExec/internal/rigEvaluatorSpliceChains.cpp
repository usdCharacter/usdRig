// Combinations taken up without a compile: a shape whose weight a chain of
// float math movers makes out of other shapes' weights, as it is made,
// changed or taken away. The settle (rigEvaluatorSplice.cpp) asks here which
// chains an edit reaches and what they come to, and has the program, the
// digest and the evaluator's own tables hold just that (bakedSpliceChains.h).
// A chain that reads or writes anything else is a compile's.

#include "rigExec/internal/rigEvaluatorSpliceChains.h"

#include "rigExec/api/gfPropertyMath.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/internal/movers/frameMeasure.h"
#include "rigExec/internal/rigEvaluatorPropertyBindings.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <array>
#include <functional>

namespace rigExec {

using namespace evaluatorDetail;

namespace {

const TfToken _floatMath(SchemaTypeName::RigExecFloatMathMover);
const TfToken _blendInput(SchemaTypeName::RigExecBlendInput);
const TfToken _weight(SchemaAttrText::inputsWeight);
const TfToken _moves(SchemaAttrText::rigExecMoves);
const TfToken _operation(SchemaAttrText::rigExecOperation);
const TfToken _value(SchemaAttrText::inputsValue);
const TfToken _min(SchemaAttrText::inputsMin);
const TfToken _max(SchemaAttrText::inputsMax);
const TfToken _defaultWeight(SchemaAttrText::inputsDefaultWeight);
const TfToken _enabled(SchemaAttrText::inputsEnabled);
const TfToken _readPhase(RigExecReadPhaseMetadataName);
const TfToken _inputElement(RigExecInputElementMetadataName);
// All a mover of a combination authors: anything else, a compile reads.
const std::array<TfToken, 7> _moverProperties = {
    _moves, _operation, _value, _min, _max, _defaultWeight, _enabled};

bool
_Under(const std::set<SdfPath> &prims, const SdfPath &path)
{
    return std::any_of(
        prims.begin(), prims.end(),
        [&path](const SdfPath &prim) { return path.HasPrefix(prim); });
}

/// Every property a mover's operands lead to, hop by hop.
void
_OperandSources(const UsdPrim &mover, std::set<SdfPath> *sources)
{
    if (!mover)
        return;
    for (const TfToken &name : {_value, _min, _max}) {
        UsdAttribute input = mover.GetAttribute(name);
        while (input) {
            const SdfPathVector hop = _AuthoredConnections(input);
            bool further = hop.size() == 1;
            for (const SdfPath &source : hop)
                further = sources->insert(source).second && further;
            input = further ? mover.GetStage()->GetAttributeAtPath(hop[0])
                            : UsdAttribute();
        }
    }
}

} // namespace

std::set<SdfPath>
RigExecRigEvaluator::_ChainsReached(const std::set<SdfPath> &resynced,
                                    const std::set<SdfPath> &weighed) const
{
    std::set<SdfPath> targets;
    for (const auto &[target, revisions] : _propertyChains) {
        const SdfPath prim = target.GetPrimPath();
        if (weighed.count(prim) || _Under(resynced, prim) ||
            std::any_of(revisions.begin(), revisions.end(),
                        [&resynced](const _PropertyRevision &revision) {
                            return _Under(resynced, revision.moverPath);
                        }))
            targets.insert(target);
    }
    return targets;
}

const char *
RigExecRigEvaluator::_RefuseChainMover(const UsdPrim &mover,
                                       const SdfPath &target) const
{
    const RigExecMoverHandler *handler =
        mover ? RigExecFindMoverHandler(mover.GetTypeName()) : nullptr;
    if (!mover || !mover.IsActive() || mover.GetTypeName() != _floatMath ||
        !handler || _IsSkippedOperation(mover.GetPath()))
        return "a chain's mover is no float math mover";
    const UsdPrim shape = _stage->GetPrimAtPath(target.GetPrimPath());
    const UsdAttribute weight = _stage->GetAttributeAtPath(target);
    if (!target.IsPrimPropertyPath() || target.GetNameToken() != _weight ||
        !shape || !shape.IsActive() || shape.GetTypeName() != _blendInput ||
        !target.HasPrefix(_rigPath) || !weight ||
        weight.GetTypeName() != SdfValueTypeNames->Float ||
        weight.HasAuthoredConnections() ||
        weight.HasAuthoredMetadata(_readPhase) ||
        weight.HasAuthoredMetadata(_inputElement))
        return "a chain writes something else than a shape's own weight";
    for (const UsdProperty &property : mover.GetAuthoredProperties()) {
        const TfToken &name = property.GetName();
        if (std::find(_moverProperties.begin(), _moverProperties.end(), name) ==
                _moverProperties.end() ||
            property.Is<UsdRelationship>() != (name == _moves) ||
            property.HasAuthoredMetadata(_inputElement))
            return "a chain's mover has more than a combination's has";
        const bool operand = name == _value || name == _min || name == _max;
        if (!operand &&
            (property.HasAuthoredMetadata(_readPhase) ||
             (property.Is<UsdAttribute>() &&
              property.As<UsdAttribute>().HasAuthoredConnections())))
            return "a chain's mover is switched by a connection";
    }
    TfToken operation;
    if (const UsdAttribute a = mover.GetAttribute(_operation))
        a.Get(&operation, UsdTimeCode::Default());
    RigExecPropertyOp op;
    if (!RigExecParsePropertyOp(operation, &op) ||
        op == RigExecPropertyOp::Curve || op == RigExecPropertyOp::Path)
        return "a chain's mover has no plain operation";
    // What a compile would refuse or remark on, it is to say itself.
    const SdfPathVector targets{target};
    std::string error;
    std::vector<std::string> notes;
    if (!RigExecValidateMoverTargets(_stage, mover, handler, targets, &error) ||
        (handler->validate &&
         !handler->validate({_stage, mover, targets, handler, &notes},
                            &error)) ||
        !notes.empty())
        return "a compile has something to say of a chain's mover";
    return nullptr;
}

const char *
RigExecRigEvaluator::_RefuseChainInput(
    const UsdAttribute &input,
    const std::map<SdfPath, std::vector<_PropertyRevision>> &chains) const
{
    if (chains.count(input.GetPath()))
        return "a chain's mover reads through another chain's weight";
    RigExecReadPhase phase;
    std::string error;
    const bool declared = input.HasAuthoredMetadata(_readPhase);
    if (declared && !RigExecResolveReadPhase(input, &phase, &error))
        return "a read phase names nothing";
    if (phase.kind != RigExecReadPhaseKind::Base &&
        phase.kind != RigExecReadPhaseKind::Final)
        return "a chain's mover reads at a place in another chain";
    // The first chain target along the single-source walk, as a compile
    // looks for it (_CompilePropertyChains).
    SdfPathVector hops{input.GetPath()};
    SdfPathVector hop = _AuthoredConnections(input);
    while (hop.size() == 1 &&
           std::find(hops.begin(), hops.end(), hop[0]) == hops.end()) {
        if (chains.count(hop[0])) {
            // After every revision, and as the float it is: no record.
            const UsdAttribute target = _stage->GetAttributeAtPath(hop[0]);
            if (phase.kind != RigExecReadPhaseKind::Final || !target ||
                input.GetTypeName() != SdfValueTypeNames->Float ||
                target.GetTypeName() != SdfValueTypeNames->Float)
                return "a chain's mover reads another chain before its end";
            return nullptr;
        }
        const UsdAttribute next = _stage->GetAttributeAtPath(hop[0]);
        if (!next)
            break;
        hops.push_back(hop[0]);
        hop = _AuthoredConnections(next);
    }
    return nullptr;
}

const char *
RigExecRigEvaluator::_PlanChainSplice(const std::set<SdfPath> &resynced,
                                      const std::set<SdfPath> &reached,
                                      const std::vector<UsdPrim> &found,
                                      _ChainSplice *plan) const
{
    const _DigestGate &gate = _rigState.digestGate;
    // Each mover of the chains to come, with what it writes.
    std::map<SdfPath, SdfPath> targetOf;
    std::set<SdfPath> targets = reached;
    const auto single = [](const UsdPrim &mover, SdfPath *target) {
        SdfPathVector written;
        if (!mover || !RigExecMoverTargets(mover, &written) ||
            written.size() != 1)
            return false;
        *target = written[0];
        return true;
    };
    for (const UsdPrim &mover : found) {
        SdfPath target;
        if (!single(mover, &target))
            return "a chain's mover writes not one weight";
        targetOf[mover.GetPath()] = target;
        targets.insert(target);
    }
    // A chain that reads one of these weights is bound again with it: what
    // it reads is another chain's now, or no chain's any more.
    if (std::any_of(targets.begin(), targets.end(),
                    [this](const SdfPath &target) {
                        return _propertyChainInputs.count(target) != 0;
                    })) {
        const auto reads = [&](const SdfPath &mover) {
            const auto sources = _propertyChainMoverInputs.find(mover);
            return sources != _propertyChainMoverInputs.end() &&
                   std::any_of(sources->second.begin(), sources->second.end(),
                               [&targets](const SdfPath &source) {
                                   return targets.count(source) != 0;
                               });
        };
        for (bool grew = true; grew;) {
            grew = false;
            for (const auto &[target, revisions] : _propertyChains)
                if (!targets.count(target) &&
                    std::any_of(revisions.begin(), revisions.end(),
                                [&reads](const _PropertyRevision &revision) {
                                    return reads(revision.moverPath);
                                })) {
                    targets.insert(target);
                    grew = true;
                }
        }
    }
    std::set<SdfPath> out;
    for (const SdfPath &target : targets) {
        const auto chain = _propertyChains.find(target);
        if (chain == _propertyChains.end())
            continue;
        plan->gone.push_back(target);
        for (const _PropertyRevision &revision : chain->second) {
            out.insert(revision.moverPath);
            if (_Under(resynced, revision.moverPath))
                continue;
            // One that stays where it is, of a chain bound again.
            const UsdPrim mover = _stage->GetPrimAtPath(revision.moverPath);
            SdfPath written;
            if (!single(mover, &written) || written != target)
                return "a chain's mover writes not one weight";
            targetOf[revision.moverPath] = target;
        }
    }
    for (const auto &[mover, target] : targetOf)
        if (const char *why =
                _RefuseChainMover(_stage->GetPrimAtPath(mover), target))
            return why;
    // What reads a chain at a phase is bound to a place in it: none of that
    // may be of these chains, as reader or as read.
    for (const RigExecPhasedConnection &phased : _phasedConnections)
        if (targets.count(phased.target) ||
            targetOf.count(phased.consumer.GetPrimPath()) ||
            out.count(phased.consumer.GetPrimPath()) ||
            std::any_of(phased.hops.begin(), phased.hops.end(),
                        [&targets](const SdfPath &hop) {
                            return targets.count(hop) != 0;
                        }))
            return "an input reads one of the chains at a phase";

    // Where the movers that come stand among the ones that stay: movers
    // run in the reverse of the rig's composed pre-order
    // (_GetPoseStackOrder), and what a compile walks the rig for, the
    // children of the prims two movers part at tell as well.
    const UsdPrim rig = _stage->GetPrimAtPath(_rigPath);
    for (const auto &[mover, target] : targetOf)
        for (UsdPrim prim = _stage->GetPrimAtPath(mover); prim != rig;
             prim = prim.GetParent())
            if (!prim || !UsdPrimDefaultPredicate(prim))
                return "a chain's mover is not one a compile comes by";
    std::map<SdfPath, TfTokenVector> children;
    bool astray = false;
    const auto runsBefore = [&](const SdfPath &a, const SdfPath &b) {
        if (a == b)
            return false;
        const SdfPath common = a.GetCommonPrefix(b);
        // A parent runs after all beneath it.
        if (common == a || common == b)
            return common == b;
        const auto child = [&common](SdfPath path) {
            while (path.GetParentPath() != common)
                path = path.GetParentPath();
            return path.GetNameToken();
        };
        const auto [names, fresh] = children.try_emplace(common);
        if (fresh)
            if (const UsdPrim prim = _stage->GetPrimAtPath(common))
                names->second = prim.GetChildrenNames();
        const TfTokenVector &order = names->second;
        const auto ia = std::find(order.begin(), order.end(), child(a));
        const auto ib = std::find(order.begin(), order.end(), child(b));
        astray = astray || ia == order.end() || ib == order.end();
        // The lower of two siblings first.
        return ia != ib ? ia > ib : child(a) > child(b);
    };
    std::vector<SdfPath> coming;
    for (const auto &[mover, target] : targetOf)
        coming.push_back(mover);
    std::sort(coming.begin(), coming.end(), runsBefore);
    // Calls kept for each of count entries that stays and made for each
    // mover that comes, in the order they run.
    const auto merge = [&](size_t count, const auto &pathOf, const auto &kept,
                           const auto &made) {
        std::vector<size_t> stay;
        for (size_t i = 0; i < count; ++i) {
            const SdfPath &path = pathOf(i);
            if (out.count(path))
                continue;
            if (targetOf.count(path))
                return false;
            stay.push_back(i);
        }
        size_t at = 0;
        for (size_t j = 0; j < coming.size(); ++j) {
            const size_t to =
                size_t(std::partition_point(stay.begin() + at, stay.end(),
                                            [&](size_t i) {
                                                return runsBefore(pathOf(i),
                                                                  coming[j]);
                                            }) -
                       stay.begin());
            for (; at < to; ++at)
                kept(stay[at]);
            if (!made(j))
                return false;
        }
        for (; at < stay.size(); ++at)
            kept(stay[at]);
        return true;
    };
    plan->chains = _propertyChains;
    for (const SdfPath &target : targets)
        plan->chains.erase(target);
    for (size_t i = 0; i < _movers.size(); ++i)
        if (_movers[i].ordinal != int(i))
            return "the movers are not numbered as they run";
    if (!merge(
            _movers.size(),
            [this](size_t i) -> const SdfPath & {
                return _movers[i].moverPath;
            },
            [&](size_t i) { plan->movers.push_back(_movers[i]); },
            [&](size_t j) {
                const UsdPrim prim = _stage->GetPrimAtPath(coming[j]);
                const SdfPath &target = targetOf.at(coming[j]);
                RigExecMoverRecord record;
                record.moverPath = coming[j];
                record.schemaType = prim.GetTypeName();
                record.handler = RigExecFindMoverHandler(record.schemaType);
                record.targets = {target};
                plan->movers.push_back(std::move(record));
                return true;
            }) ||
        astray)
        return "the movers did not stay where they were";
    for (size_t i = 0; i < plan->movers.size(); ++i)
        plan->movers[i].ordinal = int(i);
    // A chain's revisions in the order its movers run.
    for (const SdfPath &mover : coming)
        plan->chains[targetOf.at(mover)].push_back(_PropertyRevision{
            mover, _stage->GetPrimAtPath(mover).GetTypeName()});

    // The digest's Movers segment the same way: the blocks that stay, in
    // stretches, and a block for each mover that comes.
    const std::string &text = gate.text[_DigestSegmentCount - 1];
    const auto endOf = [&](size_t i) {
        return i + 1 < gate.movers.size() ? gate.movers[i + 1].at : text.size();
    };
    for (size_t i = 0; i < gate.movers.size(); ++i)
        if (gate.movers[i].at > endOf(i))
            return "the digest's movers are not in order";
    if (gate.movers.empty() ? !text.empty() : gate.movers.front().at != 0)
        return "the digest's movers are not in order";
    std::vector<size_t> movedTo(gate.movers.size(), std::string::npos);
    size_t runFrom = std::string::npos, runTo = 0;
    const auto flush = [&] {
        if (runFrom == std::string::npos)
            return;
        plan->text.append(text, runFrom, runTo - runFrom);
        plan->kept.emplace_back(runFrom, runTo - runFrom);
        runFrom = std::string::npos;
    };
    plan->text.reserve(text.size() + 4096);
    const char *refused = nullptr;
    if (!merge(
            gate.movers.size(),
            [&gate](size_t i) -> const SdfPath & {
                return gate.movers[i].mover;
            },
            [&](size_t i) {
                const size_t from = gate.movers[i].at;
                if (runFrom != std::string::npos && runTo != from)
                    flush();
                if (runFrom == std::string::npos)
                    runFrom = from;
                runTo = endOf(i);
                movedTo[i] = plan->text.size() + (from - runFrom);
                plan->blocks.push_back(
                    {gate.movers[i].mover, movedTo[i], nullptr});
            },
            [&](size_t j) {
                flush();
                const SdfPath &path = coming[j];
                _DigestFootprint wrote;
                const size_t at = plan->text.size();
                const std::string made = _ComputeStructureDigest(
                    _DigestMovers | _DigestOneMover, &wrote, path);
                plan->text += made;
                plan->written += made + '\n';
                if (wrote.movers.size() != 1 || !wrote.movers[0].footprint ||
                    wrote.movers[0].at != 0) {
                    refused = "a chain's mover is not written as one";
                    return false;
                }
                plan->certain[path] =
                    std::move(wrote.movers[0].footprint->certain);
                plan->wrote.push_back(std::move(*wrote.movers[0].footprint));
                wrote.movers[0].footprint.reset();
                plan->wrote.push_back(std::move(wrote));
                plan->blocks.push_back({path, at, nullptr});
                return true;
            }) ||
        astray)
        return refused ? refused : "the movers did not stay where they were";
    flush();
    // Each blend shape mover's hash, in the block that holds it.
    std::vector<size_t> blendAt(gate.blends.size(), std::string::npos);
    for (size_t b = 0; b < gate.blends.size(); ++b) {
        const auto after = std::upper_bound(
            gate.movers.begin(), gate.movers.end(), gate.blends[b].at,
            [](size_t at, const _MoverBlock &block) { return at < block.at; });
        if (after == gate.movers.begin())
            return "the movers did not stay where they were";
        const size_t i = size_t(after - gate.movers.begin()) - 1;
        if (gate.movers[i].mover != gate.blends[b].mover ||
            movedTo[i] == std::string::npos)
            return "the movers did not stay where they were";
        blendAt[b] = gate.blends[b].at - gate.movers[i].at + movedTo[i];
    }
    plan->blendAt = std::move(blendAt);

    // Each chain after the ones it reads, which it is bound to by then.
    std::set<SdfPath> placed, open;
    const std::function<bool(const SdfPath &)> place =
        [&](const SdfPath &target) {
            const auto chain = plan->chains.find(target);
            if (chain == plan->chains.end() || placed.count(target))
                return true;
            if (!open.insert(target).second)
                return false;
            std::set<SdfPath> sources;
            for (const _PropertyRevision &revision : chain->second)
                _OperandSources(_stage->GetPrimAtPath(revision.moverPath),
                                &sources);
            for (const SdfPath &source : sources)
                if (targets.count(source) && !place(source))
                    return false;
            RigExecBakedChainSplice splice;
            splice.target = target;
            for (const _PropertyRevision &revision : chain->second)
                splice.revisions.emplace_back(revision.moverPath,
                                              revision.schemaType);
            plan->made.push_back(std::move(splice));
            placed.insert(target);
            return true;
        };
    for (const SdfPath &target : targets) {
        plan->targets.insert(target);
        plan->shapes.insert(target.GetPrimPath());
        if (!place(target))
            return "chains read one another in a ring";
    }
    plan->out = std::move(out);
    // What the movers are connected to: another shape's weight as it is, or
    // another chain's once it is done.
    for (const auto &[mover, target] : targetOf) {
        plan->in.insert(mover);
        for (auto &[path, written] :
             _DigestConnectedInputs(_stage->GetPrimAtPath(mover), nullptr)) {
            if (path.GetPrimPath() != mover)
                return "a chain's mover leads to another prim's input";
            if (const char *why = _RefuseChainInput(
                    _stage->GetAttributeAtPath(path), plan->chains))
                return why;
            plan->connected[path] = std::move(written);
        }
    }
    plan->any = true;
    return nullptr;
}

void
RigExecRigEvaluator::_CommitChainSplice(_ChainSplice *plan)
{
    _DigestGate &gate = _rigState.digestGate;
    gate.text[_DigestSegmentCount - 1] = std::move(plan->text);
    gate.AddPaths(plan->written);
    gate.movers = std::move(plan->blocks);
    for (size_t b = 0; b < gate.blends.size(); ++b)
        gate.blends[b].at = plan->blendAt[b];
    for (const SdfPath &mover : plan->out)
        gate.chainCertain.erase(mover);
    // With none gone, what the others read stands as it is joined.
    const bool joined = plan->out.empty();
    for (auto &[mover, certain] : plan->certain) {
        if (joined)
            gate.AddChainCertain(certain);
        gate.chainCertain[mover] = std::move(certain);
    }
    for (const _DigestFootprint &wrote : plan->wrote)
        gate.Cover(wrote);
    if (!joined)
        gate.JoinChainCertain();

    _propertyChains = std::move(plan->chains);
    _propertyChainOrder.clear();
    for (const auto &entry : _propertyChains)
        _propertyChainOrder.push_back(entry.first);
    _movers = std::move(plan->movers);
    _weightReaders.reset();
    // What the chains' movers are connected to, as a compile lists it
    // (_CompileCommit): the movers that stay read what they read.
    for (const SdfPath &mover : plan->out)
        _propertyChainMoverInputs.erase(mover);
    for (const SdfPath &path : plan->in) {
        const UsdPrim mover = _stage->GetPrimAtPath(path);
        SdfPathVector sources;
        for (const TfToken &name : {_value, _min, _max})
            for (const SdfPath &source :
                 _AuthoredConnections(mover.GetAttribute(name)))
                sources.push_back(source);
        if (!sources.empty())
            _propertyChainMoverInputs[path] = std::move(sources);
    }
    _propertyChainInputs.clear();
    for (const auto &[mover, sources] : _propertyChainMoverInputs)
        _propertyChainInputs.insert(sources.begin(), sources.end());
    _propertyChainBindings.reset();
}

} // namespace rigExec
