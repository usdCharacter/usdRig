// Stage-side property-chain discovery and binding, for the freeze gate and
// the samplers' compiled rig currency check.

#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/parallel.h"
#include "pxr/base/work/loops.h"
#include <algorithm>
#include <set>

namespace rigExec {

using namespace frozenDetail;

namespace {

TF_DEFINE_PRIVATE_TOKENS(
    _tokens,
    ((inputsEnabled, SchemaAttrText::inputsEnabled))
    ((inputsDefaultWeight, SchemaAttrText::inputsDefaultWeight))
    ((rigExecOperation, SchemaAttrText::rigExecOperation))
    ((inputsValue, SchemaAttrText::inputsValue))
    ((inputsMin, SchemaAttrText::inputsMin))
    ((inputsMax, SchemaAttrText::inputsMax))
    ((inputsKeys, SchemaAttrText::inputsKeys))
    ((inputsTangents, SchemaAttrText::inputsTangents))
    ((rigExecWeightObject, SchemaAttrText::rigExecWeightObject))
    ((rigExecInputWeights, SchemaAttrText::rigExecInputWeights))
    ((rigExecBaseWeight, SchemaAttrText::rigExecBaseWeight))
);

bool
_IsChainMathMover(const TfToken &schemaType)
{
    return RigExecIsPropertyMover(schemaType);
}

const RigExecChainSampleInput *
_ChainBoundInput(const RigExecChainSampleRevision &revision, size_t i)
{
    switch (i) {
    case 0:
        return &revision.enabled;
    case 1:
        return &revision.defaultWeight;
    case 2:
        return &revision.operation;
    case 3:
        return &revision.value;
    case 4:
        return &revision.minimum;
    case 5:
        return &revision.maximum;
    case 6:
        return &revision.keys;
    default:
        return &revision.tangents;
    }
}

} // namespace

namespace frozenDetail {

// Every math mover in mover order, each over its one exact property target.
// Validation guarantees the shape for a compiled rig; anything else fails the
// bind, never the evaluation.
bool
_DiscoverChainMovers(const RigExecRigEvaluator &evaluator,
                     std::vector<_ChainMoverDesc> *out, std::string *error)
{
    for (const RigExecMoverRecord &record : evaluator.GetMoverOrder()) {
        if (!_IsChainMathMover(record.schemaType)) {
            continue;
        }
        if (record.targets.size() != 1 || !record.targets[0].IsPropertyPath()) {
            if (error) {
                *error = record.schemaType.GetString() + " " +
                         record.moverPath.GetString() +
                         " has no single exact property target";
            }
            return false;
        }
        _ChainMoverDesc desc;
        desc.moverPath = record.moverPath;
        desc.schemaType = record.schemaType;
        desc.target = record.targets[0];
        out->push_back(desc);
    }
    return true;
}

// Producers first, over the dependency edges (every mover attribute's
// connection walk, plus the weight prims behind rigExec:weightObject), visited
// depth-first, so the order is deterministic.
bool
_OrderDiscoveredChains(
    const UsdStageRefPtr &stage,
    const std::map<SdfPath, std::vector<_ChainMoverDesc>> &chains,
    std::vector<SdfPath> *order, std::string *error)
{
    std::map<SdfPath, std::set<SdfPath>> dependsOn;
    for (const auto &[target, _] : chains) {
        dependsOn[target];
    }
    auto addAttributeDependency = [&](const SdfPath &consumer,
                                      const UsdAttribute &attribute) {
        std::set<SdfPath> visited;
        std::function<void(const UsdAttribute &)> walk =
            [&](const UsdAttribute &a) {
                if (!a || !visited.insert(a.GetPath()).second) {
                    return;
                }
                if (chains.count(a.GetPath())) {
                    dependsOn.at(consumer).insert(a.GetPath());
                }
                SdfPathVector connections;
                if (a.HasAuthoredConnections()) {
                    a.GetConnections(&connections);
                }
                for (const SdfPath &sourcePath : connections) {
                    walk(stage->GetAttributeAtPath(sourcePath));
                }
            };
        walk(attribute);
    };
    auto addPrimDependencies = [&](const SdfPath &consumer,
                                   const UsdPrim &prim) {
        if (!prim) {
            return;
        }
        for (const UsdAttribute &attribute : prim.GetAttributes()) {
            // A frame measure writes its own outputs:value, which is not
            // one of its inputs.
            if (attribute.GetPath() != consumer) {
                addAttributeDependency(consumer, attribute);
            }
        }
    };
    std::function<void(const SdfPath &, const SdfPath &, std::set<SdfPath> *)>
        addWeightDependencies = [&](const SdfPath &consumer,
                                    const SdfPath &weightPath,
                                    std::set<SdfPath> *visited) {
            if (!visited->insert(weightPath).second) {
                return;
            }
            const UsdPrim weight = stage->GetPrimAtPath(weightPath);
            addPrimDependencies(consumer, weight);
            for (const TfToken &relationship :
                 {_tokens->rigExecInputWeights, _tokens->rigExecBaseWeight}) {
                SdfPathVector inputs;
                if (const UsdRelationship rel =
                        weight.GetRelationship(relationship)) {
                    rel.GetTargets(&inputs);
                }
                for (const SdfPath &input : inputs) {
                    addWeightDependencies(consumer, input, visited);
                }
            }
        };

    // Each chain's edges are its own, so they are found on the pool.
    std::vector<const std::pair<const SdfPath, std::vector<_ChainMoverDesc>> *>
        entries;
    entries.reserve(chains.size());
    for (const auto &entry : chains) {
        entries.push_back(&entry);
    }
    const auto findEdges = [&](size_t begin, size_t end) {
        for (size_t c = begin; c < end; ++c) {
            const auto &[target, revisions] = *entries[c];
            for (const _ChainMoverDesc &revision : revisions) {
                const UsdPrim mover = stage->GetPrimAtPath(revision.moverPath);
                addPrimDependencies(target, mover);
                SdfPathVector weights;
                if (const UsdRelationship rel =
                        mover.GetRelationship(_tokens->rigExecWeightObject)) {
                    rel.GetTargets(&weights);
                }
                std::set<SdfPath> visitedWeights;
                for (const SdfPath &weight : weights) {
                    addWeightDependencies(target, weight, &visitedWeights);
                }
            }
        }
    };
    if (RigExecParallelEvaluationEnabled()) {
        WorkParallelForN(entries.size(), findEdges);
    } else {
        findEdges(0, entries.size());
    }

    std::map<SdfPath, int> colour;
    std::vector<SdfPath> stack;
    std::function<bool(const SdfPath &)> visit = [&](const SdfPath &target) {
        colour[target] = 1;
        stack.push_back(target);
        for (const SdfPath &producer : dependsOn[target]) {
            if (colour[producer] == 1) {
                if (error) {
                    std::string cycle;
                    for (const SdfPath &path : stack) {
                        cycle += path.GetString() + " -> ";
                    }
                    cycle += producer.GetString();
                    *error = "property input dependency cycle: " + cycle;
                }
                return false;
            }
            if (colour[producer] == 0 && !visit(producer)) {
                return false;
            }
        }
        stack.pop_back();
        colour[target] = 2;
        order->push_back(target);
        return true;
    };
    for (const auto &[target, _] : dependsOn) {
        if (colour[target] == 0 && !visit(target)) {
            return false;
        }
    }
    return true;
}

// One chain input pinned, or empty when the mover authors none. Constants fold
// at Default rather than at the live path's first-run time; a
// constant reads identically at every time code, so the pins agree whatever
// frame ran first.
RigExecChainSampleInput
_BindChainInput(const UsdPrim &prim, const TfToken &name)
{
    RigExecChainSampleInput input;
    if (!prim) {
        return input;
    }
    if (const UsdAttribute a = prim.GetAttribute(name)) {
        input.attribute = a;
        input.path = a.GetPath();
        input.connected = a.HasAuthoredConnections();
        input.query = UsdAttributeQuery(a);
        input.constant = !input.connected && !a.ValueMightBeTimeVarying() &&
                         a.GetNumTimeSamples() == 0;
        if (input.constant) {
            a.Get(&input.constantValue, UsdTimeCode::Default());
        }
    }
    return input;
}

// Within-process mixing (never persisted, never compared across runs, never
// baked into tests): a word-at-a-time splitmix64 finalizer, the same mixer
// the frame-cache digest uses in frameCache.cpp -- identical logical
// stream, one mix per 8 bytes instead of one FNV round per byte, at roughly
// a third of the multiplies.
uint64_t
_MixWord(uint64_t hash, uint64_t word)
{
    // splitmix64 finalizer for the word, FNV-style chaining for the state.
    // The multiply matters: an xor-only fold is commutative, so duplicate
    // words cancel anywhere in the stream ([W,W] folds to the seed whatever
    // W is) and permutations collide -- both serve stale poses.
    word += 0x9E3779B97F4A7C15ull;
    word = (word ^ (word >> 30)) * 0xBF58476D1CE4E5B9ull;
    word = (word ^ (word >> 27)) * 0x94D049BB133111EBull;
    word ^= word >> 31;
    hash ^= word;
    hash *= 1099511628211ull;
    return hash;
}

} // namespace frozenDetail

bool
RigExecChainSampleBindingsStillCurrent(
    const RigExecChainSampleBindings &bindings,
    const RigExecRigEvaluator &evaluator)
{
    const UsdStageRefPtr stage = evaluator.GetEvaluationStage();
    if (!stage) {
        return false;
    }
    // The discovery signature: the same math movers over the same targets.
    // Mover membership is compiled rig-digest-covered, so a mismatch also means a
    // new compiled rig -- but the check is cheap and the failure mode of trusting
    // it is a silently misbound chain.
    std::vector<_ChainMoverDesc> movers;
    std::string ignored;
    if (!_DiscoverChainMovers(evaluator, &movers, &ignored)) {
        return false;
    }
    std::map<SdfPath, std::vector<_ChainMoverDesc>> grouped;
    for (const _ChainMoverDesc &mover : movers) {
        grouped[mover.target].push_back(mover);
    }
    if (grouped.size() != bindings.chains.size()) {
        return false;
    }
    const auto &T = *_tokens;
    // The eight inputs a revision pins, by attribute name.
    const TfToken *const chainInputNames[8] = {
        &T.inputsEnabled, &T.inputsDefaultWeight, &T.rigExecOperation,
        &T.inputsValue,   &T.inputsMin,           &T.inputsMax,
        &T.inputsKeys,    &T.inputsTangents};
    // The same phased reads, each over the same hops: a phase edit or a
    // rewire recompiles the evaluator, which resolves them afresh, and the
    // hops decide who stands aside for a drag.
    size_t phasedBound = 0;
    for (const RigExecChainSampleChain &chain : bindings.chains) {
        phasedBound += chain.phased.size();
    }
    const std::vector<RigExecPhasedConnection> &phasedNow =
        evaluator.GetPhasedConnections();
    if (phasedBound != phasedNow.size()) {
        return false;
    }
    for (const RigExecChainSampleChain &chain : bindings.chains) {
        size_t k = 0;
        for (const RigExecPhasedConnection &connection : phasedNow) {
            if (connection.target != chain.targetPath) {
                continue;
            }
            if (k >= chain.phased.size() ||
                chain.phased[k].consumer != connection.consumer ||
                chain.phased[k].consumerType != connection.consumerType ||
                chain.phased[k].applied != connection.applied ||
                chain.phased[k].final != connection.final ||
                chain.phased[k].hops != connection.hops) {
                return false;
            }
            ++k;
        }
        if (k != chain.phased.size()) {
            return false;
        }
    }
    for (const RigExecChainSampleChain &chain : bindings.chains) {
        const auto found = grouped.find(chain.targetPath);
        if (found == grouped.end() ||
            found->second.size() != chain.revisions.size()) {
            return false;
        }
        for (size_t i = 0; i < chain.revisions.size(); ++i) {
            if (found->second[i].moverPath != chain.revisions[i].moverPath ||
                found->second[i].schemaType !=
                    chain.revisions[i].moverPrim.GetTypeName()) {
                return false;
            }
        }
        // The target resolves as it did, to the same type: the evaluation
        // dispatches on the target's type, and a mid-compiled rig retype moves no
        // compiled rig signature.
        const UsdAttribute freshTarget =
            stage->GetAttributeAtPath(chain.targetPath);
        if (bool(freshTarget) != bool(chain.target)) {
            return false;
        }
        if (freshTarget && freshTarget.GetTypeName() != chain.valueType) {
            return false;
        }
        for (const RigExecChainSampleRevision &revision : chain.revisions) {
            const UsdPrim mover = stage->GetPrimAtPath(revision.moverPath);
            if (bool(mover) != bool(revision.moverPrim)) {
                return false;
            }
            SdfPathVector weights;
            if (const UsdRelationship rel =
                    mover.GetRelationship(T.rigExecWeightObject)) {
                rel.GetTargets(&weights);
            }
            if (weights != revision.weightObjects) {
                return false;
            }
            // Every pin: still present iff pinned, still classified as
            // pinned, and a folded constant still reading its pinned value.
            // Value edits move no compiled rig signature, so without this a constant
            // edited mid-compiled rig would read stale until the next recompile.
            for (size_t i = 0; i < 8; ++i) {
                const RigExecChainSampleInput *pinned =
                    _ChainBoundInput(revision, i);
                const UsdAttribute fresh =
                    mover.GetAttribute(*chainInputNames[i]);
                if (bool(fresh) != bool(*pinned)) {
                    return false;
                }
                if (!fresh) {
                    continue;
                }
                const bool connected = fresh.HasAuthoredConnections();
                const bool constant = !connected &&
                                      !fresh.ValueMightBeTimeVarying() &&
                                      fresh.GetNumTimeSamples() == 0;
                if (connected != pinned->connected ||
                    constant != pinned->constant) {
                    return false;
                }
                if (constant) {
                    VtValue now;
                    fresh.Get(&now, UsdTimeCode::Default());
                    if (now != pinned->constantValue) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

bool
RigExecSampleFrameInputs(const RigExecRigEvaluator &evaluator, UsdTimeCode time,
                         const std::vector<RigExecValueOverride> &overrides,
                         RigExecFrameInputs *out, std::string *error)
{
    // Bind fresh, then sample through the pinned route: the two routes
    // share every line below the bind, and the equivalence test holds them
    // to account sample by sample. A bind failure names no chains at all,
    // so no vector is built.
    return RigExecSampleFrameInputs(evaluator, time, overrides, {}, out, error);
}

bool
RigExecSampleFrameInputs(const RigExecRigEvaluator &evaluator, UsdTimeCode time,
                         const std::vector<RigExecValueOverride> &overrides,
                         const std::vector<RigExecUpstreamValue> &upstream,
                         RigExecFrameInputs *out, std::string *error)
{
    RigExecChainSampleBindings fresh;
    if (!RigExecBindChainSampleInputs(evaluator, &fresh, error)) {
        return false;
    }
    return RigExecSampleFrameInputsWithChainBindings(
        evaluator, time, overrides, upstream, fresh, out, error);
}

} // namespace rigExec
