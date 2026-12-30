#include "rigExecSchema/schemaNames.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecMath/blendRangeKernel.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/gpuCloth.h"
// The baked program's geometry half: the chain/revision bake and the frame path
// that runs those revisions and the derived maintenance behind them.
// Geometry-domain bake and frame path; must agree on captured vs re-read state.
// The evaluator is not visible here: compiled chains arrive as
// RigExecBakedChainSpec, and shared caches are captured into
// RigExecBakedProgramImpl at Build.
#include "rigExec/internal/bakedOpValues.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedBuildContext.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/api/sceneDispatch.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedGeometryShared.h"

#include "rigExec/internal/frameExtraction.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/types.h"
#include "rigExecRigTypes/rigTypes.h"
#include "frameExtraction.h"
#include "moverGraph.h"
#include "parallel.h"
#include "pathText.h"
#include "rigExecEvalCore/chain.h"
#include "rigExecEvalCore/envelope.h"
#include "rigExecEvalCore/gate.h"
#include "rigExecEvalCore/skin.h"

#include "rigExec/api/gfDualQuat.h"
#include "rigExecMath/skinAcceptance.h"
#include "rigExecMath/envelope.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecMath/latticeKernel.h"
#include "rigExecMath/pointRanges.h"
#include "rigExecMath/simdKernels.h"
#include "rigExecRigTypes/rigTypes.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/work/loops.h"
#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/attributeQuery.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

// The two names a step body needs a TOKEN for rather than a comparison: the
// status a failed revision publishes, and the attribute the defaultWeight
// diagnostic re-reads. Hoisted because TfToken(const char *) takes the token
// registry's spin lock on every construction, and a step body may take no
// lock (libs/rigExec/internal/bodyPurity.h).
TF_DEFINE_PUBLIC_TOKENS(RigExecBakedGeometryTokens, RIGEXEC_BAKED_GEOMETRY_TOKENS);

namespace rigExec {

void
RigExecBakedGeometryTouchTokens()
{
    (void)RigExecBakedGeometryTokens.Get();
}

// Bake.

namespace {

/// Binds every phased point read of the program to the chain versions the
/// dynamic walk answers it from (RigExecBakedPointsBinding): its phased-read
/// store, or for `preceding` on the reader's own chain the points entering
/// the reader.
///
/// "Before the reader" is program order, which RigExecBakedBuildGeometrySteps
/// emits chain by chain in `chains` order: every step of an earlier chain,
/// and on the reader's own chain the fuses of the revisions before it -- or,
/// for a derived reader, every fuse and the chain's status step. The walk
/// records a revision only where `snapshotAfter` is set and a chain's final
/// after its status sweep, and both only when the chain read a base.
void
BindPointReads(RigExecBakedProgramImpl *program)
{
    RigExecBakedProgramImpl &B = *program;
    RigExecBakedCaptureCrossDomainOrder(&B);
    int nextId = 0;
    const auto bind = [&](const SdfPath &input, const RigExecReadPhase &phase,
                          const SdfPath &reader, size_t, size_t, bool) {
        auto out = RigExecBakedBindPointInput(B, input, phase, reader);
        out.id = nextId++;
        return out;
    };
    const auto bindRevision =
        [&](RigExecBakedProgramImpl::GeomRevision *revision, size_t chain,
            size_t before, bool afterStatus) {
            revision->pointBindings.clear();
            for (const auto &[input, phase] : revision->binding.phases) {
                RigExecBakedPointsBinding bound =
                    bind(input, phase, revision->moverPath, chain, before,
                         afterStatus);
                bound.diagnoseMiss =
                    phase.kind != RigExecReadPhaseKind::Preceding;
                if (bound.diagnoseMiss) {
                    bound.missDiagnostic =
                        "diag " + revision->moverPath.GetString() +
                        ": read phase '" + bound.phase.GetAsString() +
                        "' for " + bound.input.GetString() +
                        " resolved to nothing; read the authored base";
                }
                revision->pointBindings.push_back(std::move(bound));
            }
            for (RigExecBakedProgramImpl::GeomBlendChannel &channel :
                 revision->blendChannels) {
                for (auto &sample : channel.samples) {
                    sample.pointBinding = RigExecBakedPointsBinding();
                    if (sample.phase.IsBase() || !sample.blendShape.IsEmpty()) {
                        continue;
                    }
                    sample.pointBinding =
                        bind(sample.pointsPath, sample.phase,
                             revision->moverPath, chain, before, afterStatus);
                }
            }
        };
    for (size_t c = 0; c < B.chains.size(); ++c) {
        RigExecBakedProgramImpl::GeomChain &chain = B.chains[c];
        for (size_t r = 0; r < chain.revisions.size(); ++r) {
            bindRevision(&chain.revisions[r], c, r, false);
        }
        for (RigExecBakedProgramImpl::GeomChain::Derived &derived :
             chain.derived) {
            bindRevision(&derived.revision, c, chain.revisions.size(), true);
        }
    }
    B.pointBindingCount = nextId;
}

} // namespace

RigExecBakedGeomBlendChannel
RigExecBakedBakeBlendChannel(const RigExecBakedProgramImpl &B,
                             const RigExecRevisionBinding &bound,
                             const SdfPath &input)
{
    // Only the HANDLES are captured: every channel weight, every activation
    // and every target shape is re-read per frame through the generation's
    // resolved inputs, which is what lets an animator drag a channel weight
    // and see it -- so the input and sample prims are routed beside the
    // mover's, where an override on one of their properties places with
    // nothing else to do.
    RigExecBakedGeomBlendChannel channel;
    RigExecBakedChannelPaths &paths = channel.paths;
    paths.prims.push_back(input);
    paths.routed.push_back(input);
    const SdfPath weightPath =
        input.AppendProperty(RigExecBakedGeometryTokens->inputsWeight);
    paths.named.push_back(weightPath);
    channel.weight = B.stage->GetAttributeAtPath(weightPath);
    channel.weightPath = weightPath;
    // A weight connected to a pose interpolator's output reads the
    // interpolator's slot. The walk is RigExecResolvedInputs::
    // GetAttribute's: single authored connections, followed until one
    // lands on a property the program publishes.
    {
        std::set<SdfPath> visiting;
        UsdAttribute a = channel.weight;
        while (a && visiting.insert(a.GetPath()).second) {
            const auto found = B.poseWeightIndex.find(a.GetPath());
            if (found != B.poseWeightIndex.end()) {
                channel.poseWeight = found->second;
                break;
            }
            SdfPathVector connections;
            if (a.HasAuthoredConnections()) {
                a.GetConnections(&connections);
            }
            if (connections.size() != 1) {
                break;
            }
            a = B.stage->GetAttributeAtPath(connections[0]);
        }
    }
    const auto samples = bound.blendSamples.find(input);
    if (samples == bound.blendSamples.end())
        return channel;
    for (const RigExecBlendSampleBinding &binding : samples->second) {
        RigExecBakedGeomBlendChannel::Sample sample;
        paths.prims.push_back(binding.sample);
        paths.routed.push_back(binding.sample);
        const SdfPath activationPath = binding.sample.AppendProperty(
            RigExecBakedGeometryTokens->rigExecActivation);
        paths.named.push_back(activationPath);
        sample.activation = B.stage->GetAttributeAtPath(activationPath);
        sample.activationPath = activationPath;
        sample.samplePath = binding.sample;
        sample.pointsPath = binding.points;
        sample.phase = binding.phase;
        sample.blendShape = binding.blendShape;
        if (!sample.blendShape.IsEmpty()) {
            const SdfPath path = sample.blendShape.GetPrimPath();
            const UsdPrim shape = B.stage->GetPrimAtPath(path);
            sample.shapeValid =
                shape && shape.IsA(RigExecBakedGeometryTokens->blendShapeType);
            sample.layoutRefused =
                sample.shapeValid &&
                (shape.GetAttribute(RigExecBakedGeometryTokens->offsets)
                     .HasAuthoredConnections() ||
                 shape.GetAttribute(RigExecBakedGeometryTokens->pointIndices)
                     .HasAuthoredConnections());
            // A sparse sample's shape is read from its leaves; what is named
            // here is the shape prim, so a resync under it rebuilds. Its
            // offsets and point indices are topology, so an edit to either
            // rebuilds too.
            paths.prims.push_back(path);
            if (path.IsPrimPath())
                for (const TfToken &name :
                     {RigExecBakedGeometryTokens->offsets,
                      RigExecBakedGeometryTokens->pointIndices}) {
                    paths.rebuild.push_back(path.AppendProperty(name));
                    paths.named.push_back(path.AppendProperty(name));
                }
        } else if (!binding.points.IsEmpty()) {
            paths.named.push_back(binding.points);
            paths.prims.push_back(binding.points.GetPrimPath());
            sample.points = B.stage->GetAttributeAtPath(binding.points);
        }
        channel.samples.push_back(std::move(sample));
    }
    return channel;
}

void
RigExecBakedDeclareBlendLeaves(
    RigExecBakedGeomBlendChannel *channel,
    const std::function<int(RigExecRevisionLeafKey)> &add)
{
    using Type = RigExecRevisionLeafType;
    using Flavour = RigExecRevisionLeafFlavour;
    const RigExecRevisionLeafTime at = RigExecRevisionLeafTime::AtTime;
    channel->weightHeldLeaf = add({channel->weightPath, Type::Bool, at,
                                   Flavour::Present, VtValue(false)});
    channel->weightLeaf =
        add({channel->weightPath, Type::Float, at, Flavour::ResolvedOnly,
             VtValue(RigExecBlendChannel().weight)});
    for (auto &sample : channel->samples) {
        sample.activationLeaf =
            add({sample.activationPath, Type::Float, at, Flavour::ResolvedOnly,
                 VtValue(RigExecBlendSampleData().activation)});
        if (sample.blendShape.IsEmpty()) {
            sample.pointsLeaf =
                add({sample.pointsPath, Type::Vec3fArray, at,
                     Flavour::ResolvedOnly, VtValue(VtVec3fArray())});
        } else {
            // Sparse layouts are sampled at Default in the prologue; their
            // exact source arrays must also reach readiness.
            const SdfPath shape = sample.blendShape.GetPrimPath();
            sample.offsetsLeaf =
                add({shape.AppendProperty(RigExecBakedGeometryTokens->offsets),
                     Type::Vec3fArray, RigExecRevisionLeafTime::AtDefault,
                     Flavour::Raw, VtValue(VtVec3fArray())});
            sample.indicesLeaf = add(
                {shape.AppendProperty(RigExecBakedGeometryTokens->pointIndices),
                 Type::IntArray, RigExecRevisionLeafTime::AtDefault,
                 Flavour::Raw, VtValue(VtIntArray())});
        }
    }
}

void
RigExecBakedFileChannelPaths(RigExecBakedProgramImpl *program,
                             const RigExecBakedChannelPaths &paths)
{
    const auto file = [](std::set<SdfPath> *index,
                         std::map<SdfPath, int> *owned,
                         const std::vector<SdfPath> &added) {
        for (const SdfPath &path : added) {
            const auto held = owned->find(path);
            if (held != owned->end())
                ++held->second;
            else if (index->insert(path).second)
                owned->emplace(path, 1);
        }
    };
    RigExecBakedOwnedPaths &owned = program->channelPaths;
    file(&program->rebuild, &owned.rebuild, paths.rebuild);
    file(&program->named, &owned.named, paths.named);
    file(&program->prims, &owned.prims, paths.prims);
    file(&program->resolvedRoutedPrims, &owned.routed, paths.routed);
}

void
RigExecBakedUnfileChannelPaths(RigExecBakedProgramImpl *program,
                               const RigExecBakedChannelPaths &paths)
{
    const auto drop = [](std::set<SdfPath> *index,
                         std::map<SdfPath, int> *owned,
                         const std::vector<SdfPath> &dropped) {
        for (const SdfPath &path : dropped) {
            const auto held = owned->find(path);
            if (held == owned->end() || --held->second > 0)
                continue;
            owned->erase(held);
            index->erase(path);
        }
    };
    RigExecBakedOwnedPaths &owned = program->channelPaths;
    drop(&program->rebuild, &owned.rebuild, paths.rebuild);
    drop(&program->named, &owned.named, paths.named);
    drop(&program->prims, &owned.prims, paths.prims);
    drop(&program->resolvedRoutedPrims, &owned.routed, paths.routed);
}

void
RigExecBakedBuildGeometry(RigExecBakedBuildContext *ctx,
                          const std::vector<RigExecBakedChainSpec> &chains)
{
    RigExecBakedProgramImpl &B = *ctx->program;
    auto refuse = [&](const std::string &what, const SdfPath &where) {
        ctx->Refuse(what, where);
    };
    auto slotOf = [&](const SdfPath &path) { return ctx->SlotOf(path); };
    RigExecPathText pathText;

    auto bakeRevision = [&](const RigExecBakedRevisionSpec &r) {
        RigExecBakedProgramImpl::GeomRevision out;
        out.moverPath = r.moverPath;
        out.moverPathText = pathText(r.moverPath);
        out.target = r.target;
        out.moverPrim = B.stage->GetPrimAtPath(r.moverPath);
        out.op = r.op;
        out.binding = r.binding;
        out.finalPhase = r.transformFinalPhase;
        out.posedPoints = r.transformPosedPoints;
        out.skinTopologyFixed = r.skinTopologyFixed;
        out.snapshotAfter = r.snapshotAfter;
        // The geometry-domain constraint whose measured delta IS this
        // revision's transform, joined on the mover path. The pose half is
        // baked first, so the constraint is already here.
        for (const RigExecBakedProgramImpl::Constraint &constraint :
             B.constraints) {
            if (constraint.deltaBase >= 0 && constraint.path == r.moverPath) {
                out.constraintDelta = constraint.deltaBase;
                break;
            }
        }
        if (!out.moverPrim) {
            refuse("mover prim is missing", r.moverPath);
        }
        if (r.op == RigExecRevisionOp::External &&
            !RigExecDispatchBindsExternalOp(r.binding)) {
            refuse("no op plugin binds this mover", r.moverPath);
        }
        // A windowed external mover (windowHistory.h): its op member
        // captures and solves over the window the handler names.
        if (r.op == RigExecRevisionOp::External && out.moverPrim) {
            const RigExecMoverHandler *handler =
                RigExecFindMoverHandler(out.moverPrim.GetTypeName());
            const uint32_t frames = handler && handler->windowFrames
                                        ? handler->windowFrames(out.moverPrim)
                                        : 0;
            if (frames > 0) {
                RigExecBakedProgramImpl::WindowedOp window;
                window.frames = frames;
                window.path = r.moverPath;
                out.window = int(B.windowedOps.size());
                B.windowedOps.push_back(std::move(window));
            }
        }
        // The packet is assembled live from this prim every frame through the
        // generation's resolved inputs: nothing of it is captured, so a value
        // edit needs no rebuild and an override places itself. The layout
        // arrays are still NAMED: IsBakeable requires unconnected layout
        // arrays; connecting one resyncs. The weights do not belong in
        // `rebuild`: the skin's leaves are filed under these paths, so a
        // weight-paint edit reaches the next generation through the re-read
        // rather than through a rebuild of this program. The indices and element size are topology, and go to
        // `rebuild` with the other topology reads below.
        B.prims.insert(r.moverPath);
        for (const SdfPath &structural : r.binding.externalStructure) {
            if (structural.IsPropertyPath())
                B.named.insert(structural);
            B.prims.insert(structural.GetPrimPath());
        }
        B.resolvedRoutedPrims.insert(r.moverPath);
        for (const TfToken &name :
             {RigExecBakedGeometryTokens->jointIndices,
              RigExecBakedGeometryTokens->rigExecJointWeights,
              RigExecBakedGeometryTokens->elementSize,
              RigExecBakedGeometryTokens->rigExecSkinningMethod}) {
            B.named.insert(r.moverPath.AppendProperty(name));
        }
        // Every path an operation's per-frame assembler reads, whatever the
        // operation is: the cage a lattice deforms through, the surface a
        // projection lands on, the topology a smooth walks, the bind
        // coordinates a ribbon rides. None of them is folded into the
        // program -- they are re-read on every frame through the
        // generation's resolved inputs -- so they belong in `named`, where a
        // RESYNC (the property appearing, disappearing or being retargeted,
        // which also invalidates any retained query) finds them, and not in
        // `rebuild`, which is for values the program captured -- except the
        // topology among them, which is compiled rig state (below).
        // Named unconditionally rather than per operation: the binding
        // carries exactly the paths the operation resolved, so an empty one
        // is an operation that does not read it and an authored one is a
        // path some assembler will ask for.
        const auto name = [&](const SdfPath &path) {
            if (path.IsEmpty()) {
                return;
            }
            B.named.insert(path);
            B.prims.insert(path.GetPrimPath());
        };
        name(r.binding.base);
        name(r.binding.topologyCounts);
        name(r.binding.topologyIndices);
        name(r.binding.cagePoints);
        name(r.binding.surfacePoints);
        name(r.binding.bindCoords);
        name(r.binding.driverCurvePoints);
        name(r.binding.driverCurveOrder);
        name(r.binding.driverCurveKnots);
        name(r.binding.widths);
        // A phased input reads the chain version it is bound to when a
        // candidate answers and the resolved input -- the stage -- otherwise,
        // so the path is one the bake asked about either way.
        for (const auto &[input, phase] : r.binding.phases) {
            name(input);
        }
        // The blend channels, in the order the accumulation is defined over.
        for (const SdfPath &input : r.binding.blendInputs)
            out.blendChannels.push_back(
                RigExecBakedBakeBlendChannel(B, r.binding, input));
        if (!r.binding.transform.IsEmpty()) {
            out.transformSlot = slotOf(r.binding.transform);
            if (out.transformSlot < 0) {
                refuse("mover transform provider is not a pose provider",
                       r.binding.transform);
            }
        }
        if (!r.binding.transformSpace.IsEmpty()) {
            out.transformSpaceSlot = slotOf(r.binding.transformSpace);
            if (out.transformSpaceSlot < 0) {
                refuse("mover transform space is not a pose provider",
                       r.binding.transformSpace);
            }
        }
        // rigExec:space: the rig's carry. Refused on miss: an unresolved
        // carry must not become identity.
        if (!r.binding.carrySpace.IsEmpty()) {
            out.carrySpaceSlot = slotOf(r.binding.carrySpace);
            if (out.carrySpaceSlot < 0) {
                refuse("mover carry space is not a pose provider",
                       r.binding.carrySpace);
            }
        }
        // The solver whose aggregate supplies values.driverFrames, resolved
        // once to an index: the solver table is built before the geometry half.
        if (!r.binding.driverFrames.IsEmpty()) {
            B.prims.insert(r.binding.driverFrames);
            const auto solver = B.solverIndex.find(r.binding.driverFrames);
            if (solver == B.solverIndex.end()) {
                // Compile admitted this revision against its aggregate
                // batch. A miss here is a translation correspondence failure,
                // not the optional-driver admission policy.
                refuse("admitted driver frames solver is absent from the "
                       "native table",
                       r.binding.driverFrames);
            } else {
                out.driverFramesSolver = solver->second;
            }
        }
        for (const SdfPath &influence : r.binding.influences) {
            const int slot = slotOf(influence);
            if (slot < 0)
                refuse("skin influence is not a provider", influence);
            out.influenceSlots.push_back(slot);
        }
        // The weight object, baked once however many revisions bind it: what
        // this revision holds is its index in the shared table, and the
        // packet itself is built once per frame by that object's own step.
        out.weightObject =
            RigExecBakedBakeWeightObject(ctx, r.binding.weightObject);
        if (out.weightObject >= 0) {
            // WHAT the published field says it weights, decided here because it
            // is a relationship read and a relationship is compiled rig state.
            // Exactly one declared target that is this mover means the field
            // weights the OPERATION and carries one element; anything else
            // weights the chain's points.
            const UsdPrim weightPrim =
                B.stage->GetPrimAtPath(r.binding.weightObject);
            const SdfPathVector declared = ctx->Targets(
                weightPrim, RigExecBakedGeometryTokens->rigExecWeightTarget);
            out.weightOperationDomain =
                declared.size() == 1 && declared[0] == r.moverPath;
            out.weightFieldTarget =
                out.weightOperationDomain ? r.moverPath : r.target;
            out.weightCurrentPhase =
                B.currentPhaseWeights.count(r.binding.weightObject) > 0;
        }
        // The packet assembly's reads as path leaves, sampled in the
        // prologue: the assembler's, for an operation the leaves assemble,
        // and the blend gather's, which reads the generation's resolved
        // inputs and not the phase overlay.
        RigExecRevisionLeafDecl &decl = out.leaves.decl;
        RigExecDeclareRevisionLeaves(out.op, out.moverPath, out.binding, &decl);
        if (decl.assembles)
            for (RigExecBakedProgramImpl::GeomBlendChannel &channel :
                 out.blendChannels)
                RigExecBakedDeclareBlendLeaves(
                    &channel, [&decl](RigExecRevisionLeafKey key) {
                        return decl.Add(std::move(key));
                    });
        // Topology is compiled rig state: the reads the role table marks
        // (RigExecRevisionLeafRoleIsTopology), beside a sparse sample's offsets
        // and point indices. An authored edit to one -- a value, a time
        // sample, a connection -- rebuilds the program into a new compiled rig
        // instead of reaching the next generation through a re-read, so
        // inside one program such a read moves only with the time or an
        // override (RigExecBakedSamplePathLeaves).
        const auto compiledRig = [&](int k) {
            if (k < 0 || size_t(k) >= decl.keys.size() ||
                !decl.keys[size_t(k)].path.IsPropertyPath()) {
                return;
            }
            const SdfPath &path = decl.keys[size_t(k)].path;
            B.rebuild.insert(path);
            B.named.insert(path);
            B.prims.insert(path.GetPrimPath());
        };
        for (size_t role = 0; role < decl.roles.size(); ++role) {
            if (RigExecRevisionLeafRoleIsTopology(
                    RigExecRevisionLeafRole(role))) {
                compiledRig(decl.roles[role]);
            }
        }
        out.kernelRecord.op = out.op;
        out.kernelRecord.binding = out.binding;
        out.kernelRecord.leaves = decl;
        // Detached translation consumes the already captured scene facts. USD
        // handles above remain confined to the native sampling adapter.
        if (B.sceneDescriptors) {
            std::string error;
            if (!RigExecDispatchTranslateSceneGeometry(
                    *B.sceneDescriptors, out.moverPath, out.target,
                    &out.sceneGeometry, &error, &out.kernelRecord))
                refuse(error, out.moverPath);
        }
        return out;
    };
    // A revision's leaves bound, its sparse samples' offsets and point
    // indices marked compiled rig keys beside the role table's.
    const auto bindRevisionLeaves =
        [&](RigExecBakedProgramImpl::GeomRevision *revision) {
            RigExecBakedBindPathLeaves(B.stage, &revision->leaves);
            std::vector<char> &marks = revision->leaves.compiledRig;
            for (const auto &channel : revision->blendChannels) {
                for (const auto &sample : channel.samples) {
                    for (const int k :
                         {sample.offsetsLeaf, sample.indicesLeaf}) {
                        if (k >= 0 && size_t(k) < marks.size()) {
                            marks[size_t(k)] = 1;
                        }
                    }
                }
            }
        };
    for (const RigExecBakedChainSpec &spec : chains) {
        const SdfPath &target = spec.target;
        RigExecBakedProgramImpl::GeomChain chain;
        chain.target = target;
        // The base points are read per frame through a query, which keeps the
        // spec it resolved: a resync rebuilds it with the program, and any
        // other notice that names the points selects it again
        // (RigExecBakedProgram::ReselectQueries).
        B.prims.insert(target.GetPrimPath());
        B.named.insert(target);
        if (const UsdAttribute a = B.stage->GetAttributeAtPath(target)) {
            chain.baseQuery = UsdAttributeQuery(a);
        } else {
            refuse("chain target has no attribute", target);
        }
        for (const RigExecBakedRevisionSpec &revision : spec.revisions) {
            RigExecPollStageReading();
            chain.revisions.push_back(bakeRevision(revision));
            // RevisionStatic's own defaultWeight read, which the fuse's
            // diagnostic is about: the generation's resolved inputs alone.
            RigExecBakedProgramImpl::GeomRevision &baked =
                chain.revisions.back();
            baked.defaultWeightLeaf = baked.leaves.decl.Add(
                {baked.moverPath.AppendProperty(
                     RigExecBakedGeometryTokens->defaultWeight),
                 RigExecRevisionLeafType::Float,
                 RigExecRevisionLeafTime::AtTime,
                 RigExecRevisionLeafFlavour::ResolvedOnly, VtValue(1.0f)});
            bindRevisionLeaves(&baked);
        }
        for (const RigExecBakedRevisionSpec &derived : spec.derived) {
            RigExecPollStageReading();
            RigExecBakedProgramImpl::GeomChain::Derived d;
            d.target = derived.target;
            d.targetText = pathText(derived.target);
            d.matrixTarget = RigExecIsDerivedMatrixOp(derived.op);
            B.prims.insert(derived.target.GetPrimPath());
            B.named.insert(derived.target);
            if (d.matrixTarget) {
                // A projector's primvar is published, never authored, so
                // there is no base to read; its inputs are the chain's.
            } else if (const UsdAttribute a =
                           B.stage->GetAttributeAtPath(derived.target)) {
                d.baseQuery = UsdAttributeQuery(a);
            } else {
                refuse("derived target has no attribute", derived.target);
            }
            d.revision = bakeRevision(derived);
            bindRevisionLeaves(&d.revision);
            chain.derived.push_back(std::move(d));
        }
        B.chains.push_back(std::move(chain));
    }
    BindPointReads(&B);
}

} // namespace rigExec
