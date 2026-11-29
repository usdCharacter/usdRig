#include "rigExecSchema/schemaNames.h"
#include "rigExecMath/blendLayoutKernel.h"
#include "rigExecMath/moverTransformKernel.h"
// Compiled revision bindings, typed leaves and pure revision kernels.
#ifndef RIGEXEC_MOVER_GRAPH_H
#define RIGEXEC_MOVER_GRAPH_H

#include "rigExec/internal/bodyPurity.h"
#include "rigExec/internal/moverGraphCaches.h"
#include "rigExec/internal/moverGraphTypes.h"
#include "rigExec/internal/moverPacket.h"
#include "rigExec/api/types.h"

#include "rigExecMath/simdKernels.h"
#include "rigExecMath/smoothKernel.h"
#include "rigExecMath/solvers.h"
#include "rigExecMath/surfaceKernelCache.h"
#include "rigExecMath/wireKernelCache.h"

#include "pxr/base/tf/span.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/value.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/object.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/timeCode.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <typeinfo>
#include <unordered_map>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

template <class Point> struct RigExecSparseWalkMemo;

/// The read phase declared for \p property: its rigExecReadPhase metadata,
/// or Base when none is authored.
///
/// Metadata is the only way to declare one; no schema attribute stands in
/// for it. Returns false and fills \p error on an unparseable authored
/// value; an absent declaration is Base and true.
bool RigExecResolveReadPhase(const UsdObject &property, RigExecReadPhase *phase,
                             std::string *error);

/// The compiled rig skin layout of \p moverPrim, through \p cache.
///
/// The one call a dynamic frame makes that takes a lock
/// (RigExecSkinTopologyCache's, held across the build). A null return is the
/// cache's remembered REFUSAL: the layout can move within the compiled rig, so the
/// packet must read the arrays per frame. The baked program and its frozen
/// jobs never call it.
std::shared_ptr<const RigExecSkinTopology> RigExecResolveSkinTopology(
    const UsdPrim &moverPrim, size_t influenceCount, UsdTimeCode time,
    const RigExecResolvedInputs *resolved, RigExecSkinTopologyCache *cache);

/// Whether \p moverPrim's skin layout is compiled rig state: none of
/// rigExec:jointIndices, rigExec:jointWeights and rigExec:elementSize might
/// vary with time or has an authored connection. The question
/// RigExecResolveSkinTopology asks wherever the cache is refilled. Reads the
/// stage: owning thread only.
bool RigExecSkinLayoutIsFixed(const UsdPrim &moverPrim);

/// RigExecSkinLayoutIsFixed's two halves. The topology half asks it of
/// rigExec:jointIndices and rigExec:elementSize, whose authored edits
/// rebuild the program, so a program asks it once, at Build; the weights
/// half asks it of rigExec:jointWeights, a per-frame value whose edits do
/// not. Their conjunction is RigExecSkinLayoutIsFixed. Owning thread only.
bool RigExecSkinLayoutTopologyIsFixed(const UsdPrim &moverPrim);
bool RigExecSkinLayoutWeightsAreFixed(const UsdPrim &moverPrim);

/// Fills \p topology from a skin layout's arrays and element size against an
/// influence table of \p influenceCount entries: the copies, then the shape,
/// index range and weight checks of RigExecSkinLayout::Validate, which set
/// `pointCount` and `validated` only as far as they pass. The influence
/// matrices are the caller's to check per frame. Pure: no stage, no lock.
void RigExecBuildSkinTopology(TfSpan<const int> indices,
                              TfSpan<const float> weights, int elementSize,
                              size_t influenceCount,
                              RigExecSkinTopology *topology);

/// Resolves a mover's side-input bindings from the authored stage.
///
/// \p frameChainHeads maps a transform provider to its final frame-chain head,
/// which is what a "final" read phase selects; an empty map resolves every
/// phase to the authored provider. Pure resolution: reads the stage, authors
/// nothing.
RigExecRevisionBinding RigExecResolveRevisionBinding(
    const UsdPrim &moverPrim, const SdfPath &target,
    const std::map<SdfPath, SdfPath> &frameChainHeads);

/// The revision op a mover's schema type performs, or nullopt when the type is
/// not a point-chain mover.
std::optional<RigExecRevisionOp>
RigExecRevisionOpForSchema(const TfToken &schemaType, const TfToken &curveMode);

/// Assembles a matrix mover's parameter packet.
///
/// \p transform and \p weights are the already-evaluated results of the
/// providers named by the revision binding. A null transform fails the
/// application. Null weights mean no object is bound, so the assembler reads
/// inputs:defaultWeight and synthesizes the common constant envelope.
/// The kind token an assembled packet carries for op (the table the
/// revision guard and kernel entry read).
const TfToken &RigExecRevisionKindToken(RigExecRevisionOp op);

RigExecMoverParameters RigExecAssembleMatrixParameters(
    const UsdPrim &moverPrim, const GfMatrix4d *transform,
    const RigExecWeightPacket *weights,
    UsdTimeCode time = UsdTimeCode::Default(),
    const RigExecResolvedInputs *resolved = nullptr);

/// Assembles a skin mover's parameter packet.
///
/// \p influenceTransforms are the already-evaluated computeMatrix results of
/// the providers named by rigExec:influences, in that order; null fails the
/// application. The per-point layout (rigExec:jointIndices, jointWeights,
/// elementSize) and the method token are static reads off the mover prim at
/// \p time -- unless \p topologyCache is given, in which case the layout is
/// resolved through it once per rig compilation and carried in the packet by handle.
/// The caller passes a cache only when Compile established that the layout
/// cannot change within the compiled rig. The packet is valid only when the layout
/// indexes the influence table in range with finite non-negative weights, so
/// the kernel never has to guard an element; the point-count half of the
/// check happens in the kernel, which is the first place the count is known.
RigExecMoverParameters RigExecAssembleSkinParameters(
    const UsdPrim &moverPrim,
    const std::vector<GfMatrix4d> *influenceTransforms,
    const RigExecWeightPacket *weights,
    UsdTimeCode time = UsdTimeCode::Default(),
    const RigExecResolvedInputs *resolved = nullptr,
    RigExecSkinTopologyCache *topologyCache = nullptr,
    const std::shared_ptr<const RigExecSkinTopology> *resolvedTopology =
        nullptr);

/// Derives a mover's status from its packet: disabled and failed
/// movers both pass their preceding revision through, and a failure records the
/// first bad canonical address.
RigExecMoverStatus
RigExecStatusForParameters(const RigExecMoverParameters &parameters,
                           const SdfPath &moverPath);
/// The same, with the mover's path already spelled: a step body passes the
/// text Build captured rather than asking SdfPath for it.
RigExecMoverStatus
RigExecStatusForParameters(const RigExecMoverParameters &parameters,
                           const std::string &moverText);

inline GfVec3d
RigExecFrameScale(const GfMatrix4d &frame)
{
    return RigExecFrameScaleT<GfVec3d>(frame);
}

inline GfMatrix4d
RigExecMeasureInSpace(const GfMatrix4d &transform, const GfMatrix4d &space)
{
    return RigExecMeasureInSpaceT(transform, space);
}

inline GfMatrix4d
RigExecMeasureFromReference(const GfMatrix4d &transform,
                            const GfMatrix4d &reference)
{
    return RigExecMeasureFromReferenceT(transform, reference);
}

inline GfMatrix4d
RigExecMeasureInPosedSpace(const GfMatrix4d &transform, const GfMatrix4d &space)
{
    return RigExecMeasureInPosedSpaceT(transform, space);
}

/// The offset a cluster applies in the frame its points are in
/// (RigExecClusterInPointFrameT).
inline GfMatrix4d
RigExecClusterInPointFrame(const GfMatrix4d &m, const GfMatrix4d &space,
                           bool posedPoints, const GfMatrix4d *carry = nullptr)
{
    return RigExecClusterInPointFrameT<GfVec3d>(m, space, posedPoints, carry);
}

/// Carries a transform-driven wire's two control polygons into the frame
/// its POINTS are already in. The wire's counterpart of
/// RigExecClusterInPointFrame: the same correction, applied to a
/// difference vector instead of an offset matrix.
///
/// The applier adds `posed(u) - rest(u)`, and for a driver measured as
/// `T * S^-1` that difference is master-invariant by construction: under a
/// master motion M both T and S pick up M and it cancels. The control
/// points the driver is applied to are the curve's AUTHORED ones, so the
/// delta is computed wholly in the uncarried frame -- and then added to
/// points a skin has already carried by M:
///
///     gets    p*M + d
///     wants   (p + d)*M  =  p*M + d*M_linear
///
/// A translation leaves a difference vector alone, which is why this is
/// invisible under a moved master and shows only under a rotated or
/// scaled one. Transforming BOTH polygons by the carry makes the kernel's
/// difference `d*M_linear`: the translation cancels in the subtraction,
/// and NURBS evaluation commutes with an affine map because the basis is
/// a partition of unity, so Evaluate(carried CVs) == carry(Evaluate(CVs)).
/// The bind table (u, d) was measured against the authored rest curve and
/// stays valid, because the carry moves both curves equally. Without the
/// carry, wires under a turned master leave a non-rigid residual; with it,
/// the rig is rigid to the floor every other mover leaves.
///
/// Same guard rule as the cluster: called when a carry was NAMED, never because
/// it is identity. A named carry already holds the master's scale, so the
/// scale-only correction an uncarried posed wire gets (its displacement
/// multiplied by the measuring space's scale) is NOT applied beside it; the two
/// never compose.
inline void
RigExecCarryWireCurves(std::vector<GfVec3f> *rest, std::vector<GfVec3f> *posed,
                       const GfMatrix4d &carry)
{
    for (GfVec3f &p : *rest) {
        p = GfVec3f(carry.TransformAffine(GfVec3d(p)));
    }
    for (GfVec3f &p : *posed) {
        p = GfVec3f(carry.TransformAffine(GfVec3d(p)));
    }
}

/// How a transform-driven wire measures its drivers.
///
/// \p posedPoints is rigExec:pointFrame == "posed" (the wire runs after a
/// skin on its target), \p posedDelta is rigExec:driverDeltaFrame ==
/// "posed" (the offset is applied in the space's current frame), and
/// \p carry is rigExec:space's computeMatrix, or null when none is named.
struct RigExecWireDriverFrame {
    bool posedPoints = false;
    bool posedDelta = false;
    const GfMatrix4d *carry = nullptr;
};

/// One driver's offset from its space, as a wire applies it.
///
/// "local" is RigExecMeasureInSpace and "posed" RigExecMeasureInPosedSpace.
/// When either frame option is posed and the space carries a scale, both
/// matrices are unscaled first so the offset is measured in the asset's own
/// units; \p spaceScale receives that scale for the posed-point correction.
/// A wire asking for neither keeps the plain measurement bit for bit. The
/// runtime twin is the `measured` lambda in RrGeoAssembleWire.
inline GfMatrix4d
RigExecMeasureWireDriver(const GfMatrix4d &transform, const GfMatrix4d &space,
                         const RigExecWireDriverFrame &frame,
                         GfVec3d *spaceScale)
{
    const GfVec3d k = RigExecFrameScale(space);
    if (spaceScale) {
        *spaceScale = k;
    }
    if ((frame.posedPoints || frame.posedDelta) &&
        k != GfVec3d(1.0, 1.0, 1.0)) {
        GfMatrix4d unscale(1.0);
        unscale.SetScale(GfVec3d(1.0 / k[0], 1.0 / k[1], 1.0 / k[2]));
        const GfMatrix4d unscaledTransform = transform * unscale;
        const GfMatrix4d unscaledSpace = space * unscale;
        return frame.posedDelta
                   ? RigExecMeasureInPosedSpace(unscaledTransform,
                                                unscaledSpace)
                   : RigExecMeasureInSpace(unscaledTransform, unscaledSpace);
    }
    return frame.posedDelta ? RigExecMeasureInPosedSpace(transform, space)
                            : RigExecMeasureInSpace(transform, space);
}

/// Poses a transform-driven wire's control polygon from its provider table.
///
/// \p table holds the driver transforms, then their spaces, then the base
/// transforms, then their spaces (counts \p t, \p s, \p bt, and the rest).
/// \p restPoints is the authored polygon on input and the base-moved rest
/// polygon on output; \p auxPoints receives the posed polygon. A posed wire
/// with no carry has its displacement multiplied by the space's scale; one
/// with a carry has both polygons carried instead (RigExecCarryWireCurves).
/// Shared by native and frozen parameter assembly; the runtime applies the
/// same measurement and per-call selected-pair cache.
inline void
RigExecPoseWireDrivers(const std::vector<GfMatrix4d> &table, size_t t, size_t s,
                       size_t bt, const VtFloatArray &weights,
                       const VtFloatArray &baseWeights,
                       const RigExecWireDriverFrame &frame,
                       std::vector<GfVec3f> *restPoints,
                       std::vector<GfVec3f> *auxPoints)
{
    const size_t bs = table.size() - t - s - bt;
    const auto pick = [](size_t count, size_t j) {
        return count <= 1 ? size_t(0) : j % count;
    };
    // One driver/space pair serves most CVs, so each selected pair's
    // measured matrix and scale compute once per call: the measurement
    // inverts the space, and a linear scan over the few distinct pairs
    // is nothing beside that. Shared by the base-motion and driver
    // arms; spaceless pairs are a table read and skip the cache.
    struct _MeasuredWirePair {
        size_t driver;
        size_t space;
        GfMatrix4d m;
        GfVec3d scale;
    };
    std::vector<_MeasuredWirePair> measuredCache;
    const auto measured = [&](size_t first, size_t count, size_t spaceFirst,
                              size_t spaceCount, size_t j,
                              GfVec3d *spaceScale) {
        const size_t ti = first + pick(count, j);
        if (spaceCount == 0) {
            return table[ti];
        }
        const size_t si = spaceFirst + pick(spaceCount, j);
        for (const _MeasuredWirePair &hit : measuredCache) {
            if (hit.driver == ti && hit.space == si) {
                if (spaceScale) {
                    *spaceScale = hit.scale;
                }
                return hit.m;
            }
        }
        GfVec3d scale(1.0, 1.0, 1.0);
        GfMatrix4d m =
            RigExecMeasureWireDriver(table[ti], table[si], frame, &scale);
        if (spaceScale) {
            *spaceScale = scale;
        }
        measuredCache.push_back({ti, si, m, scale});
        return m;
    };
    const bool carried = frame.posedPoints && frame.carry;
    auxPoints->resize(restPoints->size());
    for (size_t j = 0; j < restPoints->size(); ++j) {
        GfVec3f &rest = (*restPoints)[j];
        // A base motion moves the curve AND its rest: the wire then deforms
        // by the driver's motion on top of it.
        if (bt > 0) {
            const GfMatrix4d b =
                measured(t + s, bt, t + s + bt, bs, j, nullptr);
            const float wb = baseWeights.empty()
                                 ? 1.0f
                                 : baseWeights[pick(baseWeights.size(), j)];
            const GfVec3f moved(b.TransformAffine(GfVec3d(rest)));
            rest = rest + (moved - rest) * wb;
        }
        GfVec3d scale(1.0, 1.0, 1.0);
        const GfMatrix4d m = measured(0, t, t, s, j, &scale);
        const float w =
            weights.empty() ? 1.0f : weights[pick(weights.size(), j)];
        const GfVec3f moved(m.TransformAffine(GfVec3d(rest)));
        GfVec3f displacement = (moved - rest) * w;
        if (frame.posedPoints && !carried) {
            displacement = GfVec3f(displacement[0] * float(scale[0]),
                                   displacement[1] * float(scale[1]),
                                   displacement[2] * float(scale[2]));
        }
        (*auxPoints)[j] = rest + displacement;
    }
    if (carried) {
        RigExecCarryWireCurves(restPoints, auxPoints, *frame.carry);
    }
}

/// RIGEXEC_ENABLE_SIMD (default true), read once when the library loads.
/// The kernels below take the choice as \p useSimd, so a step body passes
/// its program's copy and reads neither the environment nor a static; every
/// caller starts from this answer, so all paths make the same choice.
bool RigExecSimdEnabled();

/// Constructs this file's token tables on the calling thread. Build calls it
/// so that their lazy construction, which builds tokens from text, never runs
/// first on a worker.
void RigExecRevisionKernelTouchTokens();

/// The half of a skin packet's whole-array validation that does NOT
/// depend on the influence matrices: the element shape, the index range and
/// the weights, against \p pointCount points.
///
/// Split out because the two halves are decided in different places once a
/// revision is chunked -- the layout is static for the frame and the matrices
/// are the last thing the pose walk produces -- and because ANDing the two
/// gives exactly the boolean the unsplit check gives.
bool RigExecSkinLayoutIsUsable(const RigExecMoverParameters &p,
                               size_t pointCount);

/// The other half: every influence matrix finite and affine.
bool RigExecSkinTransformsAreUsable(const GfMatrix4d *transforms, size_t count);

/// Sets \p binding's recomputed-normals layout from the winning normals
/// attribute \p target (primvars:normals over normals on a mesh): one value
/// per corner for faceVarying, negated for a leftHanded \p orientation. False
/// with the refusal in \p why for indexed normals or an interpolation other
/// than vertex, varying or faceVarying. Every compiler calls this one rule.
bool RigExecResolveNormalsLayout(const SdfPath &target,
                                 const TfToken &interpolation, bool indexed,
                                 const TfToken &orientation,
                                 RigExecRevisionBinding *binding,
                                 std::string *why);

/// Attaches the vertex-normal walk of a static topology to \p binding. Call
/// only when the topology cannot change without a recompile: the kernel
/// trusts it and checks only its sizes.
void RigExecAttachNormalsTopology(RigExecRevisionBinding *binding,
                                  size_t pointCount, const VtIntArray &counts,
                                  const VtIntArray &indices);

/// Whether \p envelope makes the "apply once" blend the identity, so the
/// copy of the preceding revision, the resolved envelope array and the blend
/// loop are all dead work.
///
/// RigExecBlendEnvelope's `weight >= 1` branch returns the candidate itself,
/// with no arithmetic, and RigExecWeightPacket::ResolveAll can only answer 1
/// for every element of a constant packet carrying no values, no indices and
/// a range policy it accepts. This is the packet EVERY unweighted mover gets,
/// because it is what inputs:defaultWeight synthesizes.
///
/// ONE definition, called by the mover-graph revision node and by the baked
/// geometry loop: two hand-copied predicates could disagree about when the
/// skip is safe, and the only rigs that would show it are the ones no
/// fixture happened to have (a partial constant envelope on a skin mover).
bool RigExecEnvelopeIsFullStrength(const RigExecWeightPacket &envelope);

/// A revision's apply-or-fail answer, decided from its packet before any
/// point is written. `Refuses`: the kernel refuses the packet. `Applies`: it
/// applies it, and nothing after its validation can refuse. `Deferred`: only
/// running the kernel answers, because its acceptance reads what it computes
/// (External's finite-output check, a surface-frame transport, a
/// dual-quaternion blend) or no validation is factored for the operation.
enum class RigExecRevisionAcceptance : uint8_t {
    Refuses = 0,
    Applies = 1,
    Deferred = 2,
};

/// The skinning arithmetic \p p names. Unknown fails the application; a dual-quaternion blend can
/// still fail at a vertex, a linear blend cannot.
enum class RigExecSkinMethod : uint8_t {
    Unknown,
    ClassicLinear,
    DualQuaternion,
};
RigExecSkinMethod RigExecSkinMethodOf(const RigExecMoverParameters &p);

/// Whether \p p's packet keeps every point whose resolved envelope weight is
/// <= 0 at its entering bytes: a valid sparse envelope with a zero default
/// on Matrix, Wire, Lattice, a classicLinear
/// Skin or a target-space BlendShape. The kernel half of a group gate.
bool RigExecRevisionGateHolds(RigExecRevisionOp op,
                              const RigExecMoverParameters &p);

/// A provider's asset frame from its rest landmarks and a rest->pose map:
/// row-vector frame = rest * M. Identity rest landmarks give M itself.
GfMatrix4d RigExecWorldFromRest(const std::array<GfVec3d, 4> &restPoints,
                                const GfMatrix4d &restToPose);

/// Reads (and records, for the bake) what \p op needs off the stage,
/// through the generation's resolved inputs where the live assemblers do.
void RigExecReadProjectorTarget(const UsdPrim &projectorPrim,
                                RigExecRevisionOp op,
                                const RigExecRevisionBinding &binding,
                                const RigExecResolvedInputs *resolved,
                                UsdTimeCode time, RigExecProjectorReads *reads);

/// Runs a surface projector target (SurfaceProjector or ShaderDials) on its
/// gathered reads: the shared kernel on \p finalPoints against the authored
/// \p basePoints. False, with diagnostics, when no matrix is published.
/// \p who is the mover's path text the diagnostics name; a step body passes
/// the text Build spelled.
bool RigExecRunProjectorTarget(
    RigExecRevisionOp op, const RigExecRevisionBinding &binding,
    const RigExecSurfaceProjectorFrames &frames,
    const RigExecProjectorReads &reads, const std::vector<GfVec3f> &basePoints,
    const std::vector<GfVec3f> &finalPoints, const std::string &who,
    GfMatrix4d *matrix, std::vector<std::string> *diagnostics,
    RigExecSurfaceKernelCache<GfVec3f, GfVec3d> *cache = nullptr);

/// Sums blend channels into dense per-point deltas against \p base:
/// deltas derive against the authored base, never the preceding
/// revision, and each channel's weight is clamped to [0, lastActivation] then
/// interpolated between the bracketing samples.
///
/// Shared by the mover-owned computeMoverParameters kernel and by
/// RigExecRigEvaluator, which assembles the same packet from tapped channels
/// with no derived stage. One definition, so the two cannot drift.
///
/// Returns false on a structural error -- a channel with no samples, a
/// non-finite, non-positive or repeated activation, or a sample whose
/// point count disagrees with \p base -- which fails the mover atomically
/// rather than applying a partial blend. Nonfinite channel weights contribute zero.
bool RigExecSumBlendChannels(const std::vector<RigExecBlendChannel> &channels,
                             const std::vector<GfVec3f> &base,
                             std::vector<GfVec3f> *deltas);
bool RigExecSumBlendChannels(const std::vector<RigExecBlendChannel> &channels,
                             const GfVec3f *base, size_t baseCount,
                             std::vector<GfVec3f> *deltas);

/// Assembles any revision's parameter packet without a derived stage.
///
/// Static inputs
/// (strength, divisions, mode, topology, cage and bind arrays) are read from the
/// authored stage through \p binding; dynamic ones arrive in \p values.
/// \p time is the evaluation time for every static scene read the packet
/// needs (cage, surface, topology, bind coords, strength, enable); passing
/// anything but the evaluation time diverges on animated input.
RigExecMoverParameters
RigExecAssembleParameters(const UsdPrim &moverPrim, RigExecRevisionOp op,
                          const RigExecRevisionBinding &binding,
                          const RigExecProviderValues &values,
                          UsdTimeCode time = UsdTimeCode::Default());

/// Whether \p role reads topology, which is compiled rig state: a skin's
/// jointIndices and elementSize, a mesh's face counts and indices, a
/// lattice's divisions, a wire curve's order and knots, a delta mush's
/// explicit edges and a surface snap's explicit triangles. An authored edit to
/// such a path rebuilds the program, so inside one program its read moves
/// only with the time (an attribute that varies), an interactive override
/// on one of its hops, or a rebind.
bool RigExecRevisionLeafRoleIsTopology(RigExecRevisionLeafRole role);

/// Whether RigExecAssembleFromLeaves covers \p op: every operation. A
/// projector's matrix targets read through
/// RigExecReadProjectorTargetFromLeaves, and an external mover is assembled
/// by its op binder.
bool RigExecRevisionOpAssemblesFromLeaves(RigExecRevisionOp op);

/// Whether the baked program runs \p op in a point chain, or with
/// \p derived in a derived chain (RigExecBakedProgram::IsBakeable).
bool RigExecRevisionOpBakes(RigExecRevisionOp op, bool derived);

/// Whether the frozen executor runs \p op in a point chain, or with
/// \p derived in a derived chain (RigExecCanFreezeProgram).
bool RigExecRevisionOpFreezes(RigExecRevisionOp op, bool derived);

/// Declares every read RigExecAssembleParameters can make for \p op on the
/// mover at \p moverPath -- a superset of what one call reads, whichever
/// branch its values take -- with the read site's flavour, time policy and
/// fallback. Declares nothing when \p op is not covered. Stage-free.
void RigExecDeclareRevisionLeaves(RigExecRevisionOp op,
                                  const SdfPath &moverPath,
                                  const RigExecRevisionBinding &binding,
                                  RigExecRevisionLeafDecl *decl);

/// Declares the three reads of the skin mover at \p moverPath's layout, as
/// RigExecResolveSkinTopology makes them: rigExec:jointIndices and
/// rigExec:jointWeights through the overlay at their exact paths then raw,
/// and rigExec:elementSize resolved then raw, over 1 (roles JointIndices,
/// JointWeights and ElementSize). `assembles` stays false. Stage-free.
void RigExecDeclareSkinLayoutLeaves(const SdfPath &moverPath,
                                    RigExecRevisionLeafDecl *decl);

/// The value \p key's read site answers at \p time (Default for an
/// AtDefault key) through \p resolved, or the key's fallback when it finds
/// nothing. \p attribute is the attribute at the key's path, invalid when
/// none stands there. A non-empty \p upstream is the upstream layer: every
/// stage read a connection-following flavour (and its head fallback) makes
/// answers from it first (GetAttributeOverStageLayer); Raw and
/// OverlayThenRaw reads never consult it. Reads the stage: owning thread
/// only.
VtValue RigExecSampleRevisionLeaf(
    const RigExecRevisionLeafKey &key, const UsdAttribute &attribute,
    const RigExecResolvedInputs *resolved, UsdTimeCode time,
    const std::map<SdfPath, VtValue> *upstream = nullptr);

/// The attributes \p key's read can reach from \p attribute: the attribute
/// itself, and for a connection-following flavour every hop of the
/// single-connection walk RigExecResolvedInputs::GetAttribute takes. Sets
/// \p varying when the read is at the time and some hop's value might vary
/// with it. Reads the stage: owning thread only.
void RigExecRevisionLeafHops(const RigExecRevisionLeafKey &key,
                             const UsdAttribute &attribute,
                             std::vector<SdfPath> *hops, bool *varying);

/// RigExecAssembleParameters for a covered operation, from sampled leaves:
/// the same arms, gates and order, with every stage read replaced by its
/// leaf. Reads no stage, takes no lock and builds no token from text.
/// \p values carries the provider values as for the stage assembler; its
/// `resolved` and `skinTopologyCache` are not read.
RigExecMoverParameters RigExecAssembleFromLeaves(
    RigExecRevisionOp op, const RigExecRevisionBinding &binding,
    const RigExecRevisionLeafView &leaves, const RigExecProviderValues &values);

/// RigExecReadProjectorTarget over sampled leaves: the same reads, each
/// answered by its leaf. The caller holds a valid projector prim (the
/// program refuses a missing one at Build). Reads no stage.
void RigExecReadProjectorTargetFromLeaves(RigExecRevisionOp op,
                                          const RigExecRevisionBinding &binding,
                                          const RigExecRevisionLeafView &leaves,
                                          RigExecProjectorReads *reads);

} // namespace rigExec

#endif // RIGEXEC_MOVER_GRAPH_H
