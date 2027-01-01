// RigExecSkinMover: everything about the skin mover.
// A skin mover deforms points by a weighted blend of influence-provider
// matrices, classic-linear or dual-quaternion. This TU owns its revision
// binder, its compile validator, and its parity-oracle branch, and registers
// the row that points at them.
#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExecMath/epsilons.h"

#include "rigExec/api/gfDualQuat.h"

#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/gf/dualQuatd.h"
#include "pxr/usd/usdGeom/pointBased.h"

#include <cmath>

PXR_NAMESPACE_USING_DIRECTIVE

// Relationship names the binders and validators read, interned once:
// building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_relTokens,
    ((influences, rigExec::SchemaAttrText::rigExecInfluences)));

// Interned once: callbacks, binders and validators run on parallel
// lanes, and building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_skinTokens,
    ((influences, rigExec::SchemaAttrText::rigExecInfluences))
    (RigExecControl)
    (RigExecJoint)
    ((skinningMethod, rigExec::SchemaAttrText::rigExecSkinningMethod))
    ((elementSize, rigExec::SchemaAttrText::rigExecElementSize))
    ((jointIndices, rigExec::SchemaAttrText::rigExecJointIndices))
    ((jointWeights, rigExec::SchemaAttrText::rigExecJointWeights))
    (classicLinear));

namespace {
const TfToken _oracleToken0(rigExec::SchemaAttrText::rigExecInfluences);
const TfToken _oracleToken1(rigExec::SchemaAttrText::rigExecJointIndices);
const TfToken _oracleToken2(rigExec::SchemaAttrText::rigExecJointWeights);
const TfToken _oracleToken3(rigExec::SchemaAttrText::rigExecElementSize);
const TfToken _oracleToken4(rigExec::SchemaAttrText::rigExecSkinningMethod);
const TfToken _oracleToken5("classicLinear");

void
_BindSkinMover(const rigExec::RigExecMoverBindContext &ctx)
{
    rigExec::RigExecRevisionBinding &binding = *ctx.binding;
    const UsdPrim &moverPrim = ctx.moverPrim;
    const std::map<SdfPath, SdfPath> &frameChainHeads = ctx.frameChainHeads;
    // Every influence shares the one phase declared on rigExec:influences,
    // and "final" binds each provider's frame-chain head exactly as the
    // matrix mover does for its one.
    binding.influences =
        rigExec::RigExecRelationshipTargets(moverPrim, _relTokens->influences);
    binding.transformPhase =
        rigExec::RigExecPhaseForInput(moverPrim, _relTokens->influences);
    if (binding.transformPhase.kind == rigExec::RigExecReadPhaseKind::Final) {
        for (SdfPath &provider : binding.influences) {
            const auto it = frameChainHeads.find(provider);
            if (it != frameChainHeads.end()) {
                provider = it->second;
            }
        }
    }
}

bool
_ValidateSkinMover(const rigExec::RigExecMoverValidateContext &ctx,
                   std::string *error)
{
    const UsdStageRefPtr &stage = ctx.stage;
    const UsdPrim &prim = ctx.prim;
    const std::vector<SdfPath> &targets = ctx.targets;
    const auto who = [&] { return "SkinMover " + prim.GetPath().GetString(); };
    // The target rules are the matrix mover's: one native points property,
    // because the jointIndices/jointWeights layout is written against one
    // point count and a fan-out would alias it across targets.
    if (targets.size() != 1 || !targets[0].IsPropertyPath() ||
        targets[0].GetNameToken() != "points") {
        *error = who() +
                 ": moves must resolve to exactly one native "
                 "PointBased points property" +
                 (targets.size() == 1
                      ? rigExec::RigExecPointsTargetHint(stage, targets[0])
                      : std::string());
        return false;
    }
    const UsdPrim owner = stage->GetPrimAtPath(targets[0].GetPrimPath());
    if (!owner || !owner.IsA<UsdGeomPointBased>()) {
        *error = who() + ": move target owner is not a stock PointBased prim";
        return false;
    }
    const UsdAttribute targetAttr = stage->GetAttributeAtPath(targets[0]);
    if (!targetAttr ||
        targetAttr.GetTypeName() != SdfValueTypeNames->Point3fArray) {
        *error = who() + ": move target is not an exact point3f[] property";
        return false;
    }

    SdfPathVector influences;
    if (UsdRelationship rel = prim.GetRelationship(_skinTokens->influences)) {
        rel.GetTargets(&influences);
    }
    if (influences.empty()) {
        *error = who() + ": rigExec:influences must name at least one matrix "
                         "provider";
        return false;
    }
    const auto isFrameProvider = [](const TfToken &type) {
        return type == _skinTokens->RigExecControl ||
               type == _skinTokens->RigExecJoint;
    };
    for (const SdfPath &influence : influences) {
        const UsdPrim provider = stage->GetPrimAtPath(influence);
        if (!provider || !isFrameProvider(provider.GetTypeName())) {
            *error = who() + ": rigExec:influences target " +
                     influence.GetString() +
                     " is not a catalogued matrix provider";
            return false;
        }
    }

    // Strict about the method: a declared token the kernel cannot honour is
    // a compile error, never a silent fallback to different maths.
    TfToken method = _skinTokens->classicLinear;
    if (UsdAttribute a = prim.GetAttribute(_skinTokens->skinningMethod)) {
        a.Get(&method);
    }
    if (method != "classicLinear" && method != "dualQuaternion") {
        *error = who() + ": unknown rigExec:skinningMethod '" +
                 method.GetString() + "'";
        return false;
    }

    // The layout is a value, re-validated by the assembler at every
    // evaluation; checking the authored default here is what turns a
    // mis-sized export into a compile diagnostic instead of a silently
    // passed-through mesh.
    int elementSize = 1;
    if (UsdAttribute a = prim.GetAttribute(_skinTokens->elementSize)) {
        a.Get(&elementSize);
    }
    if (elementSize < 1) {
        *error = who() + ": rigExec:elementSize must be at least 1";
        return false;
    }
    VtIntArray indices;
    VtFloatArray weights;
    if (UsdAttribute a = prim.GetAttribute(_skinTokens->jointIndices)) {
        a.Get(&indices);
    }
    if (UsdAttribute a = prim.GetAttribute(_skinTokens->jointWeights)) {
        a.Get(&weights);
    }
    if (indices.size() != weights.size()) {
        *error = who() + ": rigExec:jointIndices length " +
                 std::to_string(indices.size()) +
                 " must equal rigExec:jointWeights length " +
                 std::to_string(weights.size());
        return false;
    }
    VtVec3fArray points;
    if (targetAttr.Get(&points) && !points.empty() &&
        indices.size() != points.size() * size_t(elementSize)) {
        // A UsdSkel rigid binding authors one influence set with constant
        // interpolation; RigExec skin layouts are per point only.
        if (points.size() > 1 && indices.size() == size_t(elementSize)) {
            *error = who() +
                     ": rigExec:jointIndices holds a single influence set "
                     "(constant interpolation, as a UsdSkel rigid binding); "
                     "RigExec needs one set per point, " +
                     std::to_string(points.size()) + " points * elementSize " +
                     std::to_string(elementSize) +
                     " entries. Expand the binding to per-point values";
            return false;
        }
        *error = who() + ": rigExec:jointIndices length " +
                 std::to_string(indices.size()) + " must equal " +
                 std::to_string(points.size()) + " points * elementSize " +
                 std::to_string(elementSize);
        return false;
    }
    const auto point = [&](size_t i) {
        return " (point " + std::to_string(i / size_t(elementSize)) + " of " +
               targets[0].GetPrimPath().GetString() + ")";
    };
    for (size_t i = 0; i < indices.size(); ++i) {
        const int index = indices.AsConst()[i];
        const float weight = weights.AsConst()[i];
        if (index < 0 || size_t(index) >= influences.size()) {
            *error = who() + ": rigExec:jointIndices[" + std::to_string(i) +
                     "] = " + std::to_string(index) + point(i) +
                     " is outside the " + std::to_string(influences.size()) +
                     " influences";
            return false;
        }
        if (!rigExec::RigExecSkinWeightIsUsable(weight)) {
            *error = who() + ": rigExec:jointWeights[" + std::to_string(i) +
                     "] = " + TfStringify(weight) + point(i) +
                     " must be finite and non-negative";
            return false;
        }
    }
    if (ctx.notices && rigExec::RigExecRoundSkinWeights(&weights)) {
        ctx.notices->push_back(
            rigExec::RigExecRoundedSkinLine(prim.GetPath(), targets[0]));
    }
    // RigExec does not normalize: the kernel keeps (1 - sum w) of the entering
    // point, where UsdSkel renormalizes. Say so for imported weights.
    if (ctx.notices && elementSize >= 1) {
        constexpr double kSumTolerance = 1e-3;
        const size_t count = weights.size() / size_t(elementSize);
        size_t offSum = 0, firstOff = 0;
        double firstSum = 0.0;
        for (size_t p = 0; p < count; ++p) {
            double sum = 0.0;
            for (size_t k = 0; k < size_t(elementSize); ++k)
                sum += weights[p * size_t(elementSize) + k];
            // Zero sum: unskinned point.
            if (sum > kSumTolerance && std::abs(sum - 1.0) > kSumTolerance) {
                if (offSum++ == 0) {
                    firstOff = p;
                    firstSum = sum;
                }
            }
        }
        if (offSum) {
            ctx.notices->push_back(
                who() + ": " + std::to_string(offSum) +
                " point(s) have rigExec:jointWeights that do not sum to 1 "
                "(first: point " +
                std::to_string(firstOff) + " sums to " +
                std::to_string(firstSum) +
                "); RigExec does not normalize, so the remainder keeps the "
                "entering position");
        }
    }
    return true;
}

rigExec::RigExecOracleResult
_OracleSkinMover(const rigExec::RigExecMoverOracleContext &ctx)
{
    using rigExec::RigExecOracleResult;
    const rigExec::RigExecOraclePrim &prim = ctx.prim;
    const SdfPath &moverPath = ctx.moverPath;
    const UsdTimeCode time = ctx.time;
    const rigExec::RigExecOracleScene &resolved = ctx.resolved;
    std::vector<std::string> *diagnostics = ctx.diagnostics;
    VtVec3fArray &points = *ctx.points;
    // p' = (1 - sum_k w_k) p + sum_k w_k T_k p per point, in double,
    // read straight off the stage: independent of the skin op and its
    // SIMD kernel on purpose, so parity is a real check.
    SdfPathVector influences;
    if (rigExec::RigExecOracleRelationship rel =
            prim.GetRelationship(_oracleToken0)) {
        rel.GetTargets(&influences);
    }
    const bool final =
        rigExec::RigExecPhaseForInput(prim, _relTokens->influences).kind ==
        rigExec::RigExecReadPhaseKind::Final;
    const auto phase =
        rigExec::RigExecPhaseForInput(prim, _relTokens->influences);
    std::unordered_map<SdfPath, GfMatrix4d, SdfPath::Hash> matrices;
    for (const auto &provider : influences) {
        const auto *value = ctx.phasedMatrix
                                ? ctx.phasedMatrix(provider, phase, moverPath)
                                : nullptr;
        if (value)
            matrices[provider] = *value;
    }
    std::vector<GfMatrix4d> transforms;
    bool failed = false;
    for (const SdfPath &provider : influences) {
        const auto matrixIt = matrices.find(provider);
        if (matrixIt == matrices.end()) {
            diagnostics->push_back("MoverFailed " + moverPath.GetString() +
                                   ": no " + (final ? "final" : "base") +
                                   " matrix provider at " +
                                   provider.GetString());
            failed = true;
            break;
        }
        transforms.push_back(matrixIt->second);
    }
    if (failed) {
        return RigExecOracleResult::PassThrough;
    }
    VtIntArray indices;
    VtFloatArray weights;
    int elementSize = 1;
    TfToken method = _oracleToken5;
    if (const rigExec::RigExecOracleAttribute a =
            prim.GetAttribute(_oracleToken1)) {
        if (!resolved.Get(a.GetPath(), &indices)) {
            a.Get(&indices, time);
        }
    }
    if (const rigExec::RigExecOracleAttribute a =
            prim.GetAttribute(_oracleToken2)) {
        if (!resolved.Get(a.GetPath(), &weights)) {
            a.Get(&weights, time);
        }
    }
    rigExec::RigExecRoundSkinWeights(&weights);
    if (const rigExec::RigExecOracleAttribute a =
            prim.GetAttribute(_oracleToken3)) {
        a.Get(&elementSize, time);
    }
    if (const rigExec::RigExecOracleAttribute a =
            prim.GetAttribute(_oracleToken4)) {
        a.Get(&method, time);
    }
    if (method != "classicLinear" && method != "dualQuaternion") {
        diagnostics->push_back("MoverFailed " + moverPath.GetString() +
                               ": skinning method '" + method.GetString() +
                               "' has no scalar reference kernel");
        return RigExecOracleResult::PassThrough;
    }
    if (elementSize < 1 || transforms.empty() ||
        indices.size() != weights.size() ||
        indices.size() != points.size() * size_t(elementSize)) {
        diagnostics->push_back(
            "MoverFailed " + moverPath.GetString() +
            ": jointIndices/jointWeights layout does not match "
            "the target's point count");
        return RigExecOracleResult::PassThrough;
    }
    VtVec3fArray next = points;
    bool degenerate = false;
    if (method == "dualQuaternion") {
        // Independent DQS reference, written from the rule rather
        // than taken from the kernel. Every influence is split into
        // a pre-rotation stretch S_j and a rigid motion by the
        // library's polar split (the one piece shared with the
        // kernel: Gf's Factor is a Gram-Schmidt split that
        // legitimately disagrees with it under shear). Per point:
        // the pivot is the largest-weight slot; every influence
        // whose rotation opposes the pivot's is negated; the
        // complement 1 - sum w enters as the identity; the stretch
        // is sum w_j S_j + (1 - sum w) I; the sum is normalised
        // once; p' = (p S) rotated and translated. Accumulation,
        // normalisation and the point transform are Pixar's
        // GfDualQuatd, whose formulas differ from dualQuat.cpp's.
        std::vector<GfDualQuatd> rigid;
        std::vector<GfMatrix3d> stretch;
        for (const GfMatrix4d &t : transforms) {
            const rigExec::RigExecScaledDualQuat sdq =
                rigExec::RigExecScaledDualQuatFromMatrix(t);
            rigid.emplace_back(sdq.rigid.real, sdq.rigid.dual);
            stretch.push_back(sdq.stretch);
        }
        for (size_t i = 0; i < points.size() && !failed; ++i) {
            int pivot = -1;
            float pivotWeight = -1.0f;
            for (int k = 0; k < elementSize; ++k) {
                const size_t slot = i * size_t(elementSize) + size_t(k);
                const int j = indices[slot];
                const float w = weights[slot];
                if (j < 0 || size_t(j) >= transforms.size() ||
                    !std::isfinite(w) || w < 0.0f) {
                    failed = true;
                    break;
                }
                if (pivotWeight < w) {
                    pivotWeight = w;
                    pivot = j;
                }
            }
            if (failed) {
                break;
            }
            const GfQuatd pivotReal = rigid[pivot].GetReal();
            GfDualQuatd sum = GfDualQuatd::GetZero();
            GfMatrix3d s(0.0);
            double total = 0.0;
            for (int k = 0; k < elementSize; ++k) {
                const size_t slot = i * size_t(elementSize) + size_t(k);
                const int j = indices[slot];
                const double w = weights[slot];
                if (w == 0.0) {
                    continue;
                }
                const double signedW =
                    GfDot(rigid[j].GetReal(), pivotReal) < 0.0 ? -w : w;
                sum += rigid[j] * signedW;
                s += stretch[j] * w;
                total += w;
            }
            const double complement = 1.0 - total;
            if (complement != 0.0) {
                const GfDualQuatd identity = GfDualQuatd::GetIdentity();
                const double signedW =
                    GfDot(identity.GetReal(), pivotReal) < 0.0 ? -complement
                                                               : complement;
                sum += identity * signedW;
                s += GfMatrix3d(1.0) * complement;
            }
            if (sum.Normalize().first < rigExec::RigExecDualQuatEpsilon) {
                degenerate = true;
                break;
            }
            next[i] = GfVec3f(sum.Transform(GfVec3d(points[i]) * s));
        }
    } else {
        for (size_t i = 0; i < points.size() && !failed; ++i) {
            const GfVec3d p(points[i]);
            GfVec3d sum(0.0);
            double total = 0.0;
            for (int k = 0; k < elementSize; ++k) {
                const size_t slot = i * size_t(elementSize) + size_t(k);
                const int j = indices[slot];
                const float w = weights[slot];
                if (j < 0 || size_t(j) >= transforms.size() ||
                    !std::isfinite(w) || w < 0.0f) {
                    failed = true;
                    break;
                }
                if (w == 0.0f) {
                    continue;
                }
                sum += transforms[j].TransformAffine(p) * double(w);
                total += w;
            }
            next[i] = GfVec3f(p * (1.0 - total) + sum);
        }
    }
    if (failed) {
        diagnostics->push_back(
            "MoverFailed " + moverPath.GetString() +
            ": jointIndices out of range or jointWeights not finite "
            "and non-negative");
        return RigExecOracleResult::PassThrough;
    }
    if (degenerate) {
        diagnostics->push_back(
            "MoverFailed " + moverPath.GetString() +
            ": degenerate dual-quaternion blend (over-driven "
            "weights cancelled the rotation)");
        return RigExecOracleResult::PassThrough;
    }
    points = next;
    return RigExecOracleResult::Blend;
}

rigExec::RigExecMoverHandler
_MakeHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecSkinMover,
        &rigExec::RigExecFixedMoverOp<rigExec::RigExecRevisionOp::Skin>,
        rigExec::RigExecMoverDomain::Points);
    handler.customTargetValidation = true;
    handler.frameRelationships = {rigExec::SchemaAttrText::rigExecInfluences};
    handler.transformRelationship = rigExec::SchemaAttrText::rigExecInfluences;
    // The four the layout is built from: the two arrays, the element size
    // and the method. inputs:enabled and inputs:defaultWeight are excluded:
    // read per frame.
    handler.layoutAttributes = {
        _skinTokens->jointIndices, _skinTokens->jointWeights,
        _skinTokens->elementSize, _skinTokens->skinningMethod};
    handler.bind = &_BindSkinMover;
    handler.validate = &_ValidateSkinMover;
    handler.oracle = &_OracleSkinMover;
    return handler;
}

} // namespace

RIGEXEC_REGISTER_MOVER(_MakeHandler());
