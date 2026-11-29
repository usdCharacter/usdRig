// Tests for the compiled mover graph (spec §7.2).
// Three halves, really: the revision ops themselves (every operation,
// composition, weighting, cardinality guards, pass-through paths); the binding
// resolution that replaces compiler-authored rigExec:resolved* wiring with
// build-time path choices; and packet assembly from provider values, which is
// what lets a revision run with no derived stage in existence.
#include "rigExec/internal/moverGraph.h"
#include "rigExec/api/types.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecMath/latticeKernel.h"
#include "rigExecMath/pointBlocks.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

using rigExec::RigExecAssembleMatrixParameters;
using rigExec::RigExecAssembleParameters;
using rigExec::RigExecMoverParameters;
using rigExec::RigExecMoverStatus;
using rigExec::RigExecResolveRevisionBinding;
using rigExec::RigExecRevisionBinding;
using rigExec::RigExecRevisionOp;
using rigExec::RigExecRevisionOpForSchema;
using rigExec::RigExecStatusForParameters;
using rigExec::RigExecWeightPacket;

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::printf("FAILED: %s (line %d)\n", #cond, __LINE__);            \
            ++failures;                                                        \
        }                                                                      \
    } while (0)

static RigExecMoverParameters
MakeMatrixParams(const GfVec3d &translate, float weight)
{
    RigExecMoverParameters params;
    params.valid = true;
    params.kind = TfToken("matrix");
    params.transform = GfMatrix4d(1.0);
    params.transform.SetTranslate(translate);
    params.weights.representation = TfToken("constant");
    params.weights.defaultWeight = weight;
    params.weights.valid = true;
    return params;
}

// The bindings are pure path resolution. These assert the resolver
// reproduces each one, so the graph can build the edge without anything
// being authored.
static void
TestRevisionBindingResolution()
{
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    const SdfPath target("/Asset/Geom/M.points");
    stage->DefinePrim(SdfPath("/Asset/Geom/M"), TfToken("Mesh"));

    // Matrix: base phase binds the authored provider.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Skin"),
                                          TfToken("RigExecMatrixMover"));
        mover.CreateRelationship(TfToken("rigExec:transform"))
            .SetTargets({SdfPath("/Asset/Rig/Joints/J")});
        mover.CreateRelationship(TfToken("rigExec:weightObject"))
            .SetTargets({SdfPath("/Asset/Rig/Weights/W")});

        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        CHECK(b.transform == SdfPath("/Asset/Rig/Joints/J"));
        CHECK(b.weightObject == SdfPath("/Asset/Rig/Weights/W"));

        // "final" swaps in the provider's frame-chain head instead.
        CHECK(mover.GetRelationship(TfToken("rigExec:transform"))
                  .SetMetadata(TfToken(rigExec::RigExecReadPhaseMetadataName),
                               std::string("final")));
        const std::map<SdfPath, SdfPath> heads = {
            {SdfPath("/Asset/Rig/Joints/J"), SdfPath("/Asset/Gen/Head")}};
        const RigExecRevisionBinding f =
            RigExecResolveRevisionBinding(mover, target, heads);
        CHECK(f.transform == SdfPath("/Asset/Gen/Head"));
    }

    // Smooth: fixed adjacency comes from the destination's own topology.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Relax"),
                                          TfToken("RigExecSmoothMover"));
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        CHECK(b.topologyCounts == SdfPath("/Asset/Geom/M.faceVertexCounts"));
        CHECK(b.topologyIndices == SdfPath("/Asset/Geom/M.faceVertexIndices"));
    }

    // Lattice: a cage prim binds to its .points by the standard rule.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Bulge"),
                                          TfToken("RigExecLatticeMover"));
        mover.CreateRelationship(TfToken("rigExec:cage"))
            .SetTargets({SdfPath("/Asset/Rig/Cage")});
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        CHECK(b.cagePoints == SdfPath("/Asset/Rig/Cage.points"));
        CHECK(b.base == target);
    }

    // Surface: driver points and topology from the surface prim.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Drape"),
                                          TfToken("RigExecSurfaceMover"));
        mover.CreateRelationship(TfToken("rigExec:surface"))
            .SetTargets({SdfPath("/Asset/Geom/S")});
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        CHECK(b.surfacePoints == SdfPath("/Asset/Geom/S.points"));
        CHECK(b.topologyCounts == SdfPath("/Asset/Geom/S.faceVertexCounts"));
    }

    // Blend: channels are sorted (target-list order is non-semantic).
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Face"),
                                          TfToken("RigExecBlendShapeMover"));
        mover.CreateRelationship(TfToken("rigExec:blendInputs"))
            .SetTargets(
                {SdfPath("/Asset/Rig/B/Smile"), SdfPath("/Asset/Rig/B/Brow")});
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        CHECK(b.blendInputs.size() == 2);
        if (b.blendInputs.size() == 2) {
            CHECK(b.blendInputs[0] == SdfPath("/Asset/Rig/B/Brow"));
            CHECK(b.blendInputs[1] == SdfPath("/Asset/Rig/B/Smile"));
        }
        CHECK(b.base == target);
    }
}

// Schema type selects the frozen operation; the curve mover branches on mode.
static void
TestRevisionOpForSchema()
{
    const TfToken none;
    CHECK(RigExecRevisionOpForSchema(TfToken("RigExecMatrixMover"), none) ==
          RigExecRevisionOp::Matrix);
    CHECK(RigExecRevisionOpForSchema(TfToken("RigExecSmoothMover"), none) ==
          RigExecRevisionOp::Smooth);
    CHECK(RigExecRevisionOpForSchema(TfToken("RigExecCurveMover"),
                                     TfToken("ribbon")) ==
          RigExecRevisionOp::Ribbon);
    CHECK(RigExecRevisionOpForSchema(TfToken("RigExecCurveMover"),
                                     TfToken("emitGuidePoints")) ==
          RigExecRevisionOp::EmitGuidePoints);
    // A non-mover type has no revision op rather than a defaulted one.
    CHECK(!RigExecRevisionOpForSchema(TfToken("RigExecJoint"), none));
}

// A disabled mover is an ordinary pass-through, not a failure (spec §6.6).
static void
TestAssembleDisabledAndFailed()
{
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    UsdPrim mover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Skin"),
                                      TfToken("RigExecMatrixMover"));
    mover.CreateAttribute(TfToken("inputs:enabled"), SdfValueTypeNames->Bool)
        .Set(false);

    GfMatrix4d transform(1.0);
    RigExecWeightPacket weights;
    weights.valid = true;

    const RigExecMoverParameters disabled =
        RigExecAssembleMatrixParameters(mover, &transform, &weights);
    CHECK(disabled.valid);
    CHECK(!disabled.enabled);
    CHECK(RigExecStatusForParameters(disabled, mover.GetPath()).state ==
          TfToken("disabled"));

    // A missing provider value fails the application and records the address.
    UsdPrim enabledMover = stage->DefinePrim(SdfPath("/Asset/Rig/Movers/Other"),
                                             TfToken("RigExecMatrixMover"));
    const RigExecMoverParameters failed =
        RigExecAssembleMatrixParameters(enabledMover, nullptr, &weights);
    CHECK(!failed.valid);
    const RigExecMoverStatus status =
        RigExecStatusForParameters(failed, enabledMover.GetPath());
    CHECK(status.state == TfToken("moverFailed"));
    CHECK(status.firstBadAddress == "/Asset/Rig/Movers/Other");
    CHECK(!status.AllowsApply());

    // A non-affine transform is rejected rather than applied (spec §7.4).
    GfMatrix4d skewed(1.0);
    skewed[0][3] = 0.5;
    const RigExecMoverParameters nonAffine =
        RigExecAssembleMatrixParameters(enabledMover, &skewed, &weights);
    CHECK(!nonAffine.valid);
}

// Non-matrix packets assemble from static stage reads plus provider values,
// with no derived stage and no rigExec:resolved* relationship involved.
static void
TestAssembleNonMatrixParameters()
{
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    UsdPrim mesh = stage->DefinePrim(SdfPath("/A/Geom/M"), TfToken("Mesh"));
    mesh.CreateAttribute(TfToken("faceVertexCounts"),
                         SdfValueTypeNames->IntArray)
        .Set(VtIntArray({3}));
    mesh.CreateAttribute(TfToken("faceVertexIndices"),
                         SdfValueTypeNames->IntArray)
        .Set(VtIntArray({0, 1, 2}));
    const SdfPath target("/A/Geom/M.points");

    // Smooth: common envelope plus the destination's own topology.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/A/Rig/Movers/Relax"),
                                          TfToken("RigExecSmoothMover"));
        mover
            .CreateAttribute(TfToken("inputs:defaultWeight"),
                             SdfValueTypeNames->Float)
            .Set(0.25f);
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});
        const RigExecMoverParameters p =
            RigExecAssembleParameters(mover, RigExecRevisionOp::Smooth, b, {});
        CHECK(p.valid);
        CHECK(p.kind == TfToken("smooth"));
        CHECK(p.strength == 1.0f);
        CHECK(p.weights.valid);
        CHECK(p.weights.representation == TfToken("constant"));
        CHECK(p.weights.defaultWeight == 0.25f);
        CHECK(p.topologyCounts.size() == 1);
        CHECK(p.topologyIndices.size() == 3);
    }

    // Volume correct: the reference volume comes from the authored base.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/A/Rig/Movers/Vol"),
                                          TfToken("RigExecVolumeCorrectMover"));
        const RigExecRevisionBinding b =
            RigExecResolveRevisionBinding(mover, target, {});

        rigExec::RigExecProviderValues values;
        values.basePoints = {GfVec3f(0, 0, 0), GfVec3f(1, 0, 0),
                             GfVec3f(0, 1, 0), GfVec3f(0, 0, 1)};
        const RigExecMoverParameters p = RigExecAssembleParameters(
            mover, RigExecRevisionOp::VolumeCorrect, b, values);
        CHECK(p.valid);
        CHECK(p.referenceVolume > 0.0);

        // Without a base there is nothing to correct toward: MoverFailed.
        const RigExecMoverParameters none = RigExecAssembleParameters(
            mover, RigExecRevisionOp::VolumeCorrect, b, {});
        CHECK(!none.valid);
    }

    // Disabled short-circuits every op before any provider is consulted.
    {
        UsdPrim mover = stage->DefinePrim(SdfPath("/A/Rig/Movers/Off"),
                                          TfToken("RigExecSmoothMover"));
        mover
            .CreateAttribute(TfToken("inputs:enabled"), SdfValueTypeNames->Bool)
            .Set(false);
        const RigExecMoverParameters p = RigExecAssembleParameters(
            mover, RigExecRevisionOp::Smooth,
            RigExecResolveRevisionBinding(mover, target, {}), {});
        CHECK(p.valid);
        CHECK(!p.enabled);
        CHECK(RigExecStatusForParameters(p, mover.GetPath()).state ==
              TfToken("disabled"));
    }
}

static float
NanWithPayload(uint32_t payload)
{
    const uint32_t bits = 0x7fc00000u | (payload & 0x3fffffu);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

static bool
SameBits(const std::vector<GfVec3f> &a, const std::vector<GfVec3f> &b)
{
    return a.size() == b.size() &&
           (a.empty() ||
            !std::memcmp(a.data(), b.data(), a.size() * sizeof(GfVec3f)));
}

// The assembler's lend hook: lent blend deltas move into the packet, leaving
// the lender's vector empty, only when asked, and the packet is the one a
// copy assembles; a lattice's rest is a copy of the base. Both assemblers:
// from leaves (the baked program) and from the stage.
static void
TestAssemblerLendsDeltasAndRest()
{
    using Op = RigExecRevisionOp;
    const std::vector<GfVec3f> deltas = {GfVec3f(0, 1, 0), GfVec3f(-0.0f, 2, 0),
                                         GfVec3f(3, 0, 1)};
    const std::vector<GfVec3f> base = {GfVec3f(1, 1, 1), GfVec3f(2, 2, 2),
                                       GfVec3f(3, 3, 3)};
    RigExecRevisionBinding binding;
    rigExec::RigExecRevisionLeafView leaves;
    {
        rigExec::RigExecProviderValues values;
        values.blendDeltas = deltas;
        const RigExecMoverParameters copied =
            rigExec::RigExecAssembleFromLeaves(Op::BlendShape, binding, leaves,
                                               values);
        CHECK(copied.valid && SameBits(copied.blendDeltas, deltas));
        CHECK(SameBits(values.blendDeltas, deltas));
        values.lendBlendDeltas = true;
        const GfVec3f *storage = values.blendDeltas.data();
        const RigExecMoverParameters lent = rigExec::RigExecAssembleFromLeaves(
            Op::BlendShape, binding, leaves, values);
        CHECK(lent.valid && SameBits(lent.blendDeltas, deltas));
        CHECK(lent.blendDeltas.data() == storage);
        CHECK(values.blendDeltas.empty());
        CHECK(lent == copied);
    }
    {
        rigExec::RigExecProviderValues values;
        values.basePoints = base;
        const RigExecMoverParameters copied =
            rigExec::RigExecAssembleFromLeaves(Op::Lattice, binding, leaves,
                                               values);
        CHECK(SameBits(copied.restPoints, base));
        CHECK(SameBits(values.basePoints, base));
    }
    {
        UsdStageRefPtr stage = UsdStage::CreateInMemory();
        const UsdPrim blendMover = stage->DefinePrim(
            SdfPath("/A/Rig/Movers/Blend"), TfToken("RigExecBlendShapeMover"));
        rigExec::RigExecProviderValues values;
        values.blendDeltas = deltas;
        values.lendBlendDeltas = true;
        const GfVec3f *storage = values.blendDeltas.data();
        const RigExecMoverParameters p = RigExecAssembleParameters(
            blendMover, Op::BlendShape, binding, values);
        CHECK(p.valid && SameBits(p.blendDeltas, deltas) &&
              p.blendDeltas.data() == storage && values.blendDeltas.empty());
    }
}

static void
TestLongResolvedInputConnections()
{
    const UsdStageRefPtr stage = UsdStage::CreateInMemory();
    const UsdPrim prim = stage->DefinePrim(SdfPath("/Inputs"));
    std::vector<UsdAttribute> chain;
    const size_t count = 2048;
    for (size_t i = 0; i < count; ++i) {
        chain.push_back(prim.CreateAttribute(
            TfToken("value" + std::to_string(i)), SdfValueTypeNames->Float));
        if (i > 0)
            chain[i - 1].SetConnections({chain[i].GetPath()});
    }
    chain.front().Set(1.0f);
    chain.back().Set(2.0f);
    rigExec::RigExecResolvedInputs resolved;
    float value = 0;
    CHECK(resolved.GetAttribute(chain.front(), UsdTimeCode::Default(), &value));
    CHECK(value == 2.0f);
    chain.back().Set(3.0f);
    CHECK(resolved.GetAttribute(chain.front(), UsdTimeCode::Default(), &value));
    CHECK(value == 3.0f);
    resolved.SetProperty(chain[count / 2].GetPath(), VtValue(4.0f));
    CHECK(resolved.GetAttribute(chain.front(), UsdTimeCode::Default(), &value));
    CHECK(value == 4.0f);
    resolved.Clear();
    chain.back().Clear();
    CHECK(resolved.GetAttribute(chain.front(), UsdTimeCode::Default(), &value));
    CHECK(value == 1.0f);
    // Malformed cycles terminate and preserve the established fallback rule.
    chain.back().SetConnections({chain.front().GetPath()});
    CHECK(resolved.GetAttribute(chain.front(), UsdTimeCode::Default(), &value));
    CHECK(value == 1.0f);
}

int
main(int argc, char **argv)
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    TestRevisionBindingResolution();
    TestRevisionOpForSchema();
    TestAssembleDisabledAndFailed();
    TestAssembleNonMatrixParameters();
    TestAssemblerLendsDeltasAndRest();
    TestLongResolvedInputConnections();

    if (failures) {
        std::printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("testRigExecMoverGraph: all tests passed\n");
    return 0;
}
