// Tests for the compiled mover graph (spec §7.2): the binding resolution that
// replaces compiler-authored rigExec:resolved* wiring with build-time path
// choices, and the status a packet reports.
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

using rigExec::RigExecMoverParameters;
using rigExec::RigExecMoverStatus;
using rigExec::RigExecResolveRevisionBinding;
using rigExec::RigExecRevisionBinding;
using rigExec::RigExecRevisionOp;
using rigExec::RigExecRevisionOpForSchema;
using rigExec::RigExecStatusForParameters;

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::printf("FAILED: %s (line %d)\n", #cond, __LINE__);            \
            ++failures;                                                        \
        }                                                                      \
    } while (0)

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
TestStatusForParameters()
{
    RigExecMoverParameters disabled;
    disabled.enabled = false;
    disabled.valid = true;
    CHECK(
        RigExecStatusForParameters(disabled, SdfPath("/Asset/Rig/Movers/Skin"))
            .state == TfToken("disabled"));

    RigExecMoverParameters failed;
    const RigExecMoverStatus status =
        RigExecStatusForParameters(failed, SdfPath("/Asset/Rig/Movers/Other"));
    CHECK(status.state == TfToken("moverFailed"));
    CHECK(status.firstBadAddress == "/Asset/Rig/Movers/Other");
    CHECK(!status.AllowsApply());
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
    TestStatusForParameters();
    TestLongResolvedInputConnections();

    if (failures) {
        std::printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("testRigExecMoverGraph: all tests passed\n");
    return 0;
}
