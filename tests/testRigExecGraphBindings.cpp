#include "rigExecScene/autoClavicleGraph.h"
#include "pxr/base/gf/rotation.h"
#include "rigExec/internal/frameExtraction.h"
#include "rigExecScene/sceneDescriptors.h"
#include <cstdio>
#include <cstring>
#include "pxr/usd/sdf/types.h"
using namespace rigExec;
PXR_NAMESPACE_USING_DIRECTIVE
#define CHECK(x)                                                               \
    do {                                                                       \
        if (!(x)) {                                                            \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);           \
            return 1;                                                          \
        }                                                                      \
    } while (0)
namespace {
RigExecPointFrame
Translated(double x)
{
    RigExecPointFrame frame;
    frame.points = RigExecIdentityLandmarks();
    for (auto &point : frame.points)
        point[0] += x;
    return frame;
}
} // namespace
int
main()
{
    {
        // Exact identity selection copies facts and whole input outcomes;
        // duplicate Default rows are not an AtTime fallback.
        RigExecSceneDescriptors source;
        source.rigRoot = SdfPath("/Rig");
        source.identities = {UsdTimeCode::Default(), UsdTimeCode(3)};
        const SdfPath input("/Rig/C.value"), relation("/Rig/S.rigExec:sources");
        auto &node = source.nodes[SdfPath("/Rig/C")];
        node.fact.path = SdfPath("/Rig/C");
        node.fact.type = TfToken("RigExecControl");
        node.fact.active = false;
        node.stackOrdinal = 17;
        auto &attr = source.attributes[input];
        attr.fact.path = input;
        attr.fact.type = SdfValueTypeNames->Double;
        attr.fact.hasValue = true;
        attr.fact.hasAuthoredValue = true;
        attr.fact.defaultBlocked = true;
        attr.fact.hasAuthoredDefault = true;
        attr.fact.sampleTimes = {3, 7};
        attr.fact.connections = {SdfPath("/Other.value")};
        attr.fact.metadata["rigExecReadPhase"] = VtValue(TfToken("final"));
        attr.readPhase = TfToken("final");
        attr.inputs.resize(2);
        attr.inputs[0].rawBlocked = true;
        attr.inputs[0].resolvedBlocked = true;
        attr.inputs[0].state = RigExecSceneInputState::Empty;
        uint64_t bits = UINT64_C(0x7ff8000000000123);
        double nan;
        std::memcpy(&nan, &bits, sizeof(nan));
        attr.inputs[1].raw = VtValue(nan);
        attr.inputs[1].resolved = VtValue(-0.0);
        attr.inputs[1].state = RigExecSceneInputState::Computed;
        attr.inputs[1].source = SdfPath("/Other.value");
        attr.inputs[1].hops = {input, SdfPath("/Other.value")};
        auto &rel = source.relationships[relation];
        rel.fact.path = relation;
        rel.fact.targets = {SdfPath("/Absent")};
        rel.readPhase = TfToken("base");
        rel.forwardedTargets = rel.fact.targets;
        rel.targetExists = {0};
        source.compilerTargets = {SdfPath("/Outside")};
        source.timeCodesPerSecond = 30;
        source.framesPerSecond = 25;
        source.interpolation = TfToken("held");
        source.upAxis = TfToken("Z");
        RigExecSceneDescriptors selected;
        std::string error;
        CHECK(RigExecSelectSceneDescriptorIdentities(
            source,
            {UsdTimeCode(3), UsdTimeCode::Default(), UsdTimeCode::Default()},
            &selected, &error));
        CHECK(selected.identities.size() == 3);
        const auto &captured = selected.attributes.at(input);
        const double &got = captured.inputs[0].raw.UncheckedGet<double>();
        CHECK(std::memcmp(&got, &nan, sizeof(double)) == 0);
        const double zero = captured.inputs[0].resolved.UncheckedGet<double>();
        const double minusZero = -0.0;
        CHECK(std::memcmp(&zero, &minusZero, sizeof(double)) == 0);
        CHECK(captured.inputs[0].state == RigExecSceneInputState::Computed);
        CHECK(captured.inputs[0].source == attr.inputs[1].source);
        CHECK(captured.inputs[0].hops == attr.inputs[1].hops);
        CHECK(captured.inputs[1].raw.IsEmpty() &&
              captured.inputs[1].resolved.IsEmpty());
        CHECK(captured.inputs[1].rawBlocked &&
              captured.inputs[1].resolvedBlocked);
        CHECK(captured.inputs[2].rawBlocked &&
              captured.inputs[2].resolvedBlocked);
        CHECK(captured.fact.type == attr.fact.type &&
              captured.readPhase == attr.readPhase);
        CHECK(captured.fact.metadata == attr.fact.metadata);
        CHECK(captured.fact.sampleTimes == attr.fact.sampleTimes);
        CHECK(captured.fact.connections == attr.fact.connections);
        CHECK(captured.fact.hasValue && captured.fact.hasAuthoredValue);
        CHECK(captured.fact.defaultBlocked && captured.fact.hasAuthoredDefault);
        CHECK(!selected.nodes.at(node.fact.path).fact.active);
        CHECK(selected.nodes.at(node.fact.path).stackOrdinal == 17);
        CHECK(selected.relationships.at(relation).forwardedTargets ==
              rel.forwardedTargets);
        CHECK(selected.relationships.at(relation).targetExists ==
              rel.targetExists);
        CHECK(selected.compilerTargets == source.compilerTargets);
        CHECK(selected.timeCodesPerSecond == 30 &&
              selected.framesPerSecond == 25);
        CHECK(selected.interpolation == TfToken("held") &&
              selected.upAxis == TfToken("Z"));
        const auto savedIdentities = selected.identities;
        CHECK(!RigExecSelectSceneDescriptorIdentities(source, {}, &selected,
                                                      &error));
        CHECK(selected.identities == savedIdentities);
        RigExecSceneDescriptors aliased = source;
        CHECK(RigExecSelectSceneDescriptorIdentities(
            aliased, {UsdTimeCode(3), UsdTimeCode::Default()}, &aliased,
            &error));
        CHECK(
            aliased.identities ==
            std::vector<UsdTimeCode>({UsdTimeCode(3), UsdTimeCode::Default()}));
        CHECK(aliased.attributes.at(input).inputs[0].state ==
              RigExecSceneInputState::Computed);
        CHECK(aliased.attributes.at(input).inputs[1].rawBlocked);
        CHECK(
            source.identities ==
            std::vector<UsdTimeCode>({UsdTimeCode::Default(), UsdTimeCode(3)}));
        CHECK(!RigExecSelectSceneDescriptorIdentities(source, {UsdTimeCode(5)},
                                                      &selected, &error));
        CHECK(selected.identities == savedIdentities);
        attr.inputs.pop_back();
        CHECK(!RigExecSelectSceneDescriptorIdentities(
            source, {UsdTimeCode::Default()}, &selected, &error));
        CHECK(selected.identities == savedIdentities);
    }
    {
        RigExecSceneDescriptors scene;
        scene.identities = {UsdTimeCode::Default()};
        const SdfPath owner("/Rig/Carry"), target("/Rig/Shoulder");
        auto provider = [&](const char *path) {
            const SdfPath p(path);
            auto &n = scene.nodes[p];
            n.fact.path = p;
            n.fact.active = true;
            n.transformProvider = true;
            n.domain = RigExecSceneDomain::Provider;
            return p;
        };
        provider("/Rig/Shoulder");
        const auto pivot = provider("/Rig/Pivot"),
                   anchor = provider("/Rig/Anchor");
        const auto upper = provider("/Rig/Shoulder/Upper"),
                   lower = provider("/Rig/Shoulder/Upper/Lower"),
                   end = provider("/Rig/Shoulder/Upper/Lower/End");
        auto relationship = [&](const char *name, SdfPathVector targets) {
            scene.relationships[owner.AppendProperty(TfToken(name))]
                .forwardedTargets = targets;
        };
        relationship("rigExec:target", {target});
        relationship("rigExec:pivot", {pivot});
        relationship("rigExec:anchor", {anchor});
        relationship("rigExec:fkControls", {upper, lower, end});
        RigExecSceneGraphBindingContext context;
        std::vector<RigExecSceneGraphReadRequest> reads;
        context.resolve = [&](const auto &request, RigExecValueId &id,
                              std::string *) {
            id = reads.size() + 1;
            reads.push_back(request);
            return true;
        };
        RigExecBoundAutoClavicle operation;
        std::string error;
        CHECK(RigExecBindAutoClavicle(scene, owner, context, 0, 8, &operation,
                                      &error));
        CHECK(reads.size() == 7);
        for (const auto &request : reads) {
            // Independent providers are read as their channels put them,
            // never as a later constraint revises them.
            CHECK(request.phase == TfToken(request.source.HasPrefix(target)
                                               ? "preceding"
                                               : "base"));
            CHECK(request.reader == owner);
        }
        RigExecTypedValueStore values(9);
        values.Publish(0, RigExecToRr(Translated(1)));
        for (size_t i = 0; i < reads.size(); ++i)
            values.Publish(i + 1, RigExecToRr(Translated(0)));
        values.Publish(operation.frames[5], RigExecToRr(Translated(1)));
        values.Publish(operation.frames[6], RigExecToRr(Translated(2)));
        values.Publish(operation.frames[7], RigExecToRr(Translated(3)));
        GfMatrix4d raised(1.0);
        raised.SetRotate(GfRotation(GfVec3d(0, 0, 1), 90));
        raised.SetTranslateOnly(GfVec3d(1, 0, 0));
        values.Publish(operation.frames[4],
                       RigExecFrameFromMatrix(RigExecToRr(raised)));
        operation.constants.gain = 1;
        operation.constants.swings = {1, 0, 0, 0};
        operation.constants.widths = {10};
        operation.constants.gains = {1};
        operation.constants.weights = {1};
        CHECK(RigExecRunAutoClavicle(operation, &values, &error));
        CHECK(values.Read<RrPointFrame>(8)->Origin()[1] > 0.5);
        values.values[size_t(operation.frames[1])].blocked = true;
        CHECK(RigExecRunAutoClavicle(operation, &values, &error));
        CHECK(values.Read<RrPointFrame>(8)->Origin() == RrVec3r(1, 0, 0));
        CHECK(!values.values[8].error.empty());
        values.values[size_t(operation.frames[1])].blocked = false;
        CHECK(RigExecRunAutoClavicle(operation, &values, &error));
        CHECK(values.values[8].error.empty());
    }
    return 0;
}
