#include "rigExec/api/moverRegistry.h"
#include "rigExecScene/sceneDescriptors.h"
#include "testQuadraticOpsSchema.h"

#include <cmath>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

namespace {

const TfToken kGain("inputs:gain");
const TfToken kReference("rigExec:reference");

// A reference is any points property named by rigExec:reference, read at
// the phase that relationship declares; its first point's y is added to
// every point.

void
Bind(const RigExecMoverBindContext &ctx)
{
    const SdfPathVector references =
        RigExecRelationshipTargets(ctx.moverPrim, kReference);
    if (references.size() != 1)
        return;
    const RigExecReadPhase phase =
        RigExecPhaseForInput(ctx.moverPrim, kReference);
    if (!phase.IsBase()) {
        ctx.binding->phases[references[0]] = phase;
    }
}

void
DeclareInputs(const RigExecMoverBindContext &ctx,
              std::vector<RigExecRevisionLeafKey> *inputs)
{
    inputs->push_back({ctx.moverPrim.GetPath().AppendProperty(kGain),
                       RigExecRevisionLeafType::Float,
                       RigExecRevisionLeafTime::AtTime,
                       RigExecRevisionLeafFlavour::Resolved,
                       VtValue(testQuadraticOpsSchema::inputs_gain)});
    const auto references =
        RigExecRelationshipTargets(ctx.moverPrim, kReference);
    if (references.size() == 1) {
        inputs->push_back({references[0], RigExecRevisionLeafType::Vec3fArray,
                           RigExecRevisionLeafTime::AtTime,
                           RigExecRevisionLeafFlavour::Resolved,
                           VtValue(VtVec3fArray())});
    }
}

bool
CompileScene(const RigExecSceneDescriptors &scene, const SdfPath &mover,
             const SdfPath &, RigExecRevisionBinding *binding,
             std::string *error)
{
    if (!binding)
        return false;
    binding->externalInputs = {
        {mover.AppendProperty(kGain), RigExecRevisionLeafType::Float,
         RigExecRevisionLeafTime::AtTime, RigExecRevisionLeafFlavour::Resolved,
         VtValue(testQuadraticOpsSchema::inputs_gain)}};
    const auto reference =
        scene.relationships.find(mover.AppendProperty(kReference));
    if (reference != scene.relationships.end() &&
        reference->second.fact.targets.size() == 1) {
        const auto &path = reference->second.fact.targets.front();
        RigExecReadPhase phase;
        if (!RigExecParseReadPhase(reference->second.readPhase.GetText(),
                                   &phase, error))
            return false;
        if (!phase.IsBase())
            binding->phases[path] = phase;
        binding->externalInputs.push_back(
            {path, RigExecRevisionLeafType::Vec3fArray,
             RigExecRevisionLeafTime::AtTime,
             RigExecRevisionLeafFlavour::Resolved, VtValue(VtVec3fArray())});
    }
    return true;
}

RigExecOracleResult
Oracle(const RigExecMoverOracleContext &ctx)
{
    float gain = 1.0f;
    ctx.resolved.GetAttribute(ctx.prim.GetAttribute(kGain), ctx.time, &gain);
    if (!std::isfinite(gain) || gain < 0.0f) {
        return RigExecOracleResult::PassThrough;
    }
    for (GfVec3f &point : *ctx.points) {
        point[2] += gain * point[0] * point[0];
    }
    return RigExecOracleResult::Blend;
}

RigExecMoverHandler
Handler(std::string_view schemaType)
{
    RigExecMoverHandler handler(
        schemaType, &RigExecFixedMoverOp<RigExecRevisionOp::External>,
        RigExecMoverDomain::Points);
    handler.singleTarget = true;
    handler.bind = &Bind;
    handler.declareExternalInputs = &DeclareInputs;
    handler.compileScene = &CompileScene;
    handler.oracle = &Oracle;
    return handler;
}

} // namespace

namespace rigExec {
RigExecMoverHandler
RigExecQuadraticUsdAdapter(std::string_view schemaType)
{
    return Handler(schemaType);
}
} // namespace rigExec
