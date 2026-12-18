// The frame measures a compiled rig authors: one op node step each, reading
// the provider frames its source and reference rels name and writing the one
// number it publishes.
//
// A measure is a pose-domain publication like a pose interpolator's, over a
// Double instead of a Float. The translator
// (rigExecScene/measureSceneTranslation.cpp) owns every refusal; this pass
// only resolves what that translator resolved to provider slots.
//
// It runs as two passes around the invalidation index. The catalog translates
// the measures and populates their publication index first, because a property
// revision's final read bound to a measure resolves through that index when
// the index binds the hops. The steps add the op node origins after it, which
// renumbers the origins from the property chains.
#include "rigExec/api/bakedProgram.h"

#include "rigExec/internal/bakedBuildAttempt.h"
#include "rigExec/internal/bakedBuildContext.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedProgramShared.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/sceneDispatch.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"

#include <memory>
#include <string>
#include <vector>

namespace rigExec {

using namespace bakedProgramDetail;

bool
RigExecBakedProgram::_BuildMeasureCatalog(_BuildAttempt &build)
{
    RigExecBakedProgramImpl &B = *build.impl;
    auto &ctx = build.ctx;
    // Namespace pre-order, the order every other domain's structure is
    // numbered in, so two compiles of one rig number the same way.
    std::vector<SdfPath> paths;
    const UsdPrim rig =
        B.stage ? B.stage->GetPrimAtPath(build.E._rigPath) : UsdPrim();
    if (rig) {
        for (const UsdPrim &prim : UsdPrimRange(rig)) {
            if (prim.GetTypeName() == SchemaTypeName::RigExecFrameMeasure) {
                paths.push_back(prim.GetPath());
            }
        }
    }
    if (paths.empty()) {
        // No measure: nothing to capture, translate or number.
        return true;
    }
    // The translator reads authored facts through the captured scene. The
    // compile path hands one over; the plain Build() does not, so capture
    // one here rather than drop every measure a rig authors.
    std::shared_ptr<RigExecSceneDescriptors> captured;
    const RigExecSceneDescriptors *scene = build.scene.get();
    if (!scene) {
        captured = std::make_shared<RigExecSceneDescriptors>();
        std::string why;
        if (!RigExecDispatchCaptureSceneDescriptors(B.stage, build.E._rigPath,
                                                    {UsdTimeCode::Default()},
                                                    captured.get(), &why)) {
            ctx.Refuse("frame measure could not read the scene: " + why,
                       build.E._rigPath);
            return false;
        }
        scene = captured.get();
    }
    for (const SdfPath &path : paths) {
        RigExecSceneMeasureDescriptor descriptor;
        std::string why;
        if (!RigExecDispatchTranslateSceneMeasure(*scene, path, &descriptor,
                                                  &why)) {
            ctx.Refuse(why.empty() ? "frame measure could not be compiled"
                                   : why,
                       path);
            continue;
        }
        RigExecBakedMeasure measure;
        measure.payload = descriptor.payload;
        measure.sourceSlot = ctx.SlotOf(descriptor.source);
        if (measure.sourceSlot < 0) {
            ctx.Refuse("frame measure source has no provider slot",
                       descriptor.source);
            continue;
        }
        measure.sourceBase = descriptor.sourcePhase == RigExecSceneBasePhase;
        if (descriptor.hasReference) {
            measure.refSlot = ctx.SlotOf(descriptor.reference);
            if (measure.refSlot < 0) {
                ctx.Refuse("frame measure reference has no provider slot",
                           descriptor.reference);
                continue;
            }
            measure.refBase =
                descriptor.referencePhase == RigExecSceneBasePhase;
            measure.hasReference = true;
        }
        measure.valueSlot = int(B.measurePaths.size());
        B.measurePaths.push_back(descriptor.output);
        B.measureIndex[descriptor.output] = measure.valueSlot;
        B.measures.push_back(std::move(measure));
    }
    B.measureValues.assign(B.measurePaths.size(), 0.0);
    return ctx.ok;
}

bool
RigExecBakedProgram::_BuildMeasureSteps(_BuildAttempt &build)
{
    RigExecBakedProgramImpl &B = *build.impl;
    // One step per measure, reading the frames it names and writing the
    // number it publishes: the rel phases are base/final Matrix reads, and
    // the write is what every consumer's read edge orders behind.
    for (size_t k = 0; k < B.measures.size(); ++k) {
        const RigExecBakedMeasure &built = B.measures[k];
        RigExecBakedStep &step =
            AddOriginStep(&B, RigExecBakedOpFamily::Measure,
                          RigExecBakedOpOriginKind::Measure, int(k), -1);
        step.reads.push_back(RigExecBakedOne(
            built.sourceBase ? RigExecBakedSlotDomain::BaseMatrix
                             : RigExecBakedSlotDomain::FinalMatrix,
            built.sourceSlot));
        if (built.hasReference) {
            step.reads.push_back(RigExecBakedOne(
                built.refBase ? RigExecBakedSlotDomain::BaseMatrix
                              : RigExecBakedSlotDomain::FinalMatrix,
                built.refSlot));
        }
        step.writes.push_back(RigExecBakedOne(
            RigExecBakedSlotDomain::MeasureValue, built.valueSlot));
    }
    return true;
}

} // namespace rigExec
