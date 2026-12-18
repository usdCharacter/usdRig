#ifndef RIGEXEC_GRAPH_MEASURE_SCENE_TRANSLATION_H
#define RIGEXEC_GRAPH_MEASURE_SCENE_TRANSLATION_H
#include "sceneDescriptors.h"
#include "rigExecOps/measure/frameMeasureOps.h"
namespace rigExec {
/// A RigExecFrameMeasure prim as the compiled measure: its payload, the
/// provider slots it reads and the phase each reads at.
struct RigExecSceneMeasureDescriptor {
    SdfPath path, output;
    rigExecOps::MeasurePayload payload;
    SdfPath source, reference;
    bool hasReference = false;
    /// Each rel's read phase: base or final, the only phases a Matrix
    /// lookup expresses.
    TfToken sourcePhase, referencePhase;
};
bool RigExecTranslateSceneMeasure(const RigExecSceneDescriptors &,
                                  const SdfPath &,
                                  RigExecSceneMeasureDescriptor *,
                                  std::string *error = nullptr);
} // namespace rigExec
#endif
