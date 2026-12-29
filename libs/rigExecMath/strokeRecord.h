// A stroke as plain data: its brush and its samples, kept, written as text
// and played again to the identical result on the same starting mesh.
#ifndef RIGEXEC_MATH_STROKE_RECORD_H
#define RIGEXEC_MATH_STROKE_RECORD_H

#include "rigExecMath/pointStroke.h"
#include "rigExecMath/weightStroke.h"

#include <string>
#include <vector>

namespace rigExec {

/// The meshes, shapes, masks and maps a stroke reads are not in it: a report
/// names those itself.
struct RigExecStrokeRecord {
    /// Which of the two brushes was used.
    bool paintsWeights = false;
    RigExecPointBrush pointBrush;
    RigExecWeightBrush weightBrush;
    /// The painted influence, the first of several, -1 for a field.
    int influence = -1;
    /// All of them when a stroke paints several, else empty.
    std::vector<int> influences;
    std::vector<RigExecSculptSample> samples;
};

/// Text, one setting or sample a line, every number exact.
std::string RigExecWriteStrokeRecord(const RigExecStrokeRecord &record);
/// Reads what the writer wrote. False, with \p error set, for anything else;
/// settings the text leaves out keep their defaults.
bool RigExecReadStrokeRecord(const std::string &text,
                             RigExecStrokeRecord *record,
                             std::string *error = nullptr);

/// Begins the recorded stroke and plays every sample. The stroke is left
/// open: End or Cancel it. False when it cannot begin.
bool RigExecReplayStroke(const RigExecStrokeRecord &record,
                         RigExecPointStroke *stroke,
                         RigExecSculptSurface *surface,
                         const RigExecPointStrokeInputs &inputs = {},
                         std::string *error = nullptr);
bool RigExecReplayStroke(const RigExecStrokeRecord &record,
                         RigExecWeightStroke *stroke,
                         RigExecSculptSurface *surface, float *values,
                         const RigExecWeightStrokeInputs &inputs = {},
                         std::string *error = nullptr);
/// Paints the recorded influence.
bool RigExecReplayStroke(const RigExecStrokeRecord &record,
                         RigExecWeightStroke *stroke,
                         RigExecSculptSurface *surface, RigExecSkinTable *skin,
                         const RigExecWeightStrokeInputs &inputs = {},
                         std::string *error = nullptr);

} // namespace rigExec

#endif
