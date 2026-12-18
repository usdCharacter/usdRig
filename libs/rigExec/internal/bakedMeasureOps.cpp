// The op nodes the baked schedule runs for the frame measures: one
// FrameMeasure node per measure, its two frame inputs fed by Matrix lookups
// of the provider slots it reads, and its value stored to the measure's own
// slot.
#include "rigExec/internal/bakedProgramImpl.h"

#include "rigExecEvalCore/opSteps.h"
#include "rigExecOps/measure/frameMeasureOps.h"

#include <string>

namespace rigExec {

namespace {

bool
Fail(std::string *error, const std::string &why)
{
    if (error)
        *error = "op nodes: " + why;
    return false;
}

} // namespace

bool
RigExecBakedAddMeasureOp(const RigExecBakedProgramImpl &B,
                         RigExecRigDescBuilder *builder,
                         eval::OpStepLayout *layout, size_t o,
                         std::string *error)
{
    using namespace rigExecOps;
    // The origin's object is the measure's index; the origin's position is
    // the builder's node number (every origin adds exactly one node, in
    // order), which the check below proves.
    const RigExecBakedOpOrigin &origin = B.opNodeOrigins[o];
    if (origin.object < 0 || size_t(origin.object) >= B.measures.size())
        return Fail(error, "frame measure " + std::to_string(o) +
                               " has no measure origin");
    const RigExecBakedMeasure &measure = B.measures[size_t(origin.object)];
    MeasurePayload payload = measure.payload;
    const RigExecNodeId node = builder->AddOp(FrameMeasure(), &payload);
    if (node != o)
        return Fail(error, "frame measure " + std::to_string(o) +
                               " was added as node " + std::to_string(node));
    // A frame input is a Matrix lookup of the provider slot it names: part 1
    // the base matrix, 0 the final one, which is what a rel's read phase
    // says (bakedProgramBuildMeasure.cpp).
    const auto feed = [&](const RigExecPortHandle &port, uint32_t slot,
                          bool base) {
        builder->BindInput(node, port);
        layout->hostInputs.push_back({node, port.Index(),
                                      eval::OpHostSource::Lookup,
                                      uint32_t(layout->lookups.size())});
        layout->lookups.push_back(
            {uint8_t(eval::OpLookupSource::Matrix), slot, base ? 1 : 0, 0});
    };
    feed(FrameMeasureSource(), uint32_t(measure.sourceSlot),
         measure.sourceBase);
    if (measure.hasReference) {
        feed(FrameMeasureReference(), uint32_t(measure.refSlot),
             measure.refBase);
    }
    builder->BindOutput(node, FrameMeasureOut());
    layout->hostOutputs.push_back({node, FrameMeasureOut().Index(),
                                   uint8_t(eval::OpOutputTarget::MeasureValue),
                                   uint32_t(measure.valueSlot)});
    return true;
}

} // namespace rigExec
