#ifndef RIGEXEC_OPS_MEASURE_FRAME_MEASURE_OPS_H
#define RIGEXEC_OPS_MEASURE_FRAME_MEASURE_OPS_H

/// The frame measure op: reads one number from an evaluated provider
/// frame -- one of eight operations over a source frame and, optionally,
/// a reference frame. The arithmetic is rigExecMath/frameMeasureKernel.h.

#include "rigExec/api/registry.h"
#include "rigExecMath/frameMeasureKernel.h"
#include "rigExecOps/library.h"

namespace rigExecOps {

using rigExec::RigExecFrameMeasureOp;

/// What a frame measure is configured with at compile: the operation, the
/// measure axis, the Euler order, the element cell, and the two static
/// local measure points.
struct MeasurePayload {
    RigExecFrameMeasureOp op = RigExecFrameMeasureOp::Distance;
    /// Scale row / twist axis / Euler component: 0, 1, 2 for x, y, z.
    uint8_t axis = 0;
    /// Euler order, XYZ through ZYX in that order.
    uint8_t order = 0;
    uint8_t elementRow = 0;
    uint8_t elementColumn = 0;
    /// The source frame's measure point, in the source frame's space.
    double sourcePoint[3] = {0.0, 0.0, 0.0};
    /// The reference frame's measure point, in the reference frame's
    /// space.
    double referencePoint[3] = {0.0, 0.0, 0.0};

    bool operator==(const MeasurePayload &o) const
    {
        return op == o.op && axis == o.axis && order == o.order &&
               elementRow == o.elementRow && elementColumn == o.elementColumn &&
               sourcePoint[0] == o.sourcePoint[0] &&
               sourcePoint[1] == o.sourcePoint[1] &&
               sourcePoint[2] == o.sourcePoint[2] &&
               referencePoint[0] == o.referencePoint[0] &&
               referencePoint[1] == o.referencePoint[1] &&
               referencePoint[2] == o.referencePoint[2];
    }
};

/// Reads one measure from the source (and reference) frames.
const rigExec::RigExecOpHandle &FrameMeasure();

// Ports. source is the frame measured, required. reference is the frame
// measured against, optional: an unfed one reads as identity. value is
// the measured number, published as outputs:value.
const rigExec::RigExecPortHandle &FrameMeasureSource();
const rigExec::RigExecPortHandle &FrameMeasureReference();
const rigExec::RigExecPortHandle &FrameMeasureOut();

} // namespace rigExecOps

#endif
