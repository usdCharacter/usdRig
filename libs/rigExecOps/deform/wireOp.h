#ifndef RIGEXEC_OPS_DEFORM_WIRE_OP_H
#define RIGEXEC_OPS_DEFORM_WIRE_OP_H

/// Wire: each point moves by f(d) * (C(u) - C0(u)), C the posed curve, C0 the
/// rest curve, (u, d) its bind coordinates and f = 1 - smoothstep(0, dropoff,
/// d). The kernel is rigExecMath/wireBasisKernel.h.

#include "rigExecMath/real.h"
#include "rigExecOps/library.h"

#include <vector>

namespace rigExecOps {

/// The curve layout and falloff, fixed at compile; the counts of the
/// driver table's four parts (drivers, their spaces, base drivers, then
/// base spaces, the rest of the table).
struct WirePayload {
    int order = 4;
    std::vector<rigExec::RigExecReal> knots; // control point count + order
    rigExec::RigExecReal dropoffDistance = 0.0;
    int drivers = 0;
    int spaces = 0;
    int bases = 0;
    /// Runs once over every point instead of group by group.
    bool whole = false;

    bool operator==(const WirePayload &o) const
    {
        return order == o.order && knots == o.knots &&
               dropoffDistance == o.dropoffDistance && drivers == o.drivers &&
               spaces == o.spaces && bases == o.bases && whole == o.whole;
    }
};

const rigExec::RigExecOpHandle &Wire();

// Points, RestCurve and Curve (Vec3fArray; the curves' control points),
// BindCoords (Vec2fArray, one per point), Out. Either an Envelope
// (FloatArray, blended after, as the point ops) or a sparse weight field:
// WeightIndices (IntArray, in range) and Weights (FloatArray, parallel),
// folded into the motion of only the named points, with BindCoords one per
// point or one per index. Both at once, or curves, knots or binds that do
// not fit, are errors. Enabled (Bool, unfed true) false passes the points
// through; DefaultWeight (Float) or Packet (PointWeights) may weigh the
// result instead, a packet that is a sparse walk as the sparse weights;
// Written (IntArray, [begin, end) pairs) bounds the groups a sparse packet
// may reach. Order (Int), Knots (DoubleArray) and Dropoff (Double) override
// the payload when fed. Drivers (Mat4dArray, the payload's four parts) pose
// the rest curve into the curve each frame, weighed per control point by
// DriverWeights and BaseWeights (FloatArray, empty 1), measured as
// PosedPoints and PosedDelta (Bool) say and carried by Carry (Mat4d) when
// fed; the Curve input is then unread.
const rigExec::RigExecPortHandle &WirePoints();
const rigExec::RigExecPortHandle &WireRestCurve();
const rigExec::RigExecPortHandle &WireCurve();
const rigExec::RigExecPortHandle &WireBindCoords();
const rigExec::RigExecPortHandle &WireEnvelope();
const rigExec::RigExecPortHandle &WireWeightIndices();
const rigExec::RigExecPortHandle &WireWeights();
const rigExec::RigExecPortHandle &WireOut();
const rigExec::RigExecPortHandle &WireEnabled();
const rigExec::RigExecPortHandle &WireDefaultWeight();
const rigExec::RigExecPortHandle &WirePacket();
const rigExec::RigExecPortHandle &WireWritten();
const rigExec::RigExecPortHandle &WireOrder();
const rigExec::RigExecPortHandle &WireKnots();
const rigExec::RigExecPortHandle &WireDropoff();
const rigExec::RigExecPortHandle &WireDrivers();
const rigExec::RigExecPortHandle &WireDriverWeights();
const rigExec::RigExecPortHandle &WireBaseWeights();
const rigExec::RigExecPortHandle &WirePosedPoints();
const rigExec::RigExecPortHandle &WirePosedDelta();
const rigExec::RigExecPortHandle &WireCarry();

} // namespace rigExecOps

#endif
