#ifndef RIGEXEC_OPS_PROPERTY_GUIDE_OPACITY_OPS_H
#define RIGEXEC_OPS_PROPERTY_GUIDE_OPACITY_OPS_H

/// The guide opacity ops: one guide's guide:displayOpacity resolved from
/// the value its connection source holds, complemented and floored by the
/// guide's own settings. The compile knows the source's type and picks one
/// of the two ops; both are pure, so an unchanged source memoizes.

#include "rigExecOps/library.h"

namespace rigExecOps {

/// What a guide opacity op is configured with at compile: the floor the
/// guide's guide:displayOpacityMin authors, pre-clamped to [0, 1] and
/// defaulting to 0.15 where the prim authors none.
struct GuideOpacityPayload {
    float floorDefault = 0.15f;
    /// Complement the source when the Invert port is not fed: the compiled
    /// program resolves invert once, at compile, and every guide of a rig
    /// would otherwise need a host-fed boolean per frame.
    bool invert = false;

    bool operator==(const GuideOpacityPayload &o) const
    {
        return floorDefault == o.floorDefault && invert == o.invert;
    }
};

/// One guide's resolved opacity, on a float source.
const rigExec::RigExecOpHandle &GuideOpacityFloat();
/// The same on a double source, so a double avar keeps its precision:
/// computed in float on float(in), widened back.
const rigExec::RigExecOpHandle &GuideOpacityDouble();

// Ports. Both ops list the same five ports in the same order, the double
// one typed double at In and at Out.
//
//   out = min(1, max(bound, invert ? 1 - source : source))
//   source = In when fed, else Authored
//   bound = min(1, max(0, Minimum when fed, else the payload's default))
//
// Invert and the bound apply only to a fed In: an unfed In publishes
// exactly the Authored value, as an unconnected attribute draws exactly
// what it says. All but In are optional: an unfed one reads as zero, false
// for Invert, and the payload's default for Minimum. The source and the
// bound must be finite, or the evaluation fails.
const rigExec::RigExecPortHandle &GuideIn();
const rigExec::RigExecPortHandle &GuideAuthored();
const rigExec::RigExecPortHandle &GuideInvert();
const rigExec::RigExecPortHandle &GuideMinimum();
const rigExec::RigExecPortHandle &GuideOut();

} // namespace rigExecOps

#endif
