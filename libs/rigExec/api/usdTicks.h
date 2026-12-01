#ifndef RIGEXEC_API_USD_TICKS_H
#define RIGEXEC_API_USD_TICKS_H

#include "rigExec/api/ticks.h"

#include "pxr/pxr.h"
#include "pxr/usd/usd/timeCode.h"

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

inline RigExecTicks
RigExecTicksOf(UsdTimeCode time)
{
    return time.IsDefault() ? kRigExecDefaultTicks
                            : RigExecNearestTicks(time.GetValue());
}

inline UsdTimeCode
RigExecTimeCodeOf(RigExecTicks ticks)
{
    return RigExecTicksIsDefault(ticks)
               ? UsdTimeCode::Default()
               : UsdTimeCode(RigExecTicksToTimeCode(ticks));
}

} // namespace rigExec

#endif // RIGEXEC_API_USD_TICKS_H
