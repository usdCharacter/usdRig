#ifndef RIGEXEC_API_TICKS_H
#define RIGEXEC_API_TICKS_H

#include <cmath>
#include <cstdint>
#include <limits>

namespace rigExec {

using RigExecTicks = int64_t;

inline constexpr RigExecTicks kRigExecTicksPerTimeCode = 705600;

inline constexpr RigExecTicks kRigExecDefaultTicks =
    std::numeric_limits<RigExecTicks>::min();

inline constexpr RigExecTicks kRigExecMaxTicks = (RigExecTicks(1) << 53) - 1;

constexpr bool
RigExecTicksIsDefault(RigExecTicks ticks)
{
    return ticks == kRigExecDefaultTicks;
}

constexpr RigExecTicks
RigExecTicksOfTimeCodes(int64_t timeCodes)
{
    return timeCodes * kRigExecTicksPerTimeCode;
}

inline double
RigExecTicksToTimeCode(RigExecTicks ticks)
{
    if (ticks == kRigExecDefaultTicks)
        return std::numeric_limits<double>::quiet_NaN();
    return double(ticks) / double(kRigExecTicksPerTimeCode);
}

enum class RigExecTicksConversion {
    Exact,
    Rounded,
    OutOfRange,
};

struct RigExecTicksResult {
    RigExecTicks ticks = kRigExecDefaultTicks;
    RigExecTicksConversion conversion = RigExecTicksConversion::Exact;
};

inline RigExecTicksResult
RigExecTicksFromTimeCode(double time)
{
    if (std::isnan(time))
        return {};
    const double scaled = time * double(kRigExecTicksPerTimeCode);
    if (!(std::fabs(scaled) <= double(kRigExecMaxTicks)))
        return {scaled < 0 ? -kRigExecMaxTicks : kRigExecMaxTicks,
                RigExecTicksConversion::OutOfRange};
    const RigExecTicks ticks = RigExecTicks(std::llround(scaled));
    return {ticks, RigExecTicksToTimeCode(ticks) == time
                       ? RigExecTicksConversion::Exact
                       : RigExecTicksConversion::Rounded};
}

inline RigExecTicks
RigExecNearestTicks(double time)
{
    return RigExecTicksFromTimeCode(time).ticks;
}

} // namespace rigExec

#endif // RIGEXEC_API_TICKS_H
