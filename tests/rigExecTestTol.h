#ifndef RIGEXEC_TESTS_TEST_TOL_H
#define RIGEXEC_TESTS_TEST_TOL_H

#include "rigExecMath/real.h"

#include <type_traits>

namespace RigExecTestTol {

template <class Real>
constexpr double
ByReal(double doubleValue, double floatValue)
{
    return std::is_same<Real, float>::value ? floatValue : doubleValue;
}

inline constexpr double Loose = ByReal<rigExec::RigExecReal>(1e-8, 0x1p-13);
inline constexpr double Solve = ByReal<rigExec::RigExecReal>(1e-9, 0x1p-15);
inline constexpr double Compose = ByReal<rigExec::RigExecReal>(1e-10, 0x1p-16);
inline constexpr double Accumulate =
    ByReal<rigExec::RigExecReal>(1e-11, 0x1p-17);
inline constexpr double Reconstruct =
    ByReal<rigExec::RigExecReal>(1e-12, 0x1p-17);
inline constexpr double RoundTrip =
    ByReal<rigExec::RigExecReal>(1e-13, 0x1p-18);
inline constexpr double UnitNorm = ByReal<rigExec::RigExecReal>(1e-14, 0x1p-19);
inline constexpr double Roundoff = ByReal<rigExec::RigExecReal>(1e-15, 0x1p-20);

constexpr double
ScalarRule(double doubleValue, double reference)
{
    const double magnitude = reference < 0 ? -reference : reference;
    const double rule = 0x1p-17 * (magnitude > 1.0 ? magnitude : 1.0);
    return rule > doubleValue ? rule : doubleValue;
}

constexpr double
Degrees(double degrees)
{
    return ByReal<rigExec::RigExecReal>(1e-6, ScalarRule(1e-6, degrees));
}

constexpr double
DegreesLoose(double degrees)
{
    return ByReal<rigExec::RigExecReal>(1e-5, ScalarRule(1e-5, degrees));
}

inline constexpr double DoubleLoose = 1e-8;
inline constexpr double DoubleSolve = 1e-9;
inline constexpr double DoubleReconstruct = 1e-12;
inline constexpr double DoubleRoundTrip = 1e-13;

} // namespace RigExecTestTol

#endif
