#ifndef RIGEXEC_TESTS_TEST_TOL_H
#define RIGEXEC_TESTS_TEST_TOL_H

namespace RigExecTestTol {

inline constexpr double Loose = 1e-8;
inline constexpr double Solve = 1e-9;
inline constexpr double Compose = 1e-10;
inline constexpr double Accumulate = 1e-11;
inline constexpr double Reconstruct = 1e-12;
inline constexpr double RoundTrip = 1e-13;
inline constexpr double UnitNorm = 1e-14;
inline constexpr double Roundoff = 1e-15;

} // namespace RigExecTestTol

#endif
