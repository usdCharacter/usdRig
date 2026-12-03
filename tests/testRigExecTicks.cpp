#include "rigExec/api/ticks.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace rigExec;

namespace {

int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
            ++failures;                                                        \
        }                                                                      \
    } while (0)

bool
SameBits(double a, double b)
{
    uint64_t x = 0, y = 0;
    std::memcpy(&x, &a, sizeof(x));
    std::memcpy(&y, &b, sizeof(y));
    return x == y;
}

void
CheckExact(double time, RigExecTicks expected)
{
    const RigExecTicksResult r = RigExecTicksFromTimeCode(time);
    CHECK(r.conversion == RigExecTicksConversion::Exact);
    CHECK(r.ticks == expected);
    CHECK(RigExecTicksToTimeCode(r.ticks) == time);
}

void
TestWholeAndSubframes()
{
    for (int64_t f = -100000; f <= 100000; f += 7)
        CheckExact(double(f), RigExecTicksOfTimeCodes(f));
    const int dens[] = {2,  3,  4,  5,  6,  7,  8,  9,  10,
                        12, 14, 15, 16, 20, 24, 25, 30, 100};
    for (const int den : dens) {
        const RigExecTicks step = kRigExecTicksPerTimeCode / den;
        CHECK(step * den == kRigExecTicksPerTimeCode);
        for (int64_t f = -50; f <= 50; ++f)
            for (int k = 0; k < den; ++k) {
                const double time = double(f) + double(k) / double(den);
                const double rational = double(f * den + k) / double(den);
                const RigExecTicks ticks =
                    RigExecTicksOfTimeCodes(f) + step * k;
                CheckExact(rational, ticks);
                CHECK(RigExecNearestTicks(time) == ticks);
            }
    }
    CheckExact(1.5, 1058400);
    CheckExact(7.5, 5292000);
    CheckExact(1012.5, 714420000);
    CheckExact(1.0 / 24.0, 29400);
}

void
TestSpecials()
{
    const RigExecTicksResult def =
        RigExecTicksFromTimeCode(std::numeric_limits<double>::quiet_NaN());
    CHECK(def.conversion == RigExecTicksConversion::Exact);
    CHECK(RigExecTicksIsDefault(def.ticks));
    CHECK(std::isnan(RigExecTicksToTimeCode(kRigExecDefaultTicks)));
    CHECK(!RigExecTicksIsDefault(0));

    const RigExecTicksResult negZero = RigExecTicksFromTimeCode(-0.0);
    CHECK(negZero.ticks == 0);
    CHECK(negZero.conversion == RigExecTicksConversion::Exact);
    CHECK(SameBits(RigExecTicksToTimeCode(0), 0.0));

    const RigExecTicksResult off = RigExecTicksFromTimeCode(1.001);
    CHECK(off.conversion == RigExecTicksConversion::Rounded);
    CHECK(off.ticks == 706306);

    const double inf = std::numeric_limits<double>::infinity();
    CHECK(RigExecTicksFromTimeCode(inf).conversion ==
          RigExecTicksConversion::OutOfRange);
    CHECK(RigExecTicksFromTimeCode(inf).ticks == kRigExecMaxTicks);
    CHECK(RigExecTicksFromTimeCode(-inf).ticks == -kRigExecMaxTicks);
    CHECK(RigExecTicksFromTimeCode(-std::numeric_limits<double>::max())
              .conversion == RigExecTicksConversion::OutOfRange);
    CHECK(double(kRigExecMaxTicks) == std::ldexp(1.0, 53) - 1.0);
}

} // namespace

int
main()
{
    TestWholeAndSubframes();
    TestSpecials();
    if (failures) {
        std::printf("%d failures\n", failures);
        return 1;
    }
    std::printf("ok\n");
    return 0;
}
