"""Float tolerance kinds for tests that compare RigExec results.

A twin of tests/rigExecTestTol.h: the same kind names and values for
RigExecReal = float, and the magnitude rules of the float32 plan
(lengths 2^-17 L, unitless 2^-17, weights 2^-20, scalars and degrees
2^-17 max(1, |ref|)), never below the check's double tolerance. A point
frame is compared as its landmarks (origin and axis tips), which are
lengths. Comparisons of pure Python or USD double math keep their own
tolerances.
"""

REAL_IS_FLOAT = True


def ByReal(doubleValue, floatValue):
    return floatValue if REAL_IS_FLOAT else doubleValue


Loose = ByReal(1e-8, 2.0 ** -13)
Solve = ByReal(1e-9, 2.0 ** -15)
Compose = ByReal(1e-10, 2.0 ** -16)
Accumulate = ByReal(1e-11, 2.0 ** -17)
Reconstruct = ByReal(1e-12, 2.0 ** -17)
RoundTrip = ByReal(1e-13, 2.0 ** -18)
UnitNorm = ByReal(1e-14, 2.0 ** -19)
Roundoff = ByReal(1e-15, 2.0 ** -20)

DoubleLoose = 1e-8
DoubleSolve = 1e-9
DoubleReconstruct = 1e-12
DoubleRoundTrip = 1e-13


def ScalarRule(doubleValue, reference):
    rule = 2.0 ** -17 * max(1.0, abs(reference))
    return max(rule, doubleValue)


def Degrees(degrees):
    return ByReal(1e-6, ScalarRule(1e-6, degrees))


def DegreesLoose(degrees):
    return ByReal(1e-5, ScalarRule(1e-5, degrees))


def Length(doubleValue, extent):
    return ByReal(doubleValue,
                  max(doubleValue, 2.0 ** -17 * max(1.0, abs(extent))))


def Unitless(doubleValue):
    return ByReal(doubleValue, max(doubleValue, 2.0 ** -17))


def Weight(doubleValue):
    return ByReal(doubleValue, max(doubleValue, 2.0 ** -20))


def Scalar(doubleValue, reference):
    return ByReal(doubleValue, ScalarRule(doubleValue, reference))


def CloseScalar(value, reference, doubleValue):
    return abs(value - reference) <= Scalar(doubleValue, reference)


def ClosePoint(a, b, extent, doubleValue):
    tolerance = Length(doubleValue, extent)
    a = list(a)
    b = list(b)
    return len(a) == len(b) and all(
        abs(p - q) <= tolerance for p, q in zip(a, b))


def CloseUnit(a, b, doubleValue):
    tolerance = Unitless(doubleValue)
    a = list(a)
    b = list(b)
    return len(a) == len(b) and all(
        abs(p - q) <= tolerance for p, q in zip(a, b))


def CloseWeights(a, b, doubleValue):
    tolerance = Weight(doubleValue)
    a = list(a)
    b = list(b)
    return len(a) == len(b) and all(
        abs(p - q) <= tolerance for p, q in zip(a, b))


def _Flat(matrix):
    if hasattr(matrix, "GetRow"):
        return [matrix[r][c] for r in range(4) for c in range(4)]
    values = list(matrix)
    if values and hasattr(values[0], "__len__"):
        return [v for row in values for v in row]
    return values


def _Landmarks(flat):
    origin = flat[12:15]
    tips = [[origin[k] + flat[row * 4 + k] for k in range(3)]
            for row in range(3)]
    return list(origin) + [v for tip in tips for v in tip]


def CloseFrame(a, b, extent, doubleValue):
    a = _Flat(a)
    b = _Flat(b)
    if len(a) != 16 or len(b) != 16:
        return False
    return ClosePoint(_Landmarks(a), _Landmarks(b), extent, doubleValue)


def CloseMatrix(a, b, extent, doubleValue):
    a = _Flat(a)
    b = _Flat(b)
    if len(a) != 16 or len(b) != 16:
        return False
    linear = Unitless(doubleValue)
    length = Length(doubleValue, extent)
    for index, (p, q) in enumerate(zip(a, b)):
        tolerance = length if index >= 12 else linear
        if abs(p - q) > tolerance:
            return False
    return True
