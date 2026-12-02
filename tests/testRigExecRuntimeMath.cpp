// testRigExecRuntimeMath: bitwise equivalence of the vendored runtime math
// against Gf. USD is linked into the TEST only -- never into the runtime.
// Every comparison is exact (bitwise, including signed zeros and NaN
// payloads): the runtime must perform the SAME operations in the SAME
// order as Gf. Randomized inputs (fixed seed) plus edge cases.
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecGfGeometry.h"
#include "rigExecTestTol.h"

#include "rigExecMath/dualQuatMath.h"

#include "pxr/base/gf/matrix3d.h"
#include "pxr/base/gf/matrix3f.h"
#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/matrix4f.h"
#include "pxr/base/gf/quatd.h"
#include "pxr/base/gf/quatf.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec2d.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/gf/vec4d.h"
#include "pxr/base/gf/vec4f.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

int _failures = 0;
std::string _context;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++_failures;                                                       \
            std::printf("FAIL %s:%d [%s]: %s\n", __FILE__, __LINE__,           \
                        _context.c_str(), #cond);                              \
        }                                                                      \
    } while (0)

uint64_t _rngState = 0x243F6A8885A308D3ull;

uint64_t
_NextBits()
{
    uint64_t x = _rngState;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    _rngState = x;
    return x * 0x2545F4914F6CDD1Dull;
}

double
_RandDouble(double lo = -10.0, double hi = 10.0)
{
    const double t = (double)(_NextBits() >> 11) * (1.0 / 9007199254740992.0);
    return lo + t * (hi - lo);
}

float
_RandFloat(float lo = -10.0f, float hi = 10.0f)
{
    return float(_RandDouble(lo, hi));
}

bool
_SameBits(double a, double b)
{
    uint64_t ua, ub;
    std::memcpy(&ua, &a, sizeof(ua));
    std::memcpy(&ub, &b, sizeof(ub));
    return ua == ub;
}

bool
_SameBits(float a, float b)
{
    uint32_t ua, ub;
    std::memcpy(&ua, &a, sizeof(ua));
    std::memcpy(&ub, &b, sizeof(ub));
    return ua == ub;
}

bool
_SameVec3d(const GfVec3d &a, const rigExec::RrVec3d &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]) &&
           _SameBits(a[2], b[2]);
}

bool
_SameVec3f(const GfVec3f &a, const rigExec::RrVec3f &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]) &&
           _SameBits(a[2], b[2]);
}

bool
_SameVec2d(const GfVec2d &a, const rigExec::RrVec2d &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]);
}

bool
_SameVec2f(const GfVec2f &a, const rigExec::RrVec2f &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]);
}

bool
_SameVec4d(const GfVec4d &a, const rigExec::RrVec4d &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]) &&
           _SameBits(a[2], b[2]) && _SameBits(a[3], b[3]);
}

bool
_SameMat3d(const GfMatrix3d &a, const rigExec::RrMat3d &b)
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (!_SameBits(a[r][c], b[r][c])) {
                return false;
            }
        }
    }
    return true;
}

bool
_SameMat4d(const GfMatrix4d &a, const rigExec::RrMat4d &b)
{
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!_SameBits(a[r][c], b[r][c])) {
                return false;
            }
        }
    }
    return true;
}

bool
_SameQuatd(const GfQuatd &a, const rigExec::RrQuatd &b)
{
    return _SameBits(a.GetReal(), b.GetReal()) &&
           _SameVec3d(a.GetImaginary(), b.GetImaginary());
}

bool
_SameRotation(const GfRotation &a, const rigExec::RrRotation &b)
{
    return _SameVec3d(a.GetAxis(), b.GetAxis()) &&
           _SameBits(a.GetAngle(), b.GetAngle());
}

GfVec3d
_RandGfVec3d()
{
    return GfVec3d(_RandDouble(), _RandDouble(), _RandDouble());
}

rigExec::RrVec3d
_ToRr(const GfVec3d &v)
{
    return rigExec::RrVec3d(v[0], v[1], v[2]);
}

GfVec3f
_RandGfVec3f()
{
    return GfVec3f(_RandFloat(), _RandFloat(), _RandFloat());
}

rigExec::RrVec3f
_ToRr(const GfVec3f &v)
{
    return rigExec::RrVec3f(v[0], v[1], v[2]);
}

GfVec2d
_RandGfVec2d()
{
    return GfVec2d(_RandDouble(), _RandDouble());
}

rigExec::RrVec2d
_ToRr(const GfVec2d &v)
{
    return rigExec::RrVec2d(v[0], v[1]);
}

GfVec2f
_RandGfVec2f()
{
    return GfVec2f(_RandFloat(), _RandFloat());
}

rigExec::RrVec2f
_ToRr(const GfVec2f &v)
{
    return rigExec::RrVec2f(v[0], v[1]);
}

GfVec4d
_RandGfVec4d()
{
    return GfVec4d(_RandDouble(), _RandDouble(), _RandDouble(), _RandDouble());
}

rigExec::RrVec4d
_ToRr(const GfVec4d &v)
{
    return rigExec::RrVec4d(v[0], v[1], v[2], v[3]);
}

GfMatrix3d
_RandGfMat3d()
{
    return GfMatrix3d(_RandDouble(), _RandDouble(), _RandDouble(),
                      _RandDouble(), _RandDouble(), _RandDouble(),
                      _RandDouble(), _RandDouble(), _RandDouble());
}

rigExec::RrMat3d
_ToRr(const GfMatrix3d &m)
{
    return rigExec::RrMat3d(m[0][0], m[0][1], m[0][2], m[1][0], m[1][1],
                            m[1][2], m[2][0], m[2][1], m[2][2]);
}

GfMatrix4d
_RandGfMat4d()
{
    return GfMatrix4d(
        _RandDouble(), _RandDouble(), _RandDouble(), _RandDouble(),
        _RandDouble(), _RandDouble(), _RandDouble(), _RandDouble(),
        _RandDouble(), _RandDouble(), _RandDouble(), _RandDouble(),
        _RandDouble(), _RandDouble(), _RandDouble(), _RandDouble());
}

rigExec::RrMat4d
_ToRr(const GfMatrix4d &m)
{
    return rigExec::RrMat4d(
        m[0][0], m[0][1], m[0][2], m[0][3], m[1][0], m[1][1], m[1][2], m[1][3],
        m[2][0], m[2][1], m[2][2], m[2][3], m[3][0], m[3][1], m[3][2], m[3][3]);
}

GfQuatd
_RandGfQuatd()
{
    return GfQuatd(_RandDouble(), _RandGfVec3d());
}

rigExec::RrQuatd
_ToRr(const GfQuatd &q)
{
    return rigExec::RrQuatd(q.GetReal(), _ToRr(q.GetImaginary()));
}

bool
_SameVec4f(const GfVec4f &a, const rigExec::RrVec4f &b)
{
    return _SameBits(a[0], b[0]) && _SameBits(a[1], b[1]) &&
           _SameBits(a[2], b[2]) && _SameBits(a[3], b[3]);
}

bool
_SameMat3f(const GfMatrix3f &a, const rigExec::RrMat3f &b)
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (!_SameBits(a[r][c], b[r][c])) {
                return false;
            }
        }
    }
    return true;
}

bool
_SameMat4f(const GfMatrix4f &a, const rigExec::RrMat4f &b)
{
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!_SameBits(a[r][c], b[r][c])) {
                return false;
            }
        }
    }
    return true;
}

bool
_SameQuatf(const GfQuatf &a, const rigExec::RrQuatf &b)
{
    return _SameBits(a.GetReal(), b.GetReal()) &&
           _SameVec3f(a.GetImaginary(), b.GetImaginary());
}

GfVec4f
_RandGfVec4f()
{
    return GfVec4f(_RandFloat(), _RandFloat(), _RandFloat(), _RandFloat());
}

rigExec::RrVec4f
_ToRr(const GfVec4f &v)
{
    return rigExec::RrVec4f(v[0], v[1], v[2], v[3]);
}

GfMatrix3f
_RandGfMat3f()
{
    return GfMatrix3f(_RandFloat(), _RandFloat(), _RandFloat(), _RandFloat(),
                      _RandFloat(), _RandFloat(), _RandFloat(), _RandFloat(),
                      _RandFloat());
}

rigExec::RrMat3f
_ToRr(const GfMatrix3f &m)
{
    return rigExec::RrMat3f(m[0][0], m[0][1], m[0][2], m[1][0], m[1][1],
                            m[1][2], m[2][0], m[2][1], m[2][2]);
}

GfMatrix4f
_RandGfMat4f()
{
    return GfMatrix4f(_RandFloat(), _RandFloat(), _RandFloat(), _RandFloat(),
                      _RandFloat(), _RandFloat(), _RandFloat(), _RandFloat(),
                      _RandFloat(), _RandFloat(), _RandFloat(), _RandFloat(),
                      _RandFloat(), _RandFloat(), _RandFloat(), _RandFloat());
}

rigExec::RrMat4f
_ToRr(const GfMatrix4f &m)
{
    return rigExec::RrMat4f(
        m[0][0], m[0][1], m[0][2], m[0][3], m[1][0], m[1][1], m[1][2], m[1][3],
        m[2][0], m[2][1], m[2][2], m[2][3], m[3][0], m[3][1], m[3][2], m[3][3]);
}

GfQuatf
_RandGfQuatf()
{
    return GfQuatf(_RandFloat(), _RandGfVec3f());
}

rigExec::RrQuatf
_ToRr(const GfQuatf &q)
{
    return rigExec::RrQuatf(q.GetReal(), _ToRr(q.GetImaginary()));
}

template <class M>
M
_RigLikeAffine(double scaleLo, double scaleHi)
{
    using S = typename M::ScalarType;
    const GfQuatd q = _RandGfQuatd().GetNormalized();
    GfMatrix4d rotation(1.0);
    rotation.SetRotate(q);
    GfMatrix4d scale(1.0);
    scale.SetScale(GfVec3d(_RandDouble(scaleLo, scaleHi),
                           _RandDouble(scaleLo, scaleHi),
                           _RandDouble(scaleLo, scaleHi)));
    GfMatrix4d m = scale * rotation;
    m.SetTranslateOnly(_RandGfVec3d());
    M out;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out[r][c] = static_cast<S>(m[r][c]);
        }
    }
    return out;
}

void
_TestVec3d()
{
    _context = "vec3d";
    for (int i = 0; i < 2000; ++i) {
        const GfVec3d a = _RandGfVec3d();
        const GfVec3d b = _RandGfVec3d();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrVec3d ra = _ToRr(a);
        const rigExec::RrVec3d rb = _ToRr(b);
        CHECK(_SameVec3d(a + b, ra + rb));
        CHECK(_SameVec3d(a - b, ra - rb));
        CHECK(_SameVec3d(-a, -ra));
        CHECK(_SameVec3d(a * s, ra * s));
        CHECK(_SameVec3d(s * a, s * ra));
        CHECK(_SameBits(a * b, ra * rb));
        CHECK(_SameVec3d(a ^ b, ra ^ rb));
        CHECK(_SameVec3d(GfCross(a, b), rigExec::RrCross(ra, rb)));
        CHECK(_SameBits(GfDot(a, b), rigExec::RrDot(ra, rb)));
        CHECK(_SameBits(a.GetLengthSq(), ra.GetLengthSq()));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec3d(a.GetNormalized(), ra.GetNormalized()));
        CHECK((a == b) == (ra == rb));
        CHECK((a != b) == (ra != rb));
        {
            GfVec3d ma = a;
            rigExec::RrVec3d mr = ra;
            CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
            CHECK(_SameVec3d(ma, mr));
        }
        if (s != 0.0) {
            CHECK(_SameVec3d(a / s, ra / s));
        }
    }
    // Edges: zeros (eps path), tiny straddling 1e-10, huge, signed zero.
    const std::vector<GfVec3d> edges = {GfVec3d(0),
                                        GfVec3d(1e-11),
                                        GfVec3d(1e-10),
                                        GfVec3d(1e-9),
                                        GfVec3d(1e15, -1e15, 1e-15),
                                        GfVec3d(-0.0, 0.0, -1.0)};
    for (const GfVec3d &a : edges) {
        const rigExec::RrVec3d ra = _ToRr(a);
        CHECK(_SameBits(a.GetLengthSq(), ra.GetLengthSq()));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec3d(a.GetNormalized(), ra.GetNormalized()));
        GfVec3d ma = a;
        rigExec::RrVec3d mr = ra;
        CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
        CHECK(_SameVec3d(ma, mr));
        CHECK(_SameVec3d(a ^ a, ra ^ ra));
    }
}

void
_TestVec3f()
{
    _context = "vec3f";
    for (int i = 0; i < 2000; ++i) {
        const GfVec3f a = _RandGfVec3f();
        const GfVec3f b = _RandGfVec3f();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrVec3f ra = _ToRr(a);
        const rigExec::RrVec3f rb = _ToRr(b);
        CHECK(_SameVec3f(a + b, ra + rb));
        CHECK(_SameVec3f(a - b, ra - rb));
        CHECK(_SameVec3f(-a, -ra));
        CHECK(_SameVec3f(a * s, ra * s));
        CHECK(_SameVec3f(s * a, s * ra));
        CHECK(_SameBits(a * b, ra * rb));
        CHECK(_SameVec3f(a ^ b, ra ^ rb));
        CHECK(_SameVec3f(GfCross(a, b), rigExec::RrCross(ra, rb)));
        CHECK(_SameBits(GfDot(a, b), rigExec::RrDot(ra, rb)));
        CHECK(_SameBits(a.GetLengthSq(), ra.GetLengthSq()));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec3f(a.GetNormalized(), ra.GetNormalized()));
        CHECK((a == b) == (ra == rb));
        {
            GfVec3f ma = a;
            rigExec::RrVec3f mr = ra;
            CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
            CHECK(_SameVec3f(ma, mr));
        }
        if (s != 0.0) {
            CHECK(_SameVec3f(a / s, ra / s));
        }
    }
    const std::vector<GfVec3f> edges = {GfVec3f(0), GfVec3f(1e-11f),
                                        GfVec3f(1e-9f), GfVec3f(1e20f)};
    for (const GfVec3f &a : edges) {
        const rigExec::RrVec3f ra = _ToRr(a);
        CHECK(_SameVec3f(a.GetNormalized(), ra.GetNormalized()));
        GfVec3f ma = a;
        rigExec::RrVec3f mr = ra;
        CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
        CHECK(_SameVec3f(ma, mr));
    }
}

void
_TestVec2()
{
    _context = "vec2";
    for (int i = 0; i < 1000; ++i) {
        const GfVec2d a = _RandGfVec2d();
        const GfVec2d b = _RandGfVec2d();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrVec2d ra = _ToRr(a);
        const rigExec::RrVec2d rb = _ToRr(b);
        CHECK(_SameVec2d(a + b, ra + rb));
        CHECK(_SameVec2d(a - b, ra - rb));
        CHECK(_SameVec2d(a * s, ra * s));
        CHECK(_SameBits(a * b, ra * rb));
        CHECK(_SameBits(GfDot(a, b), rigExec::RrDot(ra, rb)));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec2d(a.GetNormalized(), ra.GetNormalized()));
        CHECK((a == b) == (ra == rb));
        if (s != 0.0) {
            CHECK(_SameVec2d(a / s, ra / s));
        }
        const GfVec2f fa = _RandGfVec2f();
        const GfVec2f fb = _RandGfVec2f();
        const rigExec::RrVec2f fra = _ToRr(fa);
        const rigExec::RrVec2f frb = _ToRr(fb);
        CHECK(_SameVec2f(fa + fb, fra + frb));
        CHECK(_SameVec2f(fa - fb, fra - frb));
        CHECK(_SameVec2f(fa * s, fra * s));
        CHECK(_SameBits(fa * fb, fra * frb));
        CHECK(_SameBits(fa.GetLength(), fra.GetLength()));
        CHECK(_SameVec2f(fa.GetNormalized(), fra.GetNormalized()));
    }
    const GfVec2d z(0);
    const rigExec::RrVec2d rz = _ToRr(z);
    CHECK(_SameVec2d(z.GetNormalized(), rz.GetNormalized()));
    const GfVec2f fz(0);
    const rigExec::RrVec2f frz = _ToRr(fz);
    CHECK(_SameVec2f(fz.GetNormalized(), frz.GetNormalized()));
}

void
_TestVec4d()
{
    _context = "vec4d";
    for (int i = 0; i < 1000; ++i) {
        const GfVec4d a = _RandGfVec4d();
        const GfVec4d b = _RandGfVec4d();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrVec4d ra = _ToRr(a);
        const rigExec::RrVec4d rb = _ToRr(b);
        CHECK(_SameVec4d(a + b, ra + rb));
        CHECK(_SameVec4d(a - b, ra - rb));
        CHECK(_SameVec4d(a * s, ra * s));
        CHECK(_SameBits(a * b, ra * rb));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec4d(a.GetNormalized(), ra.GetNormalized()));
        CHECK((a == b) == (ra == rb));
        if (s != 0.0) {
            CHECK(_SameVec4d(a / s, ra / s));
        }
    }
}

void
_TestFree()
{
    _context = "free";
    for (int i = 0; i < 2000; ++i) {
        const double v = _RandDouble(-5.0, 5.0);
        const double lo = _RandDouble(-5.0, 0.0);
        const double hi = _RandDouble(0.0, 5.0);
        CHECK(_SameBits(GfClamp(v, lo, hi), rigExec::RrClamp(v, lo, hi)));
        CHECK(_SameBits(GfSqrt(std::fabs(v)), rigExec::RrSqrt(std::fabs(v))));
        const float fv = _RandFloat(-5.0f, 5.0f);
        CHECK(_SameBits(GfClamp(fv, (float)lo, (float)hi),
                        rigExec::RrClamp(fv, (float)lo, (float)hi)));
        CHECK(_SameBits(GfSqrt(std::fabs(fv)), rigExec::RrSqrt(std::fabs(fv))));
        CHECK(rigExec::RrIsClose(v, lo, 0.5) == GfIsClose(v, lo, 0.5));
        const GfVec3d a = _RandGfVec3d();
        const GfVec3d b = _RandGfVec3d();
        CHECK(rigExec::RrIsClose(_ToRr(a), _ToRr(b), 0.5) ==
              GfIsClose(a, b, 0.5));
        CHECK(_SameBits(GfSqr(v), rigExec::RrSqr(v)));
        CHECK(_SameBits(GfRadiansToDegrees(v), rigExec::RrRadiansToDegrees(v)));
        CHECK(_SameBits(GfDegreesToRadians(v), rigExec::RrDegreesToRadians(v)));
        double gs, gc, rs, rc;
        GfSinCos(v, &gs, &gc);
        rigExec::RrSinCos(v, &rs, &rc);
        CHECK(_SameBits(gs, rs));
        CHECK(_SameBits(gc, rc));
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(_SameBits(GfClamp(nan, -1.0, 1.0), rigExec::RrClamp(nan, -1.0, 1.0)));
}

void
_TestMat3d()
{
    _context = "mat3d";
    for (int i = 0; i < 1000; ++i) {
        const GfMatrix3d a = _RandGfMat3d();
        const GfMatrix3d b = _RandGfMat3d();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrMat3d ra = _ToRr(a);
        const rigExec::RrMat3d rb = _ToRr(b);
        CHECK(_SameMat3d(a * b, ra * rb));
        CHECK(_SameMat3d(a * s, ra * s));
        CHECK(_SameMat3d(s * a, s * ra));
        CHECK(_SameMat3d(a + b, ra + rb));
        CHECK(_SameMat3d(a - b, ra - rb));
        CHECK(_SameMat3d(-a, -ra));
        CHECK(_SameMat3d(a.GetTranspose(), ra.GetTranspose()));
        CHECK(_SameBits(a.GetDeterminant(), ra.GetDeterminant()));
        CHECK(_SameMat3d(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        for (int r = 0; r < 3; ++r) {
            CHECK(_SameVec3d(a.GetRow(r), ra.GetRow(r)));
            CHECK(_SameVec3d(a.GetColumn(r), ra.GetColumn(r)));
        }
        {
            GfMatrix3d g = a;
            rigExec::RrMat3d rr = ra;
            const GfVec3d v = _RandGfVec3d();
            g.SetRow(1, v);
            rr.SetRow(1, _ToRr(v));
            g.SetColumn(2, v);
            rr.SetColumn(2, _ToRr(v));
            CHECK(_SameMat3d(g, rr));
        }
    }
    // Singular: all zeros, all ones, duplicated rows.
    const std::vector<GfMatrix3d> singulars = {
        GfMatrix3d(0.0), GfMatrix3d(1, 1, 1, 1, 1, 1, 1, 1, 1),
        GfMatrix3d(1, 2, 3, 1, 2, 3, 4, 5, 6)};
    for (const GfMatrix3d &a : singulars) {
        CHECK(_SameMat3d(a.GetInverse(), _ToRr(a).GetInverse()));
        CHECK(_SameBits(a.GetDeterminant(), _ToRr(a).GetDeterminant()));
    }
}

void
_TestMat4d()
{
    _context = "mat4d";
    for (int i = 0; i < 1000; ++i) {
        const GfMatrix4d a = _RandGfMat4d();
        const GfMatrix4d b = _RandGfMat4d();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrMat4d ra = _ToRr(a);
        const rigExec::RrMat4d rb = _ToRr(b);
        CHECK(_SameMat4d(a * b, ra * rb));
        CHECK(_SameMat4d(a * s, ra * s));
        CHECK(_SameMat4d(a + b, ra + rb));
        CHECK(_SameMat4d(a - b, ra - rb));
        CHECK(_SameMat4d(-a, -ra));
        CHECK(_SameMat4d(a.GetTranspose(), ra.GetTranspose()));
        CHECK(_SameBits(a.GetDeterminant(), ra.GetDeterminant()));
        CHECK(_SameBits(a.GetDeterminant3(), ra.GetDeterminant3()));
        CHECK(_SameMat4d(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        for (int r = 0; r < 4; ++r) {
            CHECK(_SameVec4d(a.GetRow(r), ra.GetRow(r)));
            CHECK(_SameVec4d(a.GetColumn(r), ra.GetColumn(r)));
        }
        {
            GfMatrix4d g = a;
            rigExec::RrMat4d rr = ra;
            const GfVec4d w = _RandGfVec4d();
            g.SetRow(1, w);
            rr.SetRow(1, _ToRr(w));
            g.SetColumn(2, w);
            rr.SetColumn(2, _ToRr(w));
            CHECK(_SameMat4d(g, rr));
        }
        const GfVec3d v = _RandGfVec3d();
        const GfVec4d w = _RandGfVec4d();
        CHECK(_SameVec3d(a.Transform(v), ra.Transform(_ToRr(v))));
        CHECK(_SameVec3d(a.TransformDir(v), ra.TransformDir(_ToRr(v))));
        CHECK(_SameVec3d(a.TransformAffine(v), ra.TransformAffine(_ToRr(v))));
        CHECK(_SameVec4d(a * w, ra * _ToRr(w)));
        CHECK(_SameVec4d(w * a, _ToRr(w) * ra));
        CHECK(_SameVec4d(a * w, ra * _ToRr(w)));
        CHECK(_SameVec3d(a.ExtractTranslation(), ra.ExtractTranslation()));
        CHECK(
            _SameMat3d(a.ExtractRotationMatrix(), ra.ExtractRotationMatrix()));
        CHECK(_SameQuatd(a.ExtractRotationQuat(), ra.ExtractRotationQuat()));
        CHECK(_SameRotation(a.ExtractRotation(), ra.ExtractRotation()));
        for (int row = 0; row < 4; ++row) {
            CHECK(_SameVec4d(a.GetRow(row), ra.GetRow(row)));
        }
        {
            GfMatrix4d ma = a;
            rigExec::RrMat4d mr = ra;
            ma.SetRow(2, w);
            mr.SetRow(2, _ToRr(w));
            CHECK(_SameMat4d(ma, mr));
            ma.SetTranslateOnly(v);
            mr.SetTranslateOnly(_ToRr(v));
            CHECK(_SameMat4d(ma, mr));
            ma.SetIdentity();
            mr.SetIdentity();
            CHECK(_SameMat4d(ma, mr));
            ma.SetScale(2.5);
            mr.SetScale(2.5);
            CHECK(_SameMat4d(ma, mr));
        }
        {
            const GfQuatd q = _RandGfQuatd().GetNormalized();
            GfMatrix4d ma = a;
            rigExec::RrMat4d mr = ra;
            ma.SetRotate(q);
            mr.SetRotate(_ToRr(q));
            CHECK(_SameMat4d(ma, mr));
            ma.SetRotateOnly(q);
            mr.SetRotateOnly(_ToRr(q));
            CHECK(_SameMat4d(ma, mr));
        }
        {
            const GfMatrix3d m3 = _RandGfMat3d();
            GfMatrix4d ma = a;
            rigExec::RrMat4d mr = ra;
            ma.SetRotate(m3);
            mr.SetRotate(_ToRr(m3));
            CHECK(_SameMat4d(ma, mr));
            ma.SetRotateOnly(m3);
            mr.SetRotateOnly(_ToRr(m3));
            CHECK(_SameMat4d(ma, mr));
        }
        {
            GfMatrix4d ma = a;
            rigExec::RrMat4d mr = ra;
            CHECK(ma.Orthonormalize(false) == mr.Orthonormalize(false));
            CHECK(_SameMat4d(ma, mr));
        }
    }
    const std::vector<GfMatrix4d> singulars = {
        GfMatrix4d(0.0),
        GfMatrix4d(1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1)};
    for (const GfMatrix4d &a : singulars) {
        CHECK(_SameMat4d(a.GetInverse(), _ToRr(a).GetInverse()));
        CHECK(_SameBits(a.GetDeterminant(), _ToRr(a).GetDeterminant()));
        CHECK(_SameQuatd(a.ExtractRotationQuat(),
                         _ToRr(a).ExtractRotationQuat()));
    }
    // Projective Transform (w != 0/1) and the identity fast path.
    for (int i = 0; i < 200; ++i) {
        GfMatrix4d a = _RandGfMat4d();
        a[0][3] = _RandDouble();
        a[3][3] = _RandDouble(-2.0, 2.0);
        const GfVec3d v = _RandGfVec3d();
        CHECK(_SameVec3d(a.Transform(v), _ToRr(a).Transform(_ToRr(v))));
    }
    {
        const GfMatrix4d a(1.0);
        const GfVec3d v = _RandGfVec3d();
        CHECK(_SameVec3d(a.Transform(v), _ToRr(a).Transform(_ToRr(v))));
        CHECK(_SameVec3d(a.TransformDir(v), _ToRr(a).TransformDir(_ToRr(v))));
    }
}

void
_TestQuatd()
{
    _context = "quatd";
    for (int i = 0; i < 2000; ++i) {
        const GfQuatd a = _RandGfQuatd();
        const GfQuatd b = _RandGfQuatd();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrQuatd ra = _ToRr(a);
        const rigExec::RrQuatd rb = _ToRr(b);
        CHECK(_SameQuatd(a + b, ra + rb));
        CHECK(_SameQuatd(a - b, ra - rb));
        CHECK(_SameQuatd(a * b, ra * rb));
        CHECK(_SameQuatd(a * s, ra * s));
        CHECK(_SameQuatd(s * a, s * ra));
        CHECK(_SameQuatd(-a, -ra));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameQuatd(a.GetNormalized(), ra.GetNormalized()));
        CHECK(_SameQuatd(a.GetConjugate(), ra.GetConjugate()));
        CHECK(_SameQuatd(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        {
            GfQuatd ma = a;
            rigExec::RrQuatd mr = ra;
            CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
            CHECK(_SameQuatd(ma, mr));
        }
        if (s != 0.0) {
            CHECK(_SameQuatd(a / s, ra / s));
        }
        const GfVec3d v = _RandGfVec3d();
        CHECK(_SameVec3d(a.Transform(v), ra.Transform(_ToRr(v))));
        const double alpha = _RandDouble(0.0, 1.0);
        CHECK(_SameQuatd(
            GfSlerp(alpha, a.GetNormalized(), b.GetNormalized()),
            rigExec::RrSlerp(alpha, ra.GetNormalized(), rb.GetNormalized())));
    }
    // Short quaternions normalize to identity.
    const std::vector<GfQuatd> shorts = {GfQuatd(0.0, GfVec3d(0)),
                                         GfQuatd(1e-12, GfVec3d(1e-12))};
    for (const GfQuatd &a : shorts) {
        CHECK(_SameQuatd(a.GetNormalized(), _ToRr(a).GetNormalized()));
        GfQuatd ma = a;
        rigExec::RrQuatd mr = _ToRr(a);
        CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
        CHECK(_SameQuatd(ma, mr));
    }
}

void
_TestRotation()
{
    _context = "rotation";
    for (int i = 0; i < 1000; ++i) {
        const GfVec3d axis = _RandGfVec3d();
        const double angle = _RandDouble(-720.0, 720.0);
        const GfRotation a(axis, angle);
        const rigExec::RrRotation ra(_ToRr(axis), angle);
        CHECK(_SameRotation(a, ra));
        CHECK(_SameQuatd(a.GetQuat(), ra.GetQuat()));
        CHECK(_SameRotation(a.GetInverse(), ra.GetInverse()));
        CHECK(_SameVec3d(a.GetAxis(), ra.GetAxis()));
        CHECK(_SameBits(a.GetAngle(), ra.GetAngle()));
        const GfVec3d v = _RandGfVec3d();
        CHECK(_SameVec3d(a.TransformDir(v), ra.TransformDir(_ToRr(v))));
        const GfQuatd q = _RandGfQuatd();
        const GfRotation b(q);
        const rigExec::RrRotation rb(_ToRr(q));
        CHECK(_SameRotation(b, rb));
        const GfVec3d from = _RandGfVec3d();
        const GfVec3d to = _RandGfVec3d();
        const GfRotation c(from, to);
        const rigExec::RrRotation rc(_ToRr(from), _ToRr(to));
        CHECK(_SameRotation(c, rc));
        const GfVec3d e0 = _RandGfVec3d().GetNormalized();
        GfVec3d e1 = _RandGfVec3d();
        e1 -= e0 * (e0 * e1);
        e1.Normalize();
        const GfVec3d e2 = GfCross(e0, e1);
        CHECK(_SameVec3d(a.Decompose(e0, e1, e2),
                         ra.Decompose(_ToRr(e0), _ToRr(e1), _ToRr(e2))));
    }
    // Parallel/opposite SetRotateInto branches, identity, half turns.
    const GfVec3d x(1, 0, 0);
    const std::vector<std::pair<GfVec3d, GfVec3d>> pairs = {
        {x, x},
        {x, GfVec3d(1.00000001, 0, 0)},
        {x, -x},
        {x, GfVec3d(-1.00000001, 0, 0)},
        {GfVec3d(0), GfVec3d(0, 1, 0)},
    };
    for (const auto &p : pairs) {
        const GfRotation a(p.first, p.second);
        const rigExec::RrRotation ra(_ToRr(p.first), _ToRr(p.second));
        CHECK(_SameRotation(a, ra));
    }
    for (double angle : {0.0, 90.0, 180.0, 270.0, 360.0, -180.0}) {
        const GfRotation a(x, angle);
        const rigExec::RrRotation ra(_ToRr(x), angle);
        CHECK(_SameQuatd(a.GetQuat(), ra.GetQuat()));
        CHECK(_SameVec3d(
            a.Decompose(GfVec3d(1, 0, 0), GfVec3d(0, 1, 0), GfVec3d(0, 0, 1)),
            ra.Decompose(rigExec::RrVec3d(1, 0, 0), rigExec::RrVec3d(0, 1, 0),
                         rigExec::RrVec3d(0, 0, 1))));
    }
}

void
_TestPartialTransformShortestArc()
{
    // Sweep both signs through matrix-to-quaternion extraction branches.
    // The expected transform rotates about a known off-origin pivot.
    const GfVec3d pivot(2, -3, 7);
    for (const GfVec3d rawAxis : {GfVec3d(1, 0, 0), GfVec3d(0, 1, 0),
                                  GfVec3d(0, 0, 1), GfVec3d(1, -2, 3)}) {
        const GfVec3d axis = rawAxis.GetNormalized();
        for (int angle = -175; angle <= 175; angle += 5) {
            _context = "partial shortest arc " + std::to_string(angle);
            GfMatrix4d transform(1);
            transform.SetRotate(GfRotation(axis, double(angle)));
            transform.SetTranslateOnly(pivot - transform.TransformDir(pivot) +
                                       axis * 0.7);
            const auto runtimeTransform = _ToRr(transform);
            for (double weight : {0.0, 0.125, 0.5, 0.9, 1.0}) {
                const GfMatrix4d native =
                    rigExec::RigExecToGf(rigExec::RigExecPartialTransform(
                        rigExec::RrMat4r(runtimeTransform),
                        rigExec::RigExecToReal(weight)));
                const rigExec::RrMat4d runtime(rigExec::RrPartialTransform(
                    rigExec::RrMat4r(runtimeTransform),
                    rigExec::RigExecToReal(weight)));
                CHECK(_SameMat4d(native, runtime));
                GfMatrix4d expected(1);
                expected.SetRotate(GfRotation(axis, angle * weight));
                expected.SetTranslateOnly(pivot - expected.TransformDir(pivot) +
                                          axis * (0.7 * weight));
                for (int row = 0; row < 4; ++row) {
                    for (int col = 0; col < 4; ++col) {
                        CHECK(std::abs(native[row][col] - expected[row][col]) <
                              RigExecTestTol::Accumulate);
                    }
                }
            }
        }
    }
}

void
_TestAffine34()
{
    using namespace rigExec;
    _context = "Affine34";
    static_assert(sizeof(RrAffine34r) == 12 * sizeof(RigExecReal), "");
    static_assert(std::is_same<RrMat4r, RrMat4T<RigExecReal>>::value, "");
    for (int i = 0; i < 200; ++i) {
        RrMat4d m;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                m[r][c] = _RandDouble();
            }
        }
        m[0][3] = 0.0;
        m[1][3] = 0.0;
        m[2][3] = 0.0;
        m[3][3] = 1.0;
        CHECK(RrIsAffine(m));
        const RrAffine34T<double> a = RrAffine34FromMat4<double>(m);
        const RrMat4d back = RrMat4FromAffine34(a);
        bool same = true;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                same = same && _SameBits(back[r][c], m[r][c]);
            }
        }
        CHECK(same);
        CHECK(RrAffine34FromMat4<double>(back) == a);

        RrAffine34T<float> f;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                f[r][c] = _RandFloat();
            }
        }
        const RrMat4d wide = RrMat4FromAffine34(f);
        bool exact = RrIsAffine(wide);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                exact = exact && _SameBits(float(wide[r][c]), f[r][c]) &&
                        _SameBits(wide[r][c], double(f[r][c]));
            }
        }
        CHECK(exact);
        CHECK(RrAffine34FromMat4<float>(wide) == f);
    }
    RrMat4d projective(1.0);
    projective[2][3] = 0.5;
    CHECK(!RrIsAffine(projective));
}

void
_TestVec4f()
{
    _context = "vec4f";
    for (int i = 0; i < 1000; ++i) {
        const GfVec4f a = _RandGfVec4f();
        const GfVec4f b = _RandGfVec4f();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrVec4f ra = _ToRr(a);
        const rigExec::RrVec4f rb = _ToRr(b);
        CHECK(_SameVec4f(a + b, ra + rb));
        CHECK(_SameVec4f(a - b, ra - rb));
        CHECK(_SameVec4f(-a, -ra));
        CHECK(_SameVec4f(a * s, ra * s));
        CHECK(_SameVec4f(s * a, s * ra));
        CHECK(_SameBits(a * b, ra * rb));
        CHECK(_SameBits(GfDot(a, b), rigExec::RrDot(ra, rb)));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameVec4f(a.GetNormalized(), ra.GetNormalized()));
        CHECK((a == b) == (ra == rb));
        {
            GfVec4f ma = a;
            rigExec::RrVec4f mr = ra;
            CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
            CHECK(_SameVec4f(ma, mr));
        }
        if (s != 0.0) {
            CHECK(_SameVec4f(a / s, ra / s));
        }
    }
    const GfVec4f z(0);
    CHECK(_SameVec4f(z.GetNormalized(), _ToRr(z).GetNormalized()));
}

void
_TestFreeFloat()
{
    _context = "free float";
    for (int i = 0; i < 2000; ++i) {
        const float v = _RandFloat(-20.0f, 20.0f);
        float gs, gc, rs, rc;
        GfSinCos(v, &gs, &gc);
        rigExec::RrSinCos(v, &rs, &rc);
        CHECK(_SameBits(gs, rs));
        CHECK(_SameBits(gc, rc));
        const GfVec3f a = _RandGfVec3f();
        const GfVec3f b = _RandGfVec3f();
        const double tol = _RandDouble(0.0, 20.0);
        CHECK(rigExec::RrIsClose(_ToRr(a), _ToRr(b), tol) ==
              GfIsClose(a, b, tol));
        CHECK(_SameVec3f(GfVec3f::XAxis(), rigExec::RrVec3f::XAxis()));
        for (bool normalize : {true, false}) {
            GfVec3f gx = _RandGfVec3f(), gy = _RandGfVec3f(),
                    gz = _RandGfVec3f();
            rigExec::RrVec3f rx = _ToRr(gx), ry = _ToRr(gy), rz = _ToRr(gz);
            const bool gOk =
                GfVec3f::OrthogonalizeBasis(&gx, &gy, &gz, normalize);
            const bool rOk =
                rigExec::RrOrthogonalizeBasis(&rx, &ry, &rz, normalize);
            CHECK(gOk == rOk);
            CHECK(_SameVec3f(gx, rx));
            CHECK(_SameVec3f(gy, ry));
            CHECK(_SameVec3f(gz, rz));
        }
    }
}

template <class GM, class RM, class Same>
void
_CheckFactor(const GM &a, const RM &ra, Same same)
{
    GM gr, gu, gp;
    RM rr, ru, rp;
    decltype(a.ExtractTranslation()) gs, gt;
    decltype(ra.ExtractTranslation()) rs, rt;
    const bool gOk = a.Factor(&gr, &gs, &gu, &gt, &gp);
    const bool rOk = ra.Factor(&rr, &rs, &ru, &rt, &rp);
    CHECK(gOk == rOk);
    CHECK(same(gr, rr));
    CHECK(same(gu, ru));
    CHECK(same(gp, rp));
    for (int k = 0; k < 3; ++k) {
        CHECK(_SameBits(gs[k], rs[k]));
        CHECK(_SameBits(gt[k], rt[k]));
    }
    CHECK(same(a.RemoveScaleShear(), ra.RemoveScaleShear()));
}

void
_TestFactor()
{
    _context = "factor";
    for (int i = 0; i < 500; ++i) {
        const GfMatrix4d a = _RandGfMat4d();
        _CheckFactor(a, _ToRr(a),
                     [](const GfMatrix4d &g, const rigExec::RrMat4d &r) {
                         return _SameMat4d(g, r);
                     });
        const GfMatrix4f f = _RandGfMat4f();
        _CheckFactor(f, _ToRr(f),
                     [](const GfMatrix4f &g, const rigExec::RrMat4f &r) {
                         return _SameMat4f(g, r);
                     });
        const GfMatrix4d rig = _RigLikeAffine<GfMatrix4d>(0.25, 4.0);
        _CheckFactor(rig, _ToRr(rig),
                     [](const GfMatrix4d &g, const rigExec::RrMat4d &r) {
                         return _SameMat4d(g, r);
                     });
        const GfMatrix4f rigf = _RigLikeAffine<GfMatrix4f>(0.25, 4.0);
        _CheckFactor(rigf, _ToRr(rigf),
                     [](const GfMatrix4f &g, const rigExec::RrMat4f &r) {
                         return _SameMat4f(g, r);
                     });
    }
    const GfMatrix4f singular(0.0f);
    _CheckFactor(singular, _ToRr(singular),
                 [](const GfMatrix4f &g, const rigExec::RrMat4f &r) {
                     return _SameMat4f(g, r);
                 });
}

void
_TestMat3f()
{
    _context = "mat3f";
    for (int i = 0; i < 1000; ++i) {
        const GfMatrix3f a = _RandGfMat3f();
        const GfMatrix3f b = _RandGfMat3f();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrMat3f ra = _ToRr(a);
        const rigExec::RrMat3f rb = _ToRr(b);
        CHECK(_SameMat3f(a * b, ra * rb));
        CHECK(_SameMat3f(a * s, ra * s));
        CHECK(_SameMat3f(s * a, s * ra));
        CHECK(_SameMat3f(a + b, ra + rb));
        CHECK(_SameMat3f(a - b, ra - rb));
        CHECK(_SameMat3f(-a, -ra));
        CHECK(_SameMat3f(a.GetTranspose(), ra.GetTranspose()));
        CHECK(_SameBits(a.GetDeterminant(), ra.GetDeterminant()));
        CHECK(_SameMat3f(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        const GfVec3f v = _RandGfVec3f();
        CHECK(_SameVec3f(v * a, _ToRr(v) * ra));
        CHECK(_SameVec3f(a * v, ra * _ToRr(v)));
        for (int r = 0; r < 3; ++r) {
            CHECK(_SameVec3f(a.GetRow(r), ra.GetRow(r)));
            CHECK(_SameVec3f(a.GetColumn(r), ra.GetColumn(r)));
        }
        {
            GfMatrix3f g = a;
            rigExec::RrMat3f rr = ra;
            g.Orthonormalize(false);
            rigExec::RrMat3Orthonormalize(&rr);
            CHECK(_SameMat3f(g, rr));
        }
        {
            const GfQuatf q = _RandGfQuatf().GetNormalized();
            GfMatrix3f g = a;
            rigExec::RrMat3f rr = ra;
            g.SetRotate(q);
            rigExec::RrMat3SetRotate(&rr, _ToRr(q));
            CHECK(_SameMat3f(g, rr));
            CHECK(_SameQuatf(GfQuatf(g.ExtractRotation().GetQuat()),
                             rigExec::RrMat3ExtractRotationQuaternion(rr)));
        }
    }
    const std::vector<GfMatrix3f> singulars = {
        GfMatrix3f(0.0f), GfMatrix3f(1, 1, 1, 1, 1, 1, 1, 1, 1),
        GfMatrix3f(1, 2, 3, 1, 2, 3, 4, 5, 6)};
    for (const GfMatrix3f &a : singulars) {
        CHECK(_SameMat3f(a.GetInverse(), _ToRr(a).GetInverse()));
        CHECK(_SameBits(a.GetDeterminant(), _ToRr(a).GetDeterminant()));
    }
}

void
_TestMat3dPolicy()
{
    _context = "mat3d policy";
    for (int i = 0; i < 1000; ++i) {
        const GfMatrix3d a = _RandGfMat3d();
        const rigExec::RrMat3d ra = _ToRr(a);
        {
            GfMatrix3d g = a;
            rigExec::RrMat3d rr = ra;
            g.Orthonormalize(false);
            rigExec::RrMat3Orthonormalize(&rr);
            CHECK(_SameMat3d(g, rr));
        }
        {
            const GfQuatd q = _RandGfQuatd().GetNormalized();
            GfMatrix3d g = a;
            rigExec::RrMat3d rr = ra;
            g.SetRotate(q);
            rigExec::RrMat3SetRotate(&rr, _ToRr(q));
            CHECK(_SameMat3d(g, rr));
            CHECK(_SameQuatd(g.ExtractRotation().GetQuat(),
                             rigExec::RrMat3ExtractRotationQuaternion(rr)));
        }
    }
}

void
_TestMat4f()
{
    _context = "mat4f";
    for (int i = 0; i < 1000; ++i) {
        const GfMatrix4f a = _RandGfMat4f();
        const GfMatrix4f b = _RandGfMat4f();
        const double s = _RandDouble(-3.0, 3.0);
        const rigExec::RrMat4f ra = _ToRr(a);
        const rigExec::RrMat4f rb = _ToRr(b);
        CHECK(_SameMat4f(a * b, ra * rb));
        CHECK(_SameMat4f(a * s, ra * s));
        CHECK(_SameMat4f(a + b, ra + rb));
        CHECK(_SameMat4f(a - b, ra - rb));
        CHECK(_SameMat4f(-a, -ra));
        CHECK(_SameMat4f(a.GetTranspose(), ra.GetTranspose()));
        CHECK(_SameBits(a.GetDeterminant(), ra.GetDeterminant()));
        CHECK(_SameBits(a.GetDeterminant3(), ra.GetDeterminant3()));
        CHECK(_SameMat4f(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        for (int r = 0; r < 4; ++r) {
            CHECK(_SameVec4f(a.GetRow(r), ra.GetRow(r)));
            CHECK(_SameVec4f(a.GetColumn(r), ra.GetColumn(r)));
        }
        const GfVec3f v = _RandGfVec3f();
        const GfVec4f w = _RandGfVec4f();
        CHECK(_SameVec3f(a.Transform(v), ra.Transform(_ToRr(v))));
        CHECK(_SameVec3f(a.TransformDir(v), ra.TransformDir(_ToRr(v))));
        CHECK(_SameVec3f(a.TransformAffine(v), ra.TransformAffine(_ToRr(v))));
        CHECK(_SameVec4f(a * w, ra * _ToRr(w)));
        CHECK(_SameVec4f(w * a, _ToRr(w) * ra));
        CHECK(_SameVec3f(a.ExtractTranslation(), ra.ExtractTranslation()));
        CHECK(
            _SameMat3f(a.ExtractRotationMatrix(), ra.ExtractRotationMatrix()));
        CHECK(_SameQuatf(a.ExtractRotationQuat(), ra.ExtractRotationQuat()));
        CHECK(_SameRotation(a.ExtractRotation(), ra.ExtractRotation()));
        {
            GfMatrix4f ma = a;
            rigExec::RrMat4f mr = ra;
            ma.SetTranslateOnly(v);
            mr.SetTranslateOnly(_ToRr(v));
            CHECK(_SameMat4f(ma, mr));
            ma.SetScale(2.5f);
            mr.SetScale(2.5f);
            CHECK(_SameMat4f(ma, mr));
            ma.SetScale(v);
            mr.SetScale(_ToRr(v));
            CHECK(_SameMat4f(ma, mr));
        }
        {
            const GfQuatf q = _RandGfQuatf().GetNormalized();
            GfMatrix4f ma = a;
            rigExec::RrMat4f mr = ra;
            ma.SetRotate(q);
            mr.SetRotate(_ToRr(q));
            CHECK(_SameMat4f(ma, mr));
            ma = a;
            mr = ra;
            ma.SetRotateOnly(q);
            mr.SetRotateOnly(_ToRr(q));
            CHECK(_SameMat4f(ma, mr));
        }
        {
            const GfVec3d axis = _RandGfVec3d();
            const double angle = _RandDouble(-360.0, 360.0);
            GfMatrix4f ma = a;
            rigExec::RrMat4f mr = ra;
            ma.SetRotate(GfRotation(axis, angle));
            mr.SetRotate(rigExec::RrRotation(_ToRr(axis), angle));
            CHECK(_SameMat4f(ma, mr));
            const GfMatrix4f ga(GfRotation(axis, angle), v);
            const rigExec::RrMat4f rga(rigExec::RrRotation(_ToRr(axis), angle),
                                       _ToRr(v));
            CHECK(_SameMat4f(ga, rga));
        }
        {
            const GfMatrix3f m3 = _RandGfMat3f();
            GfMatrix4f ma = a;
            rigExec::RrMat4f mr = ra;
            ma.SetRotate(m3);
            mr.SetRotate(_ToRr(m3));
            CHECK(_SameMat4f(ma, mr));
            ma = a;
            mr = ra;
            ma.SetRotateOnly(m3);
            mr.SetRotateOnly(_ToRr(m3));
            CHECK(_SameMat4f(ma, mr));
        }
        {
            GfMatrix4f ma = a;
            rigExec::RrMat4f mr = ra;
            CHECK(ma.Orthonormalize(false) == mr.Orthonormalize(false));
            CHECK(_SameMat4f(ma, mr));
        }
    }
    const std::vector<GfMatrix4f> singulars = {
        GfMatrix4f(0.0f),
        GfMatrix4f(1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1)};
    for (const GfMatrix4f &a : singulars) {
        CHECK(_SameMat4f(a.GetInverse(), _ToRr(a).GetInverse()));
        CHECK(_SameBits(a.GetDeterminant(), _ToRr(a).GetDeterminant()));
        CHECK(_SameQuatf(a.ExtractRotationQuat(),
                         _ToRr(a).ExtractRotationQuat()));
    }
    for (int i = 0; i < 200; ++i) {
        GfMatrix4f a = _RandGfMat4f();
        a[0][3] = _RandFloat();
        a[3][3] = _RandFloat(-2.0f, 2.0f);
        const GfVec3f v = _RandGfVec3f();
        CHECK(_SameVec3f(a.Transform(v), _ToRr(a).Transform(_ToRr(v))));
    }
}

void
_TestQuatf()
{
    _context = "quatf";
    for (int i = 0; i < 2000; ++i) {
        const GfQuatf a = _RandGfQuatf();
        const GfQuatf b = _RandGfQuatf();
        const float s = _RandFloat(-3.0f, 3.0f);
        const rigExec::RrQuatf ra = _ToRr(a);
        const rigExec::RrQuatf rb = _ToRr(b);
        CHECK(_SameQuatf(a + b, ra + rb));
        CHECK(_SameQuatf(a - b, ra - rb));
        CHECK(_SameQuatf(a * b, ra * rb));
        CHECK(_SameQuatf(a * s, ra * s));
        CHECK(_SameQuatf(s * a, s * ra));
        CHECK(_SameQuatf(-a, -ra));
        CHECK(_SameBits(a.GetLength(), ra.GetLength()));
        CHECK(_SameQuatf(a.GetNormalized(), ra.GetNormalized()));
        CHECK(_SameQuatf(a.GetConjugate(), ra.GetConjugate()));
        CHECK(_SameQuatf(a.GetInverse(), ra.GetInverse()));
        CHECK((a == b) == (ra == rb));
        {
            GfQuatf ma = a;
            rigExec::RrQuatf mr = ra;
            CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
            CHECK(_SameQuatf(ma, mr));
        }
        if (s != 0.0f) {
            CHECK(_SameQuatf(a / s, ra / s));
        }
        const GfVec3f v = _RandGfVec3f();
        CHECK(_SameVec3f(a.Transform(v), ra.Transform(_ToRr(v))));
        const double alpha = _RandDouble(0.0, 1.0);
        CHECK(_SameQuatf(
            GfSlerp(alpha, a.GetNormalized(), b.GetNormalized()),
            rigExec::RrSlerp(alpha, ra.GetNormalized(), rb.GetNormalized())));
        CHECK(_SameQuatf(
            GfSlerp(a.GetNormalized(), a.GetNormalized(), alpha),
            rigExec::RrSlerp(ra.GetNormalized(), ra.GetNormalized(), alpha)));
    }
    const std::vector<GfQuatf> shorts = {GfQuatf(0.0f, GfVec3f(0)),
                                         GfQuatf(1e-12f, GfVec3f(1e-12f))};
    for (const GfQuatf &a : shorts) {
        CHECK(_SameQuatf(a.GetNormalized(), _ToRr(a).GetNormalized()));
        GfQuatf ma = a;
        rigExec::RrQuatf mr = _ToRr(a);
        CHECK(_SameBits(ma.Normalize(), mr.Normalize()));
        CHECK(_SameQuatf(ma, mr));
    }
}

constexpr double kFloatRotationBound = 1e-4;

void
_TestRotationFloat()
{
    using namespace rigExec;
    _context = "rotation float";
    double worst = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const RrVec3d axis(_RandDouble(), _RandDouble(), _RandDouble());
        const double angle = _RandDouble(-720.0, 720.0);
        const RrRotation d(axis, angle);
        const RrRotationf f{RrVec3f(axis), float(angle)};
        const RrQuatd dq = d.GetQuat();
        const RrQuatf fq = f.GetQuat();
        worst = std::max(worst, std::fabs(dq.GetReal() - fq.GetReal()));
        for (int k = 0; k < 3; ++k) {
            worst = std::max(
                worst, std::fabs(dq.GetImaginary()[k] - fq.GetImaginary()[k]));
        }
        const RrVec3d v(_RandDouble(-1.0, 1.0), _RandDouble(-1.0, 1.0),
                        _RandDouble(-1.0, 1.0));
        const RrVec3d dv = d.TransformDir(v);
        const RrVec3f fv = f.TransformDir(RrVec3f(v));
        for (int k = 0; k < 3; ++k) {
            worst = std::max(worst, std::fabs(dv[k] - fv[k]));
        }
        const RrRotationf back(fq);
        const RrQuatf backq = back.GetQuat();
        const double sign =
            (backq.GetReal() * fq.GetReal() +
             RrDot(backq.GetImaginary(), fq.GetImaginary())) < 0.0
                ? -1.0
                : 1.0;
        worst =
            std::max(worst, std::fabs(sign * backq.GetReal() - fq.GetReal()));
    }
    CHECK(worst <= kFloatRotationBound);
    for (int angle = -175; angle <= 175; angle += 5) {
        const RrVec3d axis = RrVec3d(1, -2, 3).GetNormalized();
        RrMat4d transform(1.0);
        transform.SetRotate(RrRotation(axis, double(angle)));
        transform.SetTranslateOnly(RrVec3d(2, -3, 7));
        const RrMat4f transformf(transform);
        for (double weight : {0.0, 0.125, 0.5, 0.9, 1.0}) {
            const RrMat4d pd = RrPartialTransform(transform, weight);
            const RrMat4f pf = RrPartialTransform(transformf, weight);
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    CHECK(std::fabs(pd[r][c] - pf[r][c]) <=
                          kFloatRotationBound *
                              std::max(1.0, std::fabs(pd[r][c])));
                }
            }
        }
    }
}

constexpr double kAffineInverseBoundDouble = 1e-14;
constexpr double kAffineInverseBoundFloat = 4e-6;

template <class S>
void
_TestAffine34Math(double inverseBound)
{
    using namespace rigExec;
    using M = RrMat4T<S>;
    double worst = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const M ma = _RigLikeAffine<M>(0.25, 4.0);
        const M mb = _RigLikeAffine<M>(0.25, 4.0);
        const RrAffine34T<S> a = RrAffine34FromMat4<S>(ma);
        const RrAffine34T<S> b = RrAffine34FromMat4<S>(mb);
        const RrAffine34T<S> ab = RrAffine34Multiply(a, b);
        const M mab = ma * mb;
        CHECK(RrIsAffine(mab));
        CHECK(ab == RrAffine34FromMat4<S>(mab));
        const RrVec3T<S> p(_RandFloat(), _RandFloat(), _RandFloat());
        const RrVec3T<S> pa = RrAffine34TransformPoint(a, p);
        const RrVec3T<S> pm = ma.TransformAffine(p);
        const RrVec3T<S> da = RrAffine34TransformDir(a, p);
        const RrVec3T<S> dm = ma.TransformDir(p);
        for (int k = 0; k < 3; ++k) {
            CHECK(_SameBits(pa[k], pm[k]));
            CHECK(_SameBits(da[k], dm[k]));
        }
        double affineDet = 0.0, fullDet = 0.0;
        const RrAffine34T<S> inv = RrAffine34Inverse(a, &affineDet);
        const M minv = ma.GetInverse(&fullDet);
        CHECK(std::fabs(affineDet - fullDet) <=
              inverseBound * std::max(1.0, std::fabs(fullDet)));
        double scale = 1.0;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                scale = std::max(scale, double(std::fabs(minv[r][c])));
            }
        }
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                worst = std::max(
                    worst,
                    std::fabs(double(inv[r][c]) - double(minv[r][c])) / scale);
            }
        }
        const RrAffine34T<S> round = RrAffine34Multiply(a, inv);
        const RrAffine34T<S> identity = RrAffine34Identity<S>();
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 3; ++c) {
                CHECK(std::fabs(double(round[r][c]) - double(identity[r][c])) <=
                      inverseBound * 16.0 * scale);
            }
        }
    }
    CHECK(worst <= inverseBound);
    const RrAffine34T<S> singular = RrAffine34FromMat4<S>(M(0.0));
    const RrAffine34T<S> inv = RrAffine34Inverse(singular);
    CHECK(inv == RrAffine34FromMat4<S>(M(0.0).GetInverse()));
    std::printf("affine34 %s inverse worst %.3g (bound %.3g)\n",
                sizeof(S) == 4 ? "float" : "double", worst, inverseBound);
}

void
_TestRealTypes()
{
    using namespace rigExec;
    _context = "real types";
    static_assert(std::is_same<RrRealTypes<float>::Mat4, RrMat4f>::value, "");
    static_assert(std::is_same<RrRealTypes<float>::Quat, RrQuatf>::value, "");
    static_assert(std::is_same<RrRealTypes<double>::Mat4, RrMat4d>::value, "");
    static_assert(sizeof(RrMat4f) == 16 * sizeof(float), "");
    static_assert(sizeof(RrQuatf) == 4 * sizeof(float), "");
    static_assert(sizeof(RrMat4d) == 16 * sizeof(double), "");
    static_assert(sizeof(RrVec3d) == 3 * sizeof(double), "");
    const RrMat4d d = _ToRr(_RandGfMat4d());
    const RrMat4f f(d);
    const RrMat4d back(f);
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            CHECK(_SameBits(f[r][c], float(d[r][c])));
            CHECK(_SameBits(back[r][c], double(f[r][c])));
        }
    }
    _context = "affine34 double";
    _TestAffine34Math<double>(kAffineInverseBoundDouble);
    _context = "affine34 float";
    _TestAffine34Math<float>(kAffineInverseBoundFloat);
}

} // namespace

int
main()
{
    _TestAffine34();
    _TestVec3d();
    _TestVec3f();
    _TestVec2();
    _TestVec4d();
    _TestFree();
    _TestMat3d();
    _TestMat4d();
    _TestQuatd();
    _TestRotation();
    _TestPartialTransformShortestArc();
    _TestVec4f();
    _TestFreeFloat();
    _TestFactor();
    _TestMat3f();
    _TestMat3dPolicy();
    _TestMat4f();
    _TestQuatf();
    _TestRotationFloat();
    _TestRealTypes();
    if (_failures) {
        std::printf("testRigExecRuntimeMath: %d failures\n", _failures);
        return 1;
    }
    std::printf("testRigExecRuntimeMath: all tests passed\n");
    return 0;
}
