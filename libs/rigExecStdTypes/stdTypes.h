#ifndef RIGEXEC_STD_TYPES_STD_TYPES_H
#define RIGEXEC_STD_TYPES_STD_TYPES_H

/// The standard type library: scalars, rigExec's vector, matrix and quaternion
/// values (laid out like Gf), and arrays of each. Gf and Vt conversion belongs
/// to the USD adapter.

#include "rigExec/api/registry.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecStdTypes/array.h"

#include <cstdint>
#include <type_traits>

namespace rigExecStd {

using Vec2f = rigExec::RrVec2f;
using Vec2d = rigExec::RrVec2d;
using Vec3f = rigExec::RrVec3f;
using Vec3d = rigExec::RrVec3d;
using Vec4d = rigExec::RrVec4d;
using Vec3i = rigExec::RrVec3i;
using Mat3d = rigExec::RrMat3d;
using Mat4d = rigExec::RrMat4d;
using Quatd = rigExec::RrQuatd;
using Vec4f = rigExec::RrVec4f;
using Mat3f = rigExec::RrMat3f;
using Mat4f = rigExec::RrMat4f;
using Quatf = rigExec::RrQuatf;

using Real = rigExec::RigExecReal;
using Vec2r = rigExec::RrVec2r;
using Vec3r = rigExec::RrVec3r;
using Vec4r = rigExec::RrVec4r;
using Mat3r = rigExec::RrMat3r;
using Mat4r = rigExec::RrMat4r;
using Quatr = rigExec::RrQuatr;

// Each accessor names one registered type; the C++ type it holds follows.
const rigExec::RigExecTypeHandle &BoolType();   // uint8_t, 0 or 1
const rigExec::RigExecTypeHandle &IntType();    // int32_t
const rigExec::RigExecTypeHandle &UIntType();   // uint32_t
const rigExec::RigExecTypeHandle &FloatType();  // float
const rigExec::RigExecTypeHandle &DoubleType(); // double
const rigExec::RigExecTypeHandle &Vec2fType();
const rigExec::RigExecTypeHandle &Vec2dType();
const rigExec::RigExecTypeHandle &Vec3fType();
const rigExec::RigExecTypeHandle &Vec3dType();
const rigExec::RigExecTypeHandle &Vec4dType();
const rigExec::RigExecTypeHandle &Vec3iType();
const rigExec::RigExecTypeHandle &Mat3dType();
const rigExec::RigExecTypeHandle &Mat4dType();
const rigExec::RigExecTypeHandle &QuatdType();
const rigExec::RigExecTypeHandle &Vec4fType();
const rigExec::RigExecTypeHandle &Mat3fType();
const rigExec::RigExecTypeHandle &Mat4fType();
const rigExec::RigExecTypeHandle &QuatfType();

// RigExecArray<T> of the element above.
const rigExec::RigExecTypeHandle &BoolArray();
const rigExec::RigExecTypeHandle &IntArray();
const rigExec::RigExecTypeHandle &UIntArray();
const rigExec::RigExecTypeHandle &FloatArray();
const rigExec::RigExecTypeHandle &DoubleArray();
const rigExec::RigExecTypeHandle &Vec2fArray();
const rigExec::RigExecTypeHandle &Vec2dArray();
const rigExec::RigExecTypeHandle &Vec3fArray();
const rigExec::RigExecTypeHandle &Vec3dArray();
const rigExec::RigExecTypeHandle &Vec4dArray();
const rigExec::RigExecTypeHandle &Vec3iArray();
const rigExec::RigExecTypeHandle &Mat3dArray();
const rigExec::RigExecTypeHandle &Mat4dArray();
const rigExec::RigExecTypeHandle &QuatdArray();
const rigExec::RigExecTypeHandle &Vec4fArray();
const rigExec::RigExecTypeHandle &Mat3fArray();
const rigExec::RigExecTypeHandle &Mat4fArray();
const rigExec::RigExecTypeHandle &QuatfArray();

const rigExec::RigExecTypeHandle &UInt64Type(); // uint64_t

// RigExecArrayList<T>: a list of the arrays above.
const rigExec::RigExecTypeHandle &IntArrayList();
const rigExec::RigExecTypeHandle &Vec3fArrayList();

template <const rigExec::RigExecTypeHandle &(*F)(),
          const rigExec::RigExecTypeHandle &(*D)()>
inline const rigExec::RigExecTypeHandle &
ByReal()
{
    if constexpr (std::is_same<Real, float>::value)
        return F();
    else
        return D();
}

inline const rigExec::RigExecTypeHandle &
RealType()
{
    return ByReal<FloatType, DoubleType>();
}
inline const rigExec::RigExecTypeHandle &
Vec2rType()
{
    return ByReal<Vec2fType, Vec2dType>();
}
inline const rigExec::RigExecTypeHandle &
Vec3rType()
{
    return ByReal<Vec3fType, Vec3dType>();
}
inline const rigExec::RigExecTypeHandle &
Vec4rType()
{
    return ByReal<Vec4fType, Vec4dType>();
}
inline const rigExec::RigExecTypeHandle &
Mat3rType()
{
    return ByReal<Mat3fType, Mat3dType>();
}
inline const rigExec::RigExecTypeHandle &
Mat4rType()
{
    return ByReal<Mat4fType, Mat4dType>();
}
inline const rigExec::RigExecTypeHandle &
QuatrType()
{
    return ByReal<QuatfType, QuatdType>();
}
inline const rigExec::RigExecTypeHandle &
RealArray()
{
    return ByReal<FloatArray, DoubleArray>();
}
inline const rigExec::RigExecTypeHandle &
Vec2rArray()
{
    return ByReal<Vec2fArray, Vec2dArray>();
}
inline const rigExec::RigExecTypeHandle &
Vec3rArray()
{
    return ByReal<Vec3fArray, Vec3dArray>();
}
inline const rigExec::RigExecTypeHandle &
Vec4rArray()
{
    return ByReal<Vec4fArray, Vec4dArray>();
}
inline const rigExec::RigExecTypeHandle &
Mat3rArray()
{
    return ByReal<Mat3fArray, Mat3dArray>();
}
inline const rigExec::RigExecTypeHandle &
Mat4rArray()
{
    return ByReal<Mat4fArray, Mat4dArray>();
}
inline const rigExec::RigExecTypeHandle &
QuatrArray()
{
    return ByReal<QuatfArray, QuatdArray>();
}

} // namespace rigExecStd

/// The library, for type libraries that compose standard types.
RIGEXEC_TYPE_LIBRARY_ENTRY(rigExecStdTypes);

#endif
