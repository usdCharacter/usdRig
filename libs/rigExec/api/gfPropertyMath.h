#ifndef RIGEXEC_API_GF_PROPERTY_MATH_H
#define RIGEXEC_API_GF_PROPERTY_MATH_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/propertyMath.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec2f.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/token.h"

#include <cstddef>

namespace rigExec {

inline bool
RigExecParsePropertyOp(const TfToken &token, RigExecPropertyOp *op)
{
    if (!op) {
        return false;
    }
    if (token == SchemaValueText::add) {
        *op = RigExecPropertyOp::Add;
    } else if (token == SchemaValueText::multiply) {
        *op = RigExecPropertyOp::Multiply;
    } else if (token == SchemaValueText::clamp) {
        *op = RigExecPropertyOp::Clamp;
    } else if (token == "remap") {
        *op = RigExecPropertyOp::Remap;
    } else if (token == "blend") {
        *op = RigExecPropertyOp::Blend;
    } else if (token == SchemaValueText::curve) {
        *op = RigExecPropertyOp::Curve;
    } else if (token == "quantize") {
        *op = RigExecPropertyOp::Quantize;
    } else if (token == "path") {
        *op = RigExecPropertyOp::Path;
    } else {
        return false;
    }
    return true;
}

inline bool
RigExecParsePathComponent(const TfToken &token, RigExecPathComponent *component)
{
    if (!component) {
        return false;
    }
    if (token == SchemaValueText::x) {
        *component = RigExecPathComponent::X;
    } else if (token == SchemaValueText::y) {
        *component = RigExecPathComponent::Y;
    } else if (token == SchemaValueText::z) {
        *component = RigExecPathComponent::Z;
    } else if (token == "heading") {
        *component = RigExecPathComponent::Heading;
    } else if (token == "end") {
        *component = RigExecPathComponent::End;
    } else {
        return false;
    }
    return true;
}

inline bool
RigExecParsePathBasis(const TfToken &type, const TfToken &basis,
                      const TfToken &wrap, RigExecPathBasis *out, bool *pinned)
{
    if (!out || !pinned) {
        return false;
    }
    if (wrap == "pinned") {
        *pinned = true;
    } else if (wrap == "nonperiodic") {
        *pinned = false;
    } else {
        return false;
    }
    if (type == SchemaValueText::linear) {
        *out = RigExecPathBasis::Linear;
    } else if (type != "cubic") {
        return false;
    } else if (basis == "bezier") {
        *out = RigExecPathBasis::Bezier;
    } else if (basis == "bspline") {
        *out = RigExecPathBasis::Bspline;
    } else if (basis == "catmullRom") {
        *out = RigExecPathBasis::CatmullRom;
    } else {
        return false;
    }
    return true;
}

inline const RrVec2f *
RigExecAsRr(const GfVec2f *keys)
{
    static_assert(RigExecSameLayout<GfVec2f, RrVec2f>());
    return reinterpret_cast<const RrVec2f *>(keys);
}

inline float
RigExecEvaluateLinearKeys(const GfVec2f *keys, size_t keyCount, float x)
{
    return RigExecEvaluateLinearKeys(RigExecAsRr(keys), keyCount, x);
}

inline float
RigExecEvaluateHermiteKeys(const GfVec2f *keys, const GfVec2f *tangents,
                           size_t keyCount, float x)
{
    return RigExecEvaluateHermiteKeys(RigExecAsRr(keys), RigExecAsRr(tangents),
                                      keyCount, x);
}

inline bool
RigExecValidateLinearKeys(const GfVec2f *keys, size_t keyCount)
{
    return RigExecValidateLinearKeys(RigExecAsRr(keys), keyCount);
}

inline GfVec3f
RigExecApplyVec3fMath(const GfVec3f &base,
                      const RigExecPropertyMathParams<GfVec3f> &params)
{
    RigExecPropertyMathParams<RrVec3f> p;
    p.op = params.op;
    p.value = RigExecToRr(params.value);
    p.min = RigExecToRr(params.min);
    p.max = RigExecToRr(params.max);
    p.weight = params.weight;
    p.keys = params.keys;
    p.keyCount = params.keyCount;
    p.tangents = params.tangents;
    p.tangentCount = params.tangentCount;
    p.path = params.path;
    p.pathSettings = params.pathSettings;
    return RigExecToGf(RigExecApplyVec3fMath(RigExecToRr(base), p));
}

inline bool
RigExecApplyMatrixMath(const GfMatrix4d &base, RigExecPropertyOp op,
                       const GfMatrix4d &value, float weight,
                       GfMatrix4d *result)
{
    if (!result)
        return false;
    RrMat4d out;
    if (!RigExecApplyMatrixMath(RigExecToRr(base), op, RigExecToRr(value),
                                weight, &out))
        return false;
    *result = RigExecToGf(out);
    return true;
}

} // namespace rigExec

#endif
