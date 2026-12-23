// A RigExecFrameMeasure as compile reads it: the property it writes, its
// two frame inputs and its uniform settings. Owning thread.
#ifndef RIGEXEC_MOVERS_FRAME_MEASURE_H
#define RIGEXEC_MOVERS_FRAME_MEASURE_H

#include "rigExecMath/frameMeasureKernel.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/tf/token.h"
#include "pxr/pxr.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"

namespace rigExec {

namespace frameMeasureTokens {
inline const PXR_NS::TfToken type(SchemaTypeName::RigExecFrameMeasure);
inline const PXR_NS::TfToken moves(SchemaAttrText::rigExecMoves);
inline const PXR_NS::TfToken operation(SchemaAttrText::rigExecOperation);
inline const PXR_NS::TfToken source(SchemaAttrText::inputsSource);
inline const PXR_NS::TfToken reference(SchemaAttrText::inputsReference);
inline const PXR_NS::TfToken sourcePoint(SchemaAttrText::rigExecSourcePoint);
inline const PXR_NS::TfToken
    referencePoint(SchemaAttrText::rigExecReferencePoint);
inline const PXR_NS::TfToken value(SchemaAttrText::outputsValue);
inline const PXR_NS::TfToken distance(SchemaValueText::distance);
} // namespace frameMeasureTokens

inline bool
RigExecIsFrameMeasure(const PXR_NS::TfToken &schemaType)
{
    return schemaType == frameMeasureTokens::type;
}

inline bool
RigExecParseFrameMeasureOp(const PXR_NS::TfToken &token,
                           RigExecFrameMeasureOp *op)
{
    if (token == SchemaValueText::distance) {
        *op = RigExecFrameMeasureOp::Distance;
    } else if (token == SchemaValueText::translateX) {
        *op = RigExecFrameMeasureOp::TranslateX;
    } else if (token == SchemaValueText::translateY) {
        *op = RigExecFrameMeasureOp::TranslateY;
    } else if (token == SchemaValueText::translateZ) {
        *op = RigExecFrameMeasureOp::TranslateZ;
    } else {
        return false;
    }
    return true;
}

/// What \p prim writes: the targets of rigExec:moves, or, for a frame
/// measure that authors none, its own outputs:value. False when \p prim
/// writes nothing.
inline bool
RigExecMoverTargets(const PXR_NS::UsdPrim &prim, PXR_NS::SdfPathVector *targets,
                    PXR_NS::UsdRelationship *moves = nullptr)
{
    targets->clear();
    const PXR_NS::UsdRelationship rel =
        prim.GetRelationship(frameMeasureTokens::moves);
    if (moves) {
        *moves = rel;
    }
    if (rel) {
        rel.GetTargets(targets);
        return true;
    }
    if (!RigExecIsFrameMeasure(prim.GetTypeName())) {
        return false;
    }
    const PXR_NS::UsdAttribute value =
        prim.GetAttribute(frameMeasureTokens::value);
    if (!value) {
        return false;
    }
    targets->push_back(value.GetPath());
    return true;
}

/// A frame measure's settings at Default. False where rigExec:operation
/// names no measure; the points are read either way.
inline bool
RigExecReadFrameMeasureSettings(const PXR_NS::UsdPrim &prim,
                                RigExecFrameMeasureSettings *settings)
{
    const auto point = [&](const PXR_NS::TfToken &name, double *out) {
        PXR_NS::GfVec3d value(0.0);
        if (const PXR_NS::UsdAttribute a = prim.GetAttribute(name)) {
            a.Get(&value, PXR_NS::UsdTimeCode::Default());
        }
        out[0] = value[0];
        out[1] = value[1];
        out[2] = value[2];
    };
    point(frameMeasureTokens::sourcePoint, settings->sourcePoint);
    point(frameMeasureTokens::referencePoint, settings->referencePoint);
    // The schema's fallback, for a prim the schema registry does not know.
    PXR_NS::TfToken operation = frameMeasureTokens::distance;
    if (const PXR_NS::UsdAttribute a =
            prim.GetAttribute(frameMeasureTokens::operation)) {
        a.Get(&operation, PXR_NS::UsdTimeCode::Default());
    }
    return RigExecParseFrameMeasureOp(operation, &settings->op);
}

} // namespace rigExec

#endif // RIGEXEC_MOVERS_FRAME_MEASURE_H
