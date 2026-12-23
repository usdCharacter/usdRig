// RigExec math movers: the three property-domain movers.
// A math mover revises one exact scalar property -- a float (or a
// control avar's double), a float3-family vector, or a matrix4d -- the
// way another mover revises a points array. The three share everything
// but the value type they are statically typed for, so they share one
// TU: one operation validator and three registry rows. They have no
// exec-side computation, no revision binding, and no parity-oracle
// branch; compile validation is the generic property-target rules plus
// the shared operation check below. RigExecFrameMeasure revises a double
// the same way, from two frames instead of the entering value.
#include "rigExecSchema/schemaNames.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/internal/movers/frameMeasure.h"
#include "rigExec/internal/movers/pathOperation.h"

#include "rigExec/api/gfPropertyMath.h"

#include "pxr/base/tf/staticTokens.h"
#include "pxr/usd/usd/attribute.h"

PXR_NAMESPACE_USING_DIRECTIVE

// Interned once: callbacks, binders and validators run on parallel
// lanes, and building a token from text takes the registry lock.
TF_DEFINE_PRIVATE_TOKENS(_mathTokens,
    ((operation, rigExec::SchemaAttrText::rigExecOperation))
    ((inputsKeys, rigExec::SchemaAttrText::inputsKeys))
    ((inputsTangents, rigExec::SchemaAttrText::inputsTangents)));

namespace {

bool
_ValidateMathMoverOp(const rigExec::RigExecMoverValidateContext &ctx,
                     std::string *error)
{
    const UsdPrim &prim = ctx.prim;
    const rigExec::RigExecMoverDomain domain = ctx.handler->domain;
    const auto who = [&] {
        return std::string(ctx.handler->schemaType) + " " +
               prim.GetPath().GetString();
    };
    // allowedTokens is advisory in USD, and an unparsed
    // operation would otherwise fall through to a silent
    // pass-through every frame.
    TfToken operation;
    if (const UsdAttribute a = prim.GetAttribute(_mathTokens->operation)) {
        a.Get(&operation);
    }
    rigExec::RigExecPropertyOp op;
    if (!rigExec::RigExecParsePropertyOp(operation, &op)) {
        *error = who() + ": unknown rigExec:operation '" +
                 operation.GetString() + "'";
        return false;
    }
    if (op == rigExec::RigExecPropertyOp::Curve) {
        VtArray<GfVec2f> keys;
        const UsdAttribute keysAttr =
            prim.GetAttribute(_mathTokens->inputsKeys);
        if (domain != rigExec::RigExecMoverDomain::PropertyFloat) {
            *error = who() + ": rigExec:operation 'curve' is defined only "
                             "for RigExecFloatMathMover";
            return false;
        }
        VtArray<GfVec2f> tangents;
        if (const UsdAttribute t =
                prim.GetAttribute(_mathTokens->inputsTangents)) {
            t.Get(&tangents);
        }
        if (!keysAttr || !keysAttr.Get(&keys) || keys.empty() ||
            !rigExec::RigExecValidateLinearKeys(keys.cdata(), keys.size()) ||
            (!tangents.empty() && tangents.size() != keys.size())) {
            *error = who() + ": rigExec:operation 'curve' needs "
                             "inputs:keys with finite keys strictly "
                             "increasing in input, and inputs:tangents "
                             "empty or one per key";
            return false;
        }
    }
    if (op == rigExec::RigExecPropertyOp::Quantize ||
        op == rigExec::RigExecPropertyOp::Path) {
        if (domain != rigExec::RigExecMoverDomain::PropertyFloat) {
            *error = who() + ": rigExec:operation '" + operation.GetString() +
                     "' is defined only for RigExecFloatMathMover";
            return false;
        }
        rigExec::RigExecPathBinding binding;
        if (op == rigExec::RigExecPropertyOp::Path &&
            !rigExec::RigExecBindPathOperation(prim, &binding, error)) {
            return false;
        }
    }
    if (domain == rigExec::RigExecMoverDomain::PropertyMatrix &&
        op != rigExec::RigExecPropertyOp::Multiply &&
        op != rigExec::RigExecPropertyOp::Blend) {
        *error = who() + ": rigExec:operation '" + operation.GetString() +
                 "' has no matrix meaning (multiply or blend)";
        return false;
    }
    return true;
}

rigExec::RigExecMoverHandler
_MakeFloatHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecFloatMathMover,
        &rigExec::RigExecNoMoverOp, rigExec::RigExecMoverDomain::PropertyFloat);
    handler.singleTarget = true;
    handler.validate = &_ValidateMathMoverOp;
    return handler;
}

rigExec::RigExecMoverHandler
_MakeVec3fHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecVec3fMathMover,
        &rigExec::RigExecNoMoverOp, rigExec::RigExecMoverDomain::PropertyVec3f);
    handler.singleTarget = true;
    handler.validate = &_ValidateMathMoverOp;
    return handler;
}

rigExec::RigExecMoverHandler
_MakeMatrixHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecMatrixMathMover,
        &rigExec::RigExecNoMoverOp,
        rigExec::RigExecMoverDomain::PropertyMatrix);
    handler.singleTarget = true;
    handler.validate = &_ValidateMathMoverOp;
    return handler;
}

bool
_ValidateFrameMeasure(const rigExec::RigExecMoverValidateContext &ctx,
                      std::string *error)
{
    const UsdPrim &prim = ctx.prim;
    const std::string who =
        std::string(ctx.handler->schemaType) + " " + prim.GetPath().GetString();
    rigExec::RigExecFrameMeasureSettings settings;
    if (!rigExec::RigExecReadFrameMeasureSettings(prim, &settings)) {
        TfToken operation;
        if (const UsdAttribute a = prim.GetAttribute(_mathTokens->operation)) {
            a.Get(&operation);
        }
        *error =
            who + ": unknown rigExec:operation '" + operation.GetString() + "'";
        return false;
    }
    // The measure is a double; a float target would need a second op.
    const UsdAttribute target =
        ctx.targets.size() == 1 ? ctx.stage->GetAttributeAtPath(ctx.targets[0])
                                : UsdAttribute();
    if (!target || target.GetTypeName() != SdfValueTypeNames->Double) {
        *error = who + ": writes a double; its target is not one";
        return false;
    }
    for (const TfToken &name : {rigExec::frameMeasureTokens::source,
                                rigExec::frameMeasureTokens::reference}) {
        const UsdAttribute input = prim.GetAttribute(name);
        if (input && input.GetTypeName() != SdfValueTypeNames->Matrix4d) {
            *error = who + ": " + name.GetString() + " is not a matrix4d";
            return false;
        }
    }
    return true;
}

rigExec::RigExecMoverHandler
_MakeFrameMeasureHandler()
{
    rigExec::RigExecMoverHandler handler(
        rigExec::SchemaTypeName::RigExecFrameMeasure,
        &rigExec::RigExecNoMoverOp, rigExec::RigExecMoverDomain::PropertyFloat);
    handler.singleTarget = true;
    handler.validate = &_ValidateFrameMeasure;
    return handler;
}

} // namespace

RIGEXEC_REGISTER_MOVER(_MakeFrameMeasureHandler());
RIGEXEC_REGISTER_MOVER(_MakeFloatHandler());
RIGEXEC_REGISTER_MOVER(_MakeVec3fHandler());
RIGEXEC_REGISTER_MOVER(_MakeMatrixHandler());
