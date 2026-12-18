// A RigExecFrameMeasure prim as the compiled measure: the payload read at
// Default, the one source and at-most-one reference provider slots, and the
// base/final phase each rel reads at. A driven output, a non-provider slot
// or a phase a Matrix lookup cannot express refuses the compile, naming the
// prim.
#include "rigExecSchema/schemaNames.h"
#include "measureSceneTranslation.h"
#include "sceneCompileInputs.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/vt/types.h"
#include "pxr/base/tf/staticTokens.h"
namespace rigExec {
TF_DEFINE_PRIVATE_TOKENS(_tokens,
    ((rigExecOperation,SchemaAttrText::rigExecOperation))
    ((rigExecSource,SchemaAttrText::rigExecSource))
    ((rigExecReference,SchemaAttrText::rigExecReference))
    ((rigExecMeasureAxis,SchemaAttrText::rigExecMeasureAxis))
    ((rigExecRotateOrder,SchemaAttrText::rigExecRotateOrder))
    ((rigExecElementRow,SchemaAttrText::rigExecElementRow))
    ((rigExecElementColumn,SchemaAttrText::rigExecElementColumn))
    ((rigExecSourcePoint,SchemaAttrText::rigExecSourcePoint))
    ((rigExecReferencePoint,SchemaAttrText::rigExecReferencePoint))
    ((outputsValue,SchemaAttrText::outputsValue))
);
namespace {
bool
Fail(std::string *error, const std::string &message)
{
    if (error)
        *error = message;
    return false;
}
template <class T>
bool
Raw(const RigExecSceneCompileInputs &source, const SdfPath &path,
    const T &fallback, T *value, std::string *error)
{
    *value = fallback;
    if (!source.Attribute(path))
        return true;
    RigExecSceneBoundInput binding;
    VtValue boxed;
    if (!source.Bind(path, RigExecSceneReadRoute::Raw, &binding, error) ||
        !source.Read(binding, UsdTimeCode::Default(), &boxed, nullptr, error))
        return false;
    if (boxed.IsHolding<T>())
        *value = boxed.UncheckedGet<T>();
    return true;
}
/// The operation token as its enum; the schema's fallback, distance, when
/// nothing is authored. False for a token no operation names.
bool
ParseOperation(const TfToken &token, rigExecOps::RigExecFrameMeasureOp *op)
{
    *op = rigExecOps::RigExecFrameMeasureOp::Distance;
    if (token.IsEmpty())
        return true;
    if (token == SchemaValueText::translateX)
        *op = rigExecOps::RigExecFrameMeasureOp::TranslateX;
    else if (token == SchemaValueText::translateY)
        *op = rigExecOps::RigExecFrameMeasureOp::TranslateY;
    else if (token == SchemaValueText::translateZ)
        *op = rigExecOps::RigExecFrameMeasureOp::TranslateZ;
    else if (token == SchemaValueText::scale)
        *op = rigExecOps::RigExecFrameMeasureOp::Scale;
    else if (token == SchemaValueText::angle)
        *op = rigExecOps::RigExecFrameMeasureOp::Angle;
    else if (token == SchemaValueText::twist)
        *op = rigExecOps::RigExecFrameMeasureOp::Twist;
    else if (token == SchemaValueText::euler)
        *op = rigExecOps::RigExecFrameMeasureOp::Euler;
    else if (token == SchemaValueText::element)
        *op = rigExecOps::RigExecFrameMeasureOp::Element;
    else if (token != SchemaValueText::distance)
        return false;
    return true;
}
/// The axis/order token as its index; the schema's fallbacks, x and XYZ,
/// when nothing is authored.
uint8_t
AxisToken(const TfToken &token)
{
    return token == SchemaValueText::y   ? 1
           : token == SchemaValueText::z ? 2
                                         : 0;
}
uint8_t
OrderToken(const TfToken &token)
{
    return token == SchemaValueText::xzy   ? 1
           : token == SchemaValueText::yxz ? 2
           : token == SchemaValueText::yzx ? 3
           : token == SchemaValueText::zxy ? 4
           : token == SchemaValueText::zyx ? 5
                                           : 0;
}
} // namespace
bool
RigExecTranslateSceneMeasure(const RigExecSceneDescriptors &scene,
                             const SdfPath &path,
                             RigExecSceneMeasureDescriptor *output,
                             std::string *error)
{
    if (!output)
        return Fail(error, "null frame measure descriptor");
    const RigExecSceneCompileInputs source(scene);
    const auto *node = source.Node(path);
    if (!node || !node->fact.active ||
        node->fact.type != SchemaTypeName::RigExecFrameMeasure)
        return Fail(error, "missing active frame measure: " + path.GetString());
    RigExecSceneMeasureDescriptor result;
    result.path = path;
    result.output = path.AppendProperty(_tokens->outputsValue);
    const auto property = [&](const TfToken &name) {
        return path.AppendProperty(name);
    };
    // The output is the measure's own publication; a connection authored
    // on it drives the channel from elsewhere and is refused.
    if (const auto *attribute = source.Attribute(result.output))
        if (attribute->fact.hasAuthoredConnections)
            return Fail(error,
                        "frame measure output carries authored connections: " +
                            result.output.GetString());
    TfToken operation;
    if (!Raw(source, property(_tokens->rigExecOperation), TfToken(), &operation,
             error))
        return false;
    if (!ParseOperation(operation, &result.payload.op))
        return Fail(error, "unknown frame measure operation " +
                               operation.GetString() + ": " + path.GetString());
    TfToken axis, order;
    // The schema's element row and column are uint; read them as such so the
    // authored cell reaches the payload instead of falling back to 0.
    unsigned int elementRow = 0, elementColumn = 0;
    GfVec3d sourcePoint, referencePoint;
    if (!Raw(source, property(_tokens->rigExecMeasureAxis), TfToken(), &axis,
             error) ||
        !Raw(source, property(_tokens->rigExecRotateOrder), TfToken(), &order,
             error) ||
        !Raw(source, property(_tokens->rigExecElementRow), 0u, &elementRow,
             error) ||
        !Raw(source, property(_tokens->rigExecElementColumn), 0u,
             &elementColumn, error) ||
        !Raw(source, property(_tokens->rigExecSourcePoint), GfVec3d(0),
             &sourcePoint, error) ||
        !Raw(source, property(_tokens->rigExecReferencePoint), GfVec3d(0),
             &referencePoint, error))
        return false;
    result.payload.axis = AxisToken(axis);
    result.payload.order = OrderToken(order);
    result.payload.elementRow = uint8_t(elementRow);
    result.payload.elementColumn = uint8_t(elementColumn);
    for (int k = 0; k < 3; ++k) {
        result.payload.sourcePoint[k] = sourcePoint[k];
        result.payload.referencePoint[k] = referencePoint[k];
    }
    if (elementRow > 3)
        return Fail(error, "frame measure element row is not 0..3: " +
                               path.GetString());
    if (elementColumn > 3)
        return Fail(error, "frame measure element column is not 0..3: " +
                               path.GetString());
    // One frame rel: its targets, the phase it reads at, and the slot each
    // target must resolve to. A Matrix lookup expresses base/final only.
    const auto frame = [&](const TfToken &name, const char *what, SdfPath *slot,
                           TfToken *phase) {
        const auto relPath = property(name);
        const auto targets = source.Targets(relPath);
        if (targets.empty())
            return true;
        if (targets.size() > 1)
            return Fail(error,
                        std::string(what) +
                            " has more than one target: " + path.GetString());
        const auto *rel = source.Relationship(relPath);
        if (rel->readPhase != RigExecSceneBasePhase &&
            rel->readPhase != RigExecSceneFinalPhase)
            return Fail(error, std::string(what) +
                                   " read phase must be base or final: " +
                                   path.GetString());
        const SdfPath &target = targets.front();
        const auto *targetNode = source.Node(target.GetPrimPath());
        if (!targetNode || !targetNode->fact.active ||
            (targetNode->fact.type != SchemaTypeName::RigExecJoint &&
             targetNode->fact.type != SchemaTypeName::RigExecControl))
            return Fail(error, std::string(what) +
                                   " target is not a provider slot: " +
                                   path.GetString());
        *slot = target;
        *phase = rel->readPhase;
        return true;
    };
    if (!frame(_tokens->rigExecSource, "frame measure source", &result.source,
               &result.sourcePhase) ||
        !frame(_tokens->rigExecReference, "frame measure reference",
               &result.reference, &result.referencePhase))
        return false;
    if (result.source.IsEmpty())
        return Fail(error,
                    "frame measure requires exactly one source target: " +
                        path.GetString());
    result.hasReference = !result.reference.IsEmpty();
    *output = std::move(result);
    return true;
}
} // namespace rigExec
