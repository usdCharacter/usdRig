#include "rigExecOps/measure/frameMeasureOps.h"

#include "rigExec/api/opFields.h"
#include "rigExecOps/authoring.h"
#include "rigExecOps/opIo.h"
#include "rigExecSchema/schemaNames.h"

#include <cmath>
#include <cstdint>
#include <iterator>
#include <string>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(FrameMeasure)

RIGEXEC_DEFINE_PORT_HANDLE(FrameMeasureSource)
RIGEXEC_DEFINE_PORT_HANDLE(FrameMeasureReference)
RIGEXEC_DEFINE_PORT_HANDLE(FrameMeasureOut)

namespace {

using rigExec::RigExecBatchActive;
using rigExec::RigExecBatchInstance;
using rigExec::RigExecOpBatch;
using rigExec::RigExecOpIo;
using rigExec::RigExecPayloadColumnOf;
using rigExec::RigExecPortHandle;
using rigExecStd::Mat4d;
using rigExecStd::Vec3r;
using namespace opIo;

namespace names = rigExec::SchemaAttrText;
namespace values = rigExec::SchemaValueText;

const char *
OpName(RigExecFrameMeasureOp op)
{
    switch (op) {
    case RigExecFrameMeasureOp::Distance:
        return values::distance;
    case RigExecFrameMeasureOp::TranslateX:
        return values::translateX;
    case RigExecFrameMeasureOp::TranslateY:
        return values::translateY;
    case RigExecFrameMeasureOp::TranslateZ:
        return values::translateZ;
    case RigExecFrameMeasureOp::Scale:
        return values::scale;
    case RigExecFrameMeasureOp::Angle:
        return values::angle;
    case RigExecFrameMeasureOp::Twist:
        return values::twist;
    case RigExecFrameMeasureOp::Euler:
        return values::euler;
    case RigExecFrameMeasureOp::Element:
        return values::element;
    }
    return "unknown";
}

/// The measure payload's declared fields, in saved order.
enum MeasureField : uint32_t {
    kOp,
    kAxis,
    kOrder,
    kElementRow,
    kElementColumn,
    kSourcePointX,
    kSourcePointY,
    kSourcePointZ,
    kReferencePointX,
    kReferencePointY,
    kReferencePointZ,
};

bool
RunMeasure(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    const uint32_t *ops = RigExecPayloadColumnOf<uint32_t>(batch, kOp);
    const uint32_t *axes = RigExecPayloadColumnOf<uint32_t>(batch, kAxis);
    const uint32_t *orders = RigExecPayloadColumnOf<uint32_t>(batch, kOrder);
    const uint32_t *rows = RigExecPayloadColumnOf<uint32_t>(batch, kElementRow);
    const uint32_t *columns =
        RigExecPayloadColumnOf<uint32_t>(batch, kElementColumn);
    const double *sourceXs =
        RigExecPayloadColumnOf<double>(batch, kSourcePointX);
    const double *sourceYs =
        RigExecPayloadColumnOf<double>(batch, kSourcePointY);
    const double *sourceZs =
        RigExecPayloadColumnOf<double>(batch, kSourcePointZ);
    const double *referenceXs =
        RigExecPayloadColumnOf<double>(batch, kReferencePointX);
    const double *referenceYs =
        RigExecPayloadColumnOf<double>(batch, kReferencePointY);
    const double *referenceZs =
        RigExecPayloadColumnOf<double>(batch, kReferencePointZ);
    const Mat4d identity(1.0);
    for (size_t k = 0; k < batch.count; ++k) {
        if (!RigExecBatchActive(batch, k))
            continue;
        const RigExecOpIo io = RigExecBatchInstance(batch, k);
        // source is required; reference is optional and an unfed one
        // reads as identity, which the kernel measures against as itself.
        const Mat4d &source = *In<Mat4d>(io, FrameMeasureSource());
        const Mat4d *reference = In<Mat4d>(io, FrameMeasureReference());
        rigExec::RigExecFrameMeasureKernelParams<Mat4d, Vec3r> params;
        params.op = RigExecFrameMeasureOp(ops[k]);
        params.axis = axes[k];
        params.order = orders[k];
        params.elementRow = rows[k];
        params.elementColumn = columns[k];
        params.sourcePoint = Vec3r(sourceXs[k], sourceYs[k], sourceZs[k]);
        params.referencePoint =
            Vec3r(referenceXs[k], referenceYs[k], referenceZs[k]);
        bool ok = false;
        const double value = rigExec::RigExecApplyFrameMeasureKernel(
            source, reference ? *reference : identity, reference != nullptr,
            params, &ok);
        if (!ok || !std::isfinite(value))
            return Fail(error, "FrameMeasure",
                        std::string(OpName(params.op)) +
                            " produced no finite value");
        Out<double>(io, FrameMeasureOut()) = value;
    }
    return true;
}

/// What a node's settings show before it runs: a known operation, the
/// axis, order and element ranges, and a fed source. An unfed reference
/// is legal -- it reads as identity.
bool
ValidateMeasure(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (RigExecPayloadColumnOf<uint32_t>(check.batch, kOp)[check.k] >
        uint32_t(RigExecFrameMeasureOp::Element))
        return Fail(error, "FrameMeasure", "unknown operation");
    if (RigExecPayloadColumnOf<uint32_t>(check.batch, kAxis)[check.k] > 2)
        return Fail(error, "FrameMeasure", "measure axis is not x, y or z");
    if (RigExecPayloadColumnOf<uint32_t>(check.batch, kOrder)[check.k] > 5)
        return Fail(error, "FrameMeasure",
                    "rotate order is not one of the six");
    if (RigExecPayloadColumnOf<uint32_t>(check.batch, kElementRow)[check.k] > 3)
        return Fail(error, "FrameMeasure", "element row is not 0..3");
    if (RigExecPayloadColumnOf<uint32_t>(check.batch, kElementColumn)[check.k] >
        3)
        return Fail(error, "FrameMeasure", "element column is not 0..3");
    if (!Fed(check, FrameMeasureSource()))
        return Fail(error, "FrameMeasure", "source is required");
    return true;
}

void
MeasureValues(const void *payload, rigExec::RigExecFieldValues &out)
{
    const MeasurePayload &p = *static_cast<const MeasurePayload *>(payload);
    out.Set(kOp, uint32_t(p.op));
    out.Set(kAxis, uint32_t(p.axis));
    out.Set(kOrder, uint32_t(p.order));
    out.Set(kElementRow, uint32_t(p.elementRow));
    out.Set(kElementColumn, uint32_t(p.elementColumn));
    out.Set(kSourcePointX, p.sourcePoint[0]);
    out.Set(kSourcePointY, p.sourcePoint[1]);
    out.Set(kSourcePointZ, p.sourcePoint[2]);
    out.Set(kReferencePointX, p.referencePoint[0]);
    out.Set(kReferencePointY, p.referencePoint[1]);
    out.Set(kReferencePointZ, p.referencePoint[2]);
}

rigExec::RigExecFieldDesc
Field(const char *name, const rigExec::RigExecTypeHandle &type,
      uint64_t limit = UINT64_MAX,
      const rigExec::RigExecPropertyInfo *authoring = nullptr)
{
    rigExec::RigExecFieldDesc f;
    f.name = name;
    f.type = &type;
    f.limit = limit;
    f.authoring = authoring;
    return f;
}

const char *const kTyped = "Typed";

const char *const kMeasureOperations[] = {
    values::distance,   values::translateX, values::translateY,
    values::translateZ, values::scale,      values::angle,
    values::twist,      values::euler,      values::element};
const char *const kMeasureAxes[] = {values::x, values::y, values::z};
const char *const kRotateOrders[] = {values::xyz, values::xzy, values::yxz,
                                     values::yzx, values::zxy, values::zyx};

const uint32_t kDistanceOp = uint32_t(RigExecFrameMeasureOp::Distance);
const uint32_t kAxisX = 0;
const uint32_t kOrderXyz = 0;
const uint32_t kZero = 0;
const double kZeroD = 0.0;

rigExec::RigExecPropertyInfo
Property(const char *schemaName, const void *fallback, const char *doc,
         bool uniform = false)
{
    rigExec::RigExecPropertyInfo info;
    info.schemaName = schemaName;
    info.fallback = fallback;
    info.doc = doc;
    info.uniform = uniform;
    return info;
}

template <size_t N>
rigExec::RigExecPropertyInfo
TokenProperty(const char *schemaName, const void *fallback,
              const char *const (&tokens)[N], const char *doc)
{
    rigExec::RigExecPropertyInfo info =
        Property(schemaName, fallback, doc, true);
    info.tokens = tokens;
    info.tokenCount = N;
    return info;
}

const rigExec::RigExecPropertyInfo kMeasureOperation = TokenProperty(
    names::rigExecOperation, &kDistanceOp, kMeasureOperations, nullptr);

const rigExec::RigExecPropertyInfo kMeasureAxis = TokenProperty(
    names::rigExecMeasureAxis, &kAxisX, kMeasureAxes,
    R"(The x, y or z axis scale measures a row of, twist turns about, and
euler reads the component of.)");

const rigExec::RigExecPropertyInfo kRotateOrder = TokenProperty(
    names::rigExecRotateOrder, &kOrderXyz, kRotateOrders,
    R"(The Euler order euler reads the rotation in, XYZ through ZYX.)");

const rigExec::RigExecPropertyInfo kElementRowProperty =
    Property(names::rigExecElementRow, &kZero,
             R"(The element operation's row, 0..3.)", true);

const rigExec::RigExecPropertyInfo kElementColumnProperty =
    Property(names::rigExecElementColumn, &kZero,
             R"(The element operation's column, 0..3.)", true);

const rigExec::RigExecPropertyInfo kSourcePoint = [] {
    rigExec::RigExecPropertyInfo info =
        Property(names::rigExecSourcePoint, &kZeroD,
                 R"(The source frame's measure point, in the source frame's
space, for distance. The origin by default.)",
                 true);
    info.authoredType = "double3";
    return info;
}();

const rigExec::RigExecPropertyInfo kReferencePoint = [] {
    rigExec::RigExecPropertyInfo info =
        Property(names::rigExecReferencePoint, &kZeroD,
                 R"(The reference frame's measure point, in the reference
frame's space, for distance. The origin by default.)",
                 true);
    info.authoredType = "double3";
    return info;
}();

const rigExec::RigExecPropertyInfo kSource = [] {
    rigExec::RigExecPropertyInfo info =
        Property(names::rigExecSource, nullptr,
                 R"(The frame measured: exactly one target resolving to a
provider slot, read at the phase its rel declares.)");
    info.binding = rigExec::RigExecPropertyBinding::Connection;
    return info;
}();

const rigExec::RigExecPropertyInfo kReference = [] {
    rigExec::RigExecPropertyInfo info =
        Property(names::rigExecReference, nullptr,
                 R"(The frame measured against, at most one target resolving
to a provider slot. Unauthored, the measure reads against identity.)");
    info.binding = rigExec::RigExecPropertyBinding::Connection;
    return info;
}();

const rigExec::RigExecPropertyInfo kValue =
    Property(names::outputsValue, nullptr,
             R"(The measured number, published each evaluation.)");

const rigExec::RigExecSchemaPlugInfo kMeasurePlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/frame_measure.png"}};
const rigExec::RigExecSchemaInfo kMeasureSchema{
    rigExec::SchemaTypeName::RigExecFrameMeasure,
    R"(Reads one number from an evaluated provider frame: distance,
translateX, translateY, translateZ, scale, angle, twist, euler or
element of the relative frame R = source * reference.GetInverse() (the
source alone when rigExec:reference is unauthored), all in double.

This is not a mover: it publishes outputs:value and nothing may author
connections on it.)",
    kTyped,
    rigExec::RigExecSchemaMode::Generated,
    "FrameMeasure",
    kMeasurePlugInfo,
    1};

/// The measure op's fields, in saved order (MeasureField).
struct MeasureFieldList {
    rigExec::RigExecFieldDesc fields[MeasureField::kReferencePointZ + 1];
};

MeasureFieldList
MeasureFields()
{
    MeasureFieldList list;
    rigExec::RigExecFieldDesc *out = list.fields;
    out[kOp] =
        Field("op", rigExecStd::UIntType(),
              uint64_t(RigExecFrameMeasureOp::Element), &kMeasureOperation);
    out[kAxis] = Field("axis", rigExecStd::UIntType(), 2, &kMeasureAxis);
    out[kOrder] = Field("order", rigExecStd::UIntType(), 5, &kRotateOrder);
    out[kElementRow] =
        Field("elementRow", rigExecStd::UIntType(), 3, &kElementRowProperty);
    out[kElementColumn] = Field("elementColumn", rigExecStd::UIntType(), 3,
                                &kElementColumnProperty);
    out[kSourcePointX] = Field("sourcePointX", rigExecStd::DoubleType(),
                               UINT64_MAX, &kSourcePoint);
    out[kSourcePointY] = Field("sourcePointY", rigExecStd::DoubleType(),
                               UINT64_MAX, &kSourcePoint);
    out[kSourcePointZ] = Field("sourcePointZ", rigExecStd::DoubleType(),
                               UINT64_MAX, &kSourcePoint);
    out[kReferencePointX] = Field("referencePointX", rigExecStd::DoubleType(),
                                  UINT64_MAX, &kReferencePoint);
    out[kReferencePointY] = Field("referencePointY", rigExecStd::DoubleType(),
                                  UINT64_MAX, &kReferencePoint);
    out[kReferencePointZ] = Field("referencePointZ", rigExecStd::DoubleType(),
                                  UINT64_MAX, &kReferencePoint);
    return list;
}

const MeasureFieldList kMeasureFields = MeasureFields();

rigExec::RigExecOpDesc
MeasureDesc(const rigExec::RigExecPortDesc *ports, size_t portCount,
            const rigExec::RigExecFieldDesc *fields)
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "FrameMeasure";
    d.ports = ports;
    d.portCount = portCount;
    d.runBatch = &RunMeasure;
    d.payloadFields = fields;
    d.payloadFieldCount = std::size(kMeasureFields.fields);
    d.schema = &kMeasureSchema;
    d.payloadVersion = 1;
    d.payloadValues = &MeasureValues;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.validate = &ValidateMeasure;
    return d;
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

rigExec::RigExecPortDesc
Authored(const RigExecPortHandle &port, const rigExec::RigExecTypeHandle &type,
         uint32_t flags, const char *name,
         const rigExec::RigExecPropertyInfo &authoring)
{
    rigExec::RigExecPortDesc d;
    d.port = &port;
    d.type = &type;
    d.flags = flags;
    d.name = name;
    d.authoring = &authoring;
    return d;
}

const rigExec::RigExecPortDesc kMeasurePorts[] = {
    Authored(FrameMeasureSource(), rigExecStd::Mat4dType(), kRigExecPortInput,
             "source", kSource),
    Authored(FrameMeasureReference(), rigExecStd::Mat4dType(), kOptional,
             "reference", kReference),
    // The output port's name is value, so the schema generator prints
    // double outputs:value for it.
    Authored(FrameMeasureOut(), rigExecStd::DoubleType(), kRigExecPortOutput,
             "value", kValue),
};

const rigExec::RigExecOpDesc kMeasureDesc =
    MeasureDesc(kMeasurePorts, std::size(kMeasurePorts), kMeasureFields.fields);

} // namespace

void
RegisterMeasureOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(FrameMeasure(), kMeasureDesc);
}

} // namespace rigExecOps
