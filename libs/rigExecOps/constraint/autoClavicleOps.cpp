#include "rigExecMath/real.h"
#include "rigExecOps/constraint/autoClavicleOps.h"

#include "rigExecOps/fieldIo.h"
#include "rigExecOps/opIo.h"
#include "rigExecOps/authoring.h"
#include "rigExecSchema/schemaNames.h"

#include <cmath>
#include <iterator>
#include <string>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(AutoClavicle)

RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleTarget)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClaviclePivot)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleAnchor)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleAnchorDefault)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleFkPosed)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleFkDefault)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleIkTarget)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClaviclePole)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleIkBlend)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleAmount)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleLimbRests)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleStretch)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClaviclePin)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleUpperScale)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleLowerScale)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleSoftDistance)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleScaleCalibration)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleTwist)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleUpperOffset)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleLowerOffset)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleDelta)
RIGEXEC_DEFINE_PORT_HANDLE(AutoClavicleOut)

namespace {

using rigExec::RigExecOpBatch;
using rigExec::RigExecOpIo;
using rigExecStd::Mat4r;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3r;
using namespace opIo;
using namespace fieldIo;

/// The auto clavicle payload's declared fields, in saved order.
enum ClavicleField : uint32_t {
    kBasis,
    kIkValue,
    kGain,
    kKernel,
    kNormalize,
    kSwingCount,
    kSwings,
    kWidthCount,
    kWidths,
    kGainCount,
    kGains,
    kWeightCount,
    kWeights,
    kHasLimb,
};

/// Instance \p k's constants, read in place.
rigExec::RigExecAutoClavicleConstantsView
ConstantsAt(const RigExecOpBatch &batch, size_t k)
{
    rigExec::RigExecAutoClavicleConstantsView c;
    c.basis =
        rigExec::RigExecPayloadField<rigExec::RigExecReal>(batch, kBasis, k)
            .data;
    c.ikValue = ValueAt<rigExec::RigExecReal>(batch, kIkValue, k);
    c.gain = ValueAt<rigExec::RigExecReal>(batch, kGain, k);
    c.kernel = ValueAt<int32_t>(batch, kKernel, k);
    c.normalize = FlagAt(batch, kNormalize, k);
    const auto swings = ListAt<rigExec::RigExecReal>(batch, kSwings, k);
    const auto widths = ListAt<rigExec::RigExecReal>(batch, kWidths, k);
    const auto gains = ListAt<rigExec::RigExecReal>(batch, kGains, k);
    const auto weights = ListAt<rigExec::RigExecReal>(batch, kWeights, k);
    c.swings = swings.data;
    c.swingCount = swings.Size();
    c.widths = widths.data;
    c.widthCount = widths.Size();
    c.gains = gains.data;
    c.gainCount = gains.Size();
    c.weights = weights.data;
    c.weightCount = weights.Size();
    return c;
}

const rigExec::RigExecReal *
Rows(const Mat4r *m)
{
    return m ? &m->_mtx[0][0] : nullptr;
}

/// The distance between two frames' origins, as GfVec3d::GetLength
/// measures it.
rigExec::RigExecReal
OriginDistance(const Mat4r &a, const Mat4r &b)
{
    const rigExec::RigExecReal x = b._mtx[3][0] - a._mtx[3][0],
                               y = b._mtx[3][1] - a._mtx[3][1],
                               z = b._mtx[3][2] - a._mtx[3][2];
    return std::sqrt(x * x + y * y + z * z);
}

bool
CheckAutoClavicle(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (!SameCount(CheckElements(check, AutoClavicleFkDefault()), 3))
        return Fail(error, "AutoClavicle", "needs three FK default frames");
    if (!FlagAt(check.batch, kHasLimb, check.k))
        return true;
    if (!Fed(check, AutoClavicleLimbRests()) ||
        !SameCount(CheckElements(check, AutoClavicleLimbRests()), 3))
        return Fail(error, "AutoClavicle", "needs three limb rest frames");
    return true;
}

bool
AutoClavicleOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const struct {
        rigExec::RigExecAutoClavicleConstantsView constants;
        bool hasLimb;
    } p = {ConstantsAt(batch, k), FlagAt(batch, kHasLimb, k)};
    const Mat4r &target = *In<Mat4r>(io, AutoClavicleTarget());
    const auto &fkDefault =
        *In<RigExecArray<Mat4r>>(io, AutoClavicleFkDefault());
    if (fkDefault.Size() != 3)
        return Fail(error, "AutoClavicle", "needs three FK default frames");
    rigExec::RigExecAutoClavicleFrames f;
    f.targetPosed = Rows(&target);
    f.pivotPosed = Rows(In<Mat4r>(io, AutoClaviclePivot()));
    f.anchorPosed = Rows(In<Mat4r>(io, AutoClavicleAnchor()));
    f.anchorDefault = Rows(In<Mat4r>(io, AutoClavicleAnchorDefault()));
    f.fkPosed = Rows(In<Mat4r>(io, AutoClavicleFkPosed()));
    for (size_t i = 0; i < 3; ++i)
        f.fkDefault[i] = Rows(&fkDefault[i]);
    f.ikTargetPosed = Rows(In<Mat4r>(io, AutoClavicleIkTarget()));
    f.polePosed = Rows(In<Mat4r>(io, AutoClaviclePole()));
    f.ikBlend = *In<rigExec::RigExecReal>(io, AutoClavicleIkBlend());
    f.amount = *In<rigExec::RigExecReal>(io, AutoClavicleAmount());
    f.hasLimb = p.hasLimb;
    if (p.hasLimb) {
        const auto *rests =
            In<RigExecArray<Mat4r>>(io, AutoClavicleLimbRests());
        if (!rests || rests->Size() != 3)
            return Fail(error, "AutoClavicle", "needs three limb rest frames");
        f.limb.stretch =
            InOr(io, AutoClavicleStretch(), rigExec::RigExecReal(1.0));
        f.limb.pin = InOr(io, AutoClaviclePin(), rigExec::RigExecReal(0.0));
        f.limb.upperScale =
            InOr(io, AutoClavicleUpperScale(), rigExec::RigExecReal(1.0));
        f.limb.lowerScale =
            InOr(io, AutoClavicleLowerScale(), rigExec::RigExecReal(1.0));
        f.limb.softDistance =
            InOr(io, AutoClavicleSoftDistance(), rigExec::RigExecReal(0.0));
        f.limb.scaleCalibration =
            InOr(io, AutoClavicleScaleCalibration(), rigExec::RigExecReal(0.0));
        f.twistRadians =
            InOr(io, AutoClavicleTwist(), rigExec::RigExecReal(0.0)) *
            rigExec::RigExecScratchAcos(-rigExec::RigExecReal(1.0)) / 180;
        f.limbRestUpper =
            OriginDistance((*rests)[0], (*rests)[1]) +
            InOr(io, AutoClavicleUpperOffset(), rigExec::RigExecReal(0.0));
        f.limbRestLower =
            OriginDistance((*rests)[1], (*rests)[2]) +
            InOr(io, AutoClavicleLowerOffset(), rigExec::RigExecReal(0.0));
    }
    const auto finite = [](const rigExec::RigExecReal *m) {
        for (int i = 0; m && i < 16; ++i)
            if (!std::isfinite(m[i]))
                return false;
        return true;
    };
    const rigExec::RigExecReal *const frames[] = {
        f.targetPosed,   f.pivotPosed,   f.anchorPosed,  f.anchorDefault,
        f.fkPosed,       f.fkDefault[0], f.fkDefault[1], f.fkDefault[2],
        f.ikTargetPosed, f.polePosed};
    for (const rigExec::RigExecReal *frame : frames)
        if (!finite(frame))
            return Fail(error, "AutoClavicle",
                        "has no usable frame for its limb");
    if (p.hasLimb)
        for (size_t i = 0; i < 3; ++i)
            if (!finite(Rows(&(
                    *In<RigExecArray<Mat4r>>(io, AutoClavicleLimbRests()))[i])))
                return Fail(error, "AutoClavicle",
                            "has no usable frame for its limb");
    rigExec::RigExecReal delta[3];
    rigExec::RigExecAutoClavicleShift(p.constants, f, delta);
    Out<Vec3r>(io, AutoClavicleDelta()) = Vec3r(delta[0], delta[1], delta[2]);
    Mat4r &out = Out<Mat4r>(io, AutoClavicleOut());
    out = target;
    for (int k = 0; k < 3; ++k)
        out._mtx[3][k] = target._mtx[3][k] + delta[k];
    return true;
}

bool
RunAutoClavicle(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return AutoClavicleOne(batch, k, error);
    });
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

namespace names = rigExec::SchemaAttrText;
using authoring::Authored;

constexpr rigExec::RigExecSchemaInfo kSchema =
    authoring::HandAuthored(rigExec::SchemaTypeName::RigExecAutoClavicle);

const rigExec::RigExecReal kDefaultIkValue = 1.0;
const rigExec::RigExecReal kDefaultGain = rigExec::RigExecReal(0.4);
const int32_t kGaussian = 0;
const char *const kKernels[] = {"gaussian", "linear"};
const rigExec::RigExecPropertyInfo kTarget =
    authoring::Relationship(names::rigExecTarget);
const rigExec::RigExecPropertyInfo kPivot =
    authoring::Relationship(names::rigExecPivot);
const rigExec::RigExecPropertyInfo kAnchor =
    authoring::Relationship(names::rigExecAnchor);
const rigExec::RigExecPropertyInfo kIkTarget =
    authoring::Relationship(names::rigExecIkTarget);
const rigExec::RigExecPropertyInfo kIkValueProperty = authoring::WithType(
    authoring::Property(names::rigExecIkValue, &kDefaultIkValue),
    authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kGainProperty =
    authoring::WithType(authoring::Property(names::inputsGain, &kDefaultGain),
                        authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kKernelProperty =
    authoring::Tokens(names::rigExecKernel, &kGaussian, kKernels);

const rigExec::RigExecPortDesc kPorts[] = {
    Authored({&AutoClavicleTarget(), &rigExecStd::Mat4rType(),
              kRigExecPortInput, "target"},
             kTarget),
    Authored({&AutoClaviclePivot(), &rigExecStd::Mat4rType(), kRigExecPortInput,
              "pivot"},
             kPivot),
    Authored({&AutoClavicleAnchor(), &rigExecStd::Mat4rType(),
              kRigExecPortInput, "anchor"},
             kAnchor),
    {&AutoClavicleAnchorDefault(), &rigExecStd::Mat4rType(), kRigExecPortInput,
     "anchorDefault"},
    {&AutoClavicleFkPosed(), &rigExecStd::Mat4rType(), kRigExecPortInput,
     "fkPosed"},
    {&AutoClavicleFkDefault(), &rigExecStd::Mat4rArray(), kRigExecPortInput,
     "fkDefault"},
    Authored({&AutoClavicleIkTarget(), &rigExecStd::Mat4rType(), kOptional,
              "ikTarget"},
             kIkTarget),
    {&AutoClaviclePole(), &rigExecStd::Mat4rType(), kOptional, "pole"},
    {&AutoClavicleIkBlend(), &rigExecStd::RealType(), kRigExecPortInput,
     "ikBlend"},
    {&AutoClavicleAmount(), &rigExecStd::RealType(), kRigExecPortInput,
     "amount"},
    {&AutoClavicleLimbRests(), &rigExecStd::Mat4rArray(), kOptional,
     "limbRests"},
    {&AutoClavicleStretch(), &rigExecStd::RealType(), kOptional, "stretch"},
    {&AutoClaviclePin(), &rigExecStd::RealType(), kOptional, "pin"},
    {&AutoClavicleUpperScale(), &rigExecStd::RealType(), kOptional,
     "upperScale"},
    {&AutoClavicleLowerScale(), &rigExecStd::RealType(), kOptional,
     "lowerScale"},
    {&AutoClavicleSoftDistance(), &rigExecStd::RealType(), kOptional,
     "softDistance"},
    {&AutoClavicleScaleCalibration(), &rigExecStd::RealType(), kOptional,
     "scaleCalibration"},
    {&AutoClavicleTwist(), &rigExecStd::RealType(), kOptional, "twist"},
    {&AutoClavicleUpperOffset(), &rigExecStd::RealType(), kOptional,
     "upperLengthOffset"},
    {&AutoClavicleLowerOffset(), &rigExecStd::RealType(), kOptional,
     "lowerLengthOffset"},
    {&AutoClavicleDelta(), &rigExecStd::Vec3rType(), kRigExecPortOutput,
     "delta"},
    {&AutoClavicleOut(), &rigExecStd::Mat4rType(), kRigExecPortOutput, "out"},
};

void
ClavicleValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const AutoClavicleOpPayload *>(payload);
    const rigExec::RigExecAutoClavicleConstants &c = p.constants;
    out.Set(kBasis, c.basis, 9);
    out.Set(kIkValue, c.ikValue);
    out.Set(kGain, c.gain);
    out.Set(kKernel, int32_t(c.kernel));
    SetFlag(out, kNormalize, c.normalize);
    SetList(out, kSwingCount, c.swings);
    SetList(out, kWidthCount, c.widths);
    SetList(out, kGainCount, c.gains);
    SetList(out, kWeightCount, c.weights);
    SetFlag(out, kHasLimb, p.hasLimb);
}

const rigExec::RigExecFieldDesc kFields[] = {
    Fixed(Value("basis", rigExecStd::RealType()), 9),
    Authored(Value("ikValue", rigExecStd::RealType()), kIkValueProperty),
    Authored(Value("gain", rigExecStd::RealType()), kGainProperty),
    Authored(Value("kernel", rigExecStd::IntType()), kKernelProperty),
    Flag("normalize"),
    Count("swingCount"),
    Items("swings", rigExecStd::RealType(), kSwingCount),
    Count("widthCount"),
    Items("widths", rigExecStd::RealType(), kWidthCount),
    Count("gainCount"),
    Items("gains", rigExecStd::RealType(), kGainCount),
    Count("weightCount"),
    Items("weights", rigExecStd::RealType(), kWeightCount),
    Flag("hasLimb"),
};

const rigExec::RigExecOpDesc kDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "AutoClavicle";
    d.schema = &kSchema;
    d.ports = kPorts;
    d.portCount = std::size(kPorts);
    d.runBatch = &RunAutoClavicle;
    d.validate = &CheckAutoClavicle;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = kFields;
    d.payloadFieldCount = std::size(kFields);
    d.payloadVersion = 1;
    d.payloadValues = &ClavicleValues;
    return d;
}();

} // namespace

void
RegisterAutoClavicleOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(AutoClavicle(), kDesc);
}

} // namespace rigExecOps
