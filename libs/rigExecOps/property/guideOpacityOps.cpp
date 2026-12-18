#include "rigExecOps/property/guideOpacityOps.h"

#include "rigExecOps/fieldIo.h"
#include "rigExecOps/internalOps.h"
#include "rigExecOps/opIo.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <string>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(GuideOpacityFloat)
RIGEXEC_DEFINE_OP_HANDLE(GuideOpacityDouble)

RIGEXEC_DEFINE_PORT_HANDLE(GuideIn)
RIGEXEC_DEFINE_PORT_HANDLE(GuideAuthored)
RIGEXEC_DEFINE_PORT_HANDLE(GuideInvert)
RIGEXEC_DEFINE_PORT_HANDLE(GuideMinimum)
RIGEXEC_DEFINE_PORT_HANDLE(GuideOut)

namespace {

using rigExec::RigExecBatchInstance;
using rigExec::RigExecOpBatch;
using rigExec::RigExecOpIo;
using namespace fieldIo;
using namespace opIo;

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

/// The payload's declared fields, in saved order.
enum GuideField : uint32_t {
    kFloorDefault,
    kInvert,
};

/// Instance \p k of one guide op: the resolved opacity, in float or double.
/// T is the op's In and Out type: the float op reads a float, the double
/// op reads a double and computes on its float, as DoubleMath does.
template <class T>
bool
GuideOne(const RigExecOpBatch &batch, size_t k, const char *name,
         std::string *error)
{
    const RigExecOpIo io = RigExecBatchInstance(batch, k);
    const T *source = In<T>(io, GuideIn());
    const float authored = InOr(io, GuideAuthored(), 0.0f);
    if (!source) {
        // An unconnected attribute draws exactly what it says: no
        // complement, no floor.
        Out<T>(io, GuideOut()) = T(authored);
        return true;
    }
    const float minimum =
        InOr(io, GuideMinimum(), ValueAt<float>(batch, kFloorDefault, k));
    if (!std::isfinite(*source) || !std::isfinite(minimum))
        return Fail(error, name, "source or minimum is not finite");
    // The reference arithmetic, in double: a float source widens exactly,
    // so a float and a double source share one computation.
    const double driven = double(float(*source));
    const double bound = std::min(1.0, std::max(0.0, double(minimum)));
    const bool invert = InOr(io, GuideInvert(), FlagAt(batch, kInvert, k));
    const double value = invert ? 1.0 - driven : driven;
    Out<T>(io, GuideOut()) = T(std::min(1.0, std::max(bound, value)));
    return true;
}

bool
RunGuideFloat(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return GuideOne<float>(batch, k, "GuideOpacityFloat", error);
    });
}

bool
RunGuideDouble(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return GuideOne<double>(batch, k, "GuideOpacityDouble", error);
    });
}

void
GuideOpacityValues(const void *payload, rigExec::RigExecFieldValues &out)
{
    const GuideOpacityPayload &p =
        *static_cast<const GuideOpacityPayload *>(payload);
    out.Set(kFloorDefault, p.floorDefault);
    out.Set(kInvert, p.invert);
}

const rigExec::RigExecFieldDesc kGuideFields[] = {
    Value("floorDefault", rigExecStd::FloatType()),
    Value("invert", rigExecStd::BoolType()),
};

const rigExec::RigExecPortDesc kGuideFloatPorts[] = {
    {&GuideIn(), &rigExecStd::FloatType(), kOptional, "in"},
    {&GuideAuthored(), &rigExecStd::FloatType(), kOptional, "authored"},
    {&GuideInvert(), &rigExecStd::BoolType(), kOptional, "invert"},
    {&GuideMinimum(), &rigExecStd::FloatType(), kOptional, "minimum"},
    {&GuideOut(), &rigExecStd::FloatType(), kRigExecPortOutput, "out"},
};

const rigExec::RigExecPortDesc kGuideDoublePorts[] = {
    {&GuideIn(), &rigExecStd::DoubleType(), kOptional, "in"},
    {&GuideAuthored(), &rigExecStd::FloatType(), kOptional, "authored"},
    {&GuideInvert(), &rigExecStd::BoolType(), kOptional, "invert"},
    {&GuideMinimum(), &rigExecStd::FloatType(), kOptional, "minimum"},
    {&GuideOut(), &rigExecStd::DoubleType(), kRigExecPortOutput, "out"},
};

rigExec::RigExecOpDesc
GuideDesc(const char *name, const rigExec::RigExecPortDesc *ports,
          size_t portCount, rigExec::RigExecOpBatchFn runBatch)
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = name;
    d.ports = ports;
    d.portCount = portCount;
    d.runBatch = runBatch;
    d.payloadFields = kGuideFields;
    d.payloadFieldCount = std::size(kGuideFields);
    d.payloadVersion = 1;
    d.payloadValues = &GuideOpacityValues;
    d.capabilities = rigExec::kRigExecOpBakeable;
    return internalOps::WithSchema(d, internalOps::kGuideOpacity);
}

// The registry keeps a pointer to each descriptor, so both live here.
const rigExec::RigExecOpDesc kGuideFloatDesc =
    GuideDesc("GuideOpacityFloat", kGuideFloatPorts,
              std::size(kGuideFloatPorts), &RunGuideFloat);
const rigExec::RigExecOpDesc kGuideDoubleDesc =
    GuideDesc("GuideOpacityDouble", kGuideDoublePorts,
              std::size(kGuideDoublePorts), &RunGuideDouble);

} // namespace

void
RegisterGuideOpacityOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(GuideOpacityFloat(), kGuideFloatDesc);
    registrar.Add(GuideOpacityDouble(), kGuideDoubleDesc);
}

} // namespace rigExecOps
