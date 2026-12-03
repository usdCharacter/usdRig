#include "rigExecOps/solver/splineIkOps.h"

#include "rigExecOps/fieldIo.h"
#include "rigExecOps/authoring.h"
#include "rigExecOps/opIo.h"
#include "rigExecMath/real.h"
#include "rigExecMath/splineIkKernel.h"
#include "rigExecRigTypes/rigTypes.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecSchema/schemaNames.h"

#include <array>
#include <iterator>
#include <string>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(SplineIk)

RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRestJoints)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRestRoot)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRestMid)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRestEnd)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRoot)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkMid)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkEnd)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkVolumeWeights)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkPreserveVolume)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkMidFollow)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkRoll)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkTwist)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkMinLengthRatio)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkOut)
RIGEXEC_DEFINE_PORT_HANDLE(SplineIkOutRests)

namespace {

using rigExec::RigExecOpBatch;
using rigExec::RigExecOpIo;
using rigExecRig::PointFrame;
using rigExecRig::PointFrameArray;
using rigExecRig::PointLandmarks;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3f;
using rigExecStd::Vec3r;
using namespace opIo;
using namespace fieldIo;

/// SplineIk's declared fields, in saved order.
enum SplineField : uint32_t { kRestLengthChain, kAimRootTangent };

struct Rest {
    std::array<Vec3r, 4> cvs{};
    PointFrame rootControl, midControl, endControl;
    std::vector<PointFrame> joints;
    std::vector<rigExec::RigExecReal> segmentLengths;
    rigExec::RigExecReal restArcLength = 0.0;
    std::vector<rigExec::RigExecReal> volumeWeights;
};

struct Controls {
    PointFrame root, mid, end;
};

struct Params {
    rigExec::RigExecReal preserveVolume = 1.0;
    rigExec::RigExecReal midFollowWeight = 0.5;
    rigExec::RigExecReal roll = 0.0;
    rigExec::RigExecReal twist = 0.0;
    rigExec::RigExecReal minLengthRatio = 0.0;
    bool aimRootTangent = false;
};

struct Joint {
    PointFrame frame;
    Vec3r scale{1.0, 1.0, 1.0};
    rigExec::RigExecReal arcDistance = 0.0;
    rigExec::RigExecReal arcParam = 0.0;
    rigExec::RigExecReal twist = 0.0;
};

struct Result {
    std::array<Vec3r, 4> cvs{};
    rigExec::RigExecReal arcLength = 0.0;
    rigExec::RigExecReal ratio = 1.0;
    rigExec::RigExecReal roll = 0.0;
    rigExec::RigExecReal twist = 0.0;
    std::vector<Joint> joints;
};

/// SplineIk's op state: the rest description, the solve and their inputs.
struct SplineScratch {
    std::vector<PointFrame> joints;
    std::vector<rigExec::RigExecReal> volume;
    Rest rest;
    Result result;
    std::vector<rigExec::RigExecSplineIkScratchVec> positions, tangents;
};

bool
SplineIkOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    SplineIkPayload p;
    p.restLengthChain = FlagAt(batch, kRestLengthChain, k);
    p.aimRootTangent = FlagAt(batch, kAimRootTangent, k);
    const auto *restJoints =
        In<RigExecArray<PointFrame>>(io, SplineIkRestJoints());
    const auto *volumeIn =
        In<RigExecArray<rigExec::RigExecReal>>(io, SplineIkVolumeWeights());
    const auto *outRests =
        In<RigExecArray<PointLandmarks>>(io, SplineIkOutRests());
    auto &scratch =
        *static_cast<SplineScratch *>(rigExec::RigExecBatchState(batch, k));
    scratch.joints.assign(restJoints->begin(), restJoints->end());
    if (volumeIn)
        scratch.volume.assign(volumeIn->begin(), volumeIn->end());
    else
        scratch.volume.clear();
    const std::vector<rigExec::RigExecReal> &volume = scratch.volume;
    const size_t n = restJoints->Size();
    if (n == 0)
        return Fail(error, "SplineIk", "needs at least one joint");
    if (!volume.empty() && volume.size() != n)
        return Fail(error, "SplineIk", "needs one volume weight per joint");
    if (outRests && outRests->Size() != n)
        return Fail(error, "SplineIk", "needs one output rest per joint");
    Rest &rest = scratch.rest;
    rigExec::RigExecSplineIkMakeRestKernel<Vec3r>(
        scratch.joints, *In<PointFrame>(io, SplineIkRestRoot()),
        *In<PointFrame>(io, SplineIkRestMid()),
        *In<PointFrame>(io, SplineIkRestEnd()), volume, p.restLengthChain,
        &rest);
    const Controls controls = {*In<PointFrame>(io, SplineIkRoot()),
                               *In<PointFrame>(io, SplineIkMid()),
                               *In<PointFrame>(io, SplineIkEnd())};
    Params params;
    params.preserveVolume =
        InOr(io, SplineIkPreserveVolume(), rigExec::RigExecReal(1.0));
    params.midFollowWeight =
        InOr(io, SplineIkMidFollow(), rigExec::RigExecReal(0.5));
    params.roll = InOr(io, SplineIkRoll(), rigExec::RigExecReal(0.0));
    params.twist = InOr(io, SplineIkTwist(), rigExec::RigExecReal(0.0));
    params.minLengthRatio =
        InOr(io, SplineIkMinLengthRatio(), rigExec::RigExecReal(0.0));
    params.aimRootTangent = p.aimRootTangent;
    Result &result = scratch.result;
    // A false solve still lays out every joint, flagged degenerate.
    rigExec::RigExecSolveSplineIkKernel<Vec3f, Vec3r, PointFrame>(
        rest, controls, params, &result, &scratch.positions, &scratch.tangents);
    PointFrameArray &out = Out<PointFrameArray>(io, SplineIkOut());
    out.frames.Resize(n);
    out.rests.Resize(n);
    for (size_t i = 0; i < n; ++i) {
        out.frames[i] = result.joints[i].frame;
        out.rests[i] = outRests ? (*outRests)[i] : (*restJoints)[i].points;
    }
    return true;
}

bool
CheckSplineIk(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const size_t joints = CheckElements(check, SplineIkRestJoints());
    if (joints == 0)
        return Fail(error, "SplineIk", "needs at least one joint");
    const size_t volume = CheckElements(check, SplineIkVolumeWeights());
    if (Fed(check, SplineIkVolumeWeights()) && volume != 0 &&
        !SameCount(volume, joints))
        return Fail(error, "SplineIk", "needs one volume weight per joint");
    if (Fed(check, SplineIkOutRests()) &&
        !SameCount(CheckElements(check, SplineIkOutRests()), joints))
        return Fail(error, "SplineIk", "needs one output rest per joint");
    return true;
}

bool
RunSplineIk(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed,
                        [&](size_t k) { return SplineIkOne(batch, k, error); });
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
    authoring::HandAuthored(rigExec::SchemaTypeName::RigExecSplineIk);

const rigExec::RigExecReal kZero = 0.0;
const rigExec::RigExecReal kHalf = 0.5;
const rigExec::RigExecReal kOne = 1.0;
const RigExecArray<rigExec::RigExecReal> kNoWeights;
const rigExec::RigExecPropertyInfo kVolumeWeights = authoring::WithType(
    authoring::Uniform(names::rigExecVolumeWeights, &kNoWeights), "float[]");
const rigExec::RigExecPropertyInfo kPreserveVolume =
    authoring::WithType(authoring::Property(names::inputsPreserveVolume, &kOne),
                        authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kMidFollow = authoring::WithType(
    authoring::Property(names::inputsMidFollowWeight, &kHalf),
    authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kRoll = authoring::WithType(
    authoring::Property(names::inputsRoll, &kZero), authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kTwist = authoring::WithType(
    authoring::Property(names::inputsTwist, &kZero), authoring::kRealAuthored);
const rigExec::RigExecPropertyInfo kMinLengthRatio = authoring::WithType(
    authoring::Property(names::inputsMinLengthRatio, &kZero),
    authoring::kRealAuthored);

const rigExec::RigExecPortDesc kPorts[] = {
    {&SplineIkRestJoints(), &rigExecRig::PointFrameList(), kRigExecPortInput,
     "restJoints"},
    {&SplineIkRestRoot(), &rigExecRig::PointFrameType(), kRigExecPortInput,
     "restRoot"},
    {&SplineIkRestMid(), &rigExecRig::PointFrameType(), kRigExecPortInput,
     "restMid"},
    {&SplineIkRestEnd(), &rigExecRig::PointFrameType(), kRigExecPortInput,
     "restEnd"},
    {&SplineIkRoot(), &rigExecRig::PointFrameType(), kRigExecPortInput, "root"},
    {&SplineIkMid(), &rigExecRig::PointFrameType(), kRigExecPortInput, "mid"},
    {&SplineIkEnd(), &rigExecRig::PointFrameType(), kRigExecPortInput, "end"},
    Authored({&SplineIkVolumeWeights(), &rigExecStd::RealArray(), kOptional,
              "volumeWeights"},
             kVolumeWeights),
    Authored({&SplineIkPreserveVolume(), &rigExecStd::RealType(), kOptional,
              "preserveVolume"},
             kPreserveVolume),
    Authored({&SplineIkMidFollow(), &rigExecStd::RealType(), kOptional,
              "midFollowWeight"},
             kMidFollow),
    Authored({&SplineIkRoll(), &rigExecStd::RealType(), kOptional, "roll"},
             kRoll),
    Authored({&SplineIkTwist(), &rigExecStd::RealType(), kOptional, "twist"},
             kTwist),
    Authored({&SplineIkMinLengthRatio(), &rigExecStd::RealType(), kOptional,
              "minLengthRatio"},
             kMinLengthRatio),
    {&SplineIkOut(), &rigExecRig::PointFrameArrayType(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::Input, &SplineIkRestJoints()},
    {&SplineIkOutRests(), &rigExecRig::PointLandmarksList(), kOptional,
     "outRests"},
};

void
SplineValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const SplineIkPayload *>(payload);
    SetFlag(out, kRestLengthChain, p.restLengthChain);
    SetFlag(out, kAimRootTangent, p.aimRootTangent);
}

const rigExec::RigExecFieldDesc kFields[] = {
    Flag("restLengthChain"),
    Flag("aimRootTangent"),
};

const rigExec::RigExecOpDesc kDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "SplineIk";
    d.schema = &kSchema;
    d.ports = kPorts;
    d.portCount = std::size(kPorts);
    d.runBatch = &RunSplineIk;
    d.validate = &CheckSplineIk;
    d.state = StateOf<SplineScratch>();
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = kFields;
    d.payloadFieldCount = std::size(kFields);
    d.payloadVersion = 2;
    d.payloadValues = &SplineValues;
    return d;
}();

} // namespace

void
RegisterSplineIkOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(SplineIk(), kDesc);
}

} // namespace rigExecOps
