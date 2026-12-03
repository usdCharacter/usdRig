#include "rigExecOps/constraint/matchOps.h"

#include "rigExecMath/ikFkMatchKernel.h"
#include "rigExecMath/poseArithmeticKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/spaceMatchKernel.h"
#include "rigExecMath/switchMathKernel.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/constraint/spaceSwitchFields.h"
#include "rigExecOps/opIo.h"
#include "rigExecOps/authoring.h"
#include "rigExecOps/internalOps.h"
#include "rigExecEvalCore/pose.h"
#include "rigExecRigTypes/rigTypes.h"
#include "rigExecRuntime/poseMath.h"
#include "rigExecSchema/schemaNames.h"

#include <array>
#include <cmath>
#include <iterator>
#include <string>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(IkFkMatch)

RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchWeight)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSwitch)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchStretch)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSoftDistance)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchUpperScale)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchLowerScale)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPin)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchTwist)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSources)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchRests)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchChannels)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchHasSpace)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSpaceRest)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSpacePosed)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPoleMode)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPosedDefault)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchParentDefaultInverse)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchParentPosed)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchParentDefault)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSwitchSpaceDefault)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSwitchSpacePosed)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSourceDefaults)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchSourcePosed)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchActive)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchIkValues)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchFkValues)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchShown)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchShownMask)

RIGEXEC_DEFINE_OP_HANDLE(SpaceMatch)

RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchTarget)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchChannels)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchPosedDefault)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchParentDefaultInverse)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchParentPosed)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchParentDefault)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchSpaceDefault)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchSpacePosed)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchSourceDefaults)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchSourcePosed)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchValues)
RIGEXEC_DEFINE_PORT_HANDLE(SpaceMatchStatus)

RIGEXEC_DEFINE_OP_HANDLE(IkFkMatchPresent)

RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPresentEntering)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPresentShown)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPresentShownMask)
RIGEXEC_DEFINE_PORT_HANDLE(IkFkMatchPresentPresented)

namespace {

using rigExec::RigExecIkFkMatchChannels;
using rigExec::RigExecOpIo;
using rigExecStd::Mat4r;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3r;
using namespace opIo;
using namespace fieldIo;
using namespace spaceSwitchFields;
using rigExec::RigExecOpBatch;

/// The match payloads' declared fields, in saved order: the space switch,
/// then IkFkMatch's own.
enum MatchField : uint32_t {
    kRideCount = spaceSwitchFields::kSpaceSwitchFieldCount,
    kRides,
    kIkValue,
    kScaleCalibration,
    kUpperLengthOffset,
    kLowerLengthOffset,
    kStretchLimb,
};

const rigExec::RigExecReal *
Rows(const Mat4r &m)
{
    return &m._mtx[0][0];
}

Mat4r
FromRows(const rigExec::RigExecReal *rows)
{
    Mat4r m;
    std::copy(rows, rows + 16, &m._mtx[0][0]);
    return m;
}

/// What IkFkMatch's pole switch works in, kept so a steady frame allocates
/// nothing.
struct IkFkMatchState {
    SwitchInputs inputs;
    SwitchRecord record;
};

/// The space switch's composed matrix read back through its landmarks;
/// false for a frame the pose walk would refuse (RigExecReadLandmarkMatrixT).
bool
RunSwitch(const SwitchRecord &record, const SwitchInputs &input, Mat4r *out)
{
    Mat4r composed(1.0);
    return rigExec::RigExecRunSpaceSwitchArithmetic<SwitchMath>(record, input,
                                                                &composed) &&
           rigExec::RigExecReadLandmarkMatrixT<rigExec::RrMat3r, Vec3r>(
               composed, out) == rigExec::RigExecLandmarkRead::Read;
}

RigExecIkFkMatchChannels
ChannelsAt(const RigExecArray<rigExec::RigExecReal> &values, size_t control)
{
    const rigExec::RigExecReal *v =
        values.Data() + control * kMatchChannelStride;
    RigExecIkFkMatchChannels ch;
    for (int k = 0; k < 3; ++k) {
        ch.t[k] = v[k];
        ch.s[k] = v[3 + k];
        ch.r[k] = v[6 + k];
        ch.sign[k] = v[10 + k];
        ch.order[k] = char(v[15 + k]);
    }
    ch.spin = v[9];
    ch.units = v[13];
    return ch;
}

struct IkFkSwitchPorts {
    const rigExec::RigExecPortHandle &posedDefault = IkFkMatchPosedDefault();
    const rigExec::RigExecPortHandle &parentDefaultInverse =
        IkFkMatchParentDefaultInverse();
    const rigExec::RigExecPortHandle &parentPosed = IkFkMatchParentPosed();
    const rigExec::RigExecPortHandle &parentDefault = IkFkMatchParentDefault();
    const rigExec::RigExecPortHandle &spaceDefault =
        IkFkMatchSwitchSpaceDefault();
    const rigExec::RigExecPortHandle &spacePosed = IkFkMatchSwitchSpacePosed();
    const rigExec::RigExecPortHandle &sourceDefaults =
        IkFkMatchSourceDefaults();
    const rigExec::RigExecPortHandle &sourcePosed = IkFkMatchSourcePosed();
};

struct SpaceSwitchPorts {
    const rigExec::RigExecPortHandle &posedDefault = SpaceMatchPosedDefault();
    const rigExec::RigExecPortHandle &parentDefaultInverse =
        SpaceMatchParentDefaultInverse();
    const rigExec::RigExecPortHandle &parentPosed = SpaceMatchParentPosed();
    const rigExec::RigExecPortHandle &parentDefault = SpaceMatchParentDefault();
    const rigExec::RigExecPortHandle &spaceDefault = SpaceMatchSpaceDefault();
    const rigExec::RigExecPortHandle &spacePosed = SpaceMatchSpacePosed();
    const rigExec::RigExecPortHandle &sourceDefaults =
        SpaceMatchSourceDefaults();
    const rigExec::RigExecPortHandle &sourcePosed = SpaceMatchSourcePosed();
};

/// A space switch's sources and carry agree with its setup where known.
template <class Port>
bool
CheckSwitch(const rigExec::RigExecOpCheck &check, const Port &port,
            const char *op, std::string *error)
{
    const SwitchSettings setup = SwitchAt(check.batch, check.k);
    if (setup.hasCarry &&
        (!Fed(check, port.spaceDefault) || !Fed(check, port.spacePosed)))
        return Fail(error, op, "its switch's carry space is not fed");
    const size_t count = setup.world.Size();
    if (!SameCount(CheckElements(check, port.sourceDefaults), count) ||
        !SameCount(CheckElements(check, port.sourcePosed), count))
        return Fail(error, op, "its switch's sources do not match it");
    return true;
}

bool
CheckIkFkMatch(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (!SameCount(CheckElements(check, IkFkMatchSources()), 10) ||
        !SameCount(CheckElements(check, IkFkMatchRests()), 8) ||
        !SameCount(CheckElements(check, IkFkMatchChannels()),
                   5 * kMatchChannelStride))
        return Fail(error, "IkFkMatch",
                    "needs 10 sources, 8 rests and 5 controls' channels");
    if (SwitchAt(check.batch, check.k).hasCarry &&
        (!Fed(check, IkFkMatchSwitchSpaceDefault()) ||
         !Fed(check, IkFkMatchSwitchSpacePosed())))
        return Fail(error, "IkFkMatch", "its switch's carry space is not fed");
    return true;
}

bool
CheckSpaceMatch(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (!SwitchAt(check.batch, check.k).world.Size())
        return Fail(error, "SpaceMatch", "needs at least one space");
    if (!SameCount(CheckElements(check, SpaceMatchChannels()),
                   kMatchChannelStride))
        return Fail(error, "SpaceMatch", "needs one control's channels");
    return CheckSwitch(check, SpaceSwitchPorts(), "SpaceMatch", error);
}

// RigExecIkFkMatchConstraint's arithmetic, as the evaluator runs it over
// Gf: the IK half, the pole's parent once the IK control has moved,
// the FK half, and the half presented on the joints.
bool
IkFkMatchOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    struct {
        SwitchSettings poleSwitch;
        rigExec::RigExecFieldView<const uint8_t> poleSourceRides;
        rigExec::RigExecReal ikValue, scaleCalibration, upperLengthOffset,
            lowerLengthOffset;
        bool stretchLimb;
    } const p = {SwitchAt(batch, k),
                 ListAt<uint8_t>(batch, kRides, k),
                 ValueAt<rigExec::RigExecReal>(batch, kIkValue, k),
                 ValueAt<rigExec::RigExecReal>(batch, kScaleCalibration, k),
                 ValueAt<rigExec::RigExecReal>(batch, kUpperLengthOffset, k),
                 ValueAt<rigExec::RigExecReal>(batch, kLowerLengthOffset, k),
                 FlagAt(batch, kStretchLimb, k)};
    auto &ikValues =
        Out<RigExecArray<rigExec::RigExecReal>>(io, IkFkMatchIkValues());
    auto &fkValues =
        Out<RigExecArray<rigExec::RigExecReal>>(io, IkFkMatchFkValues());
    auto &shown = Out<RigExecArray<Mat4r>>(io, IkFkMatchShown());
    uint32_t &shownMask = Out<uint32_t>(io, IkFkMatchShownMask());
    ikValues.Resize(11);
    fkValues.Resize(20);
    for (size_t k = 0; k < 11; ++k)
        ikValues[k] = 0.0;
    for (size_t k = 0; k < 20; ++k)
        fkValues[k] = 0.0;
    shown.Resize(5);
    for (size_t k = 0; k < 5; ++k)
        shown[k] = Mat4r(1.0);
    shownMask = 0;
    if (!*In<uint8_t>(io, IkFkMatchEnabled()))
        return true;
    const auto &sources = *In<RigExecArray<Mat4r>>(io, IkFkMatchSources());
    const auto &rests = *In<RigExecArray<Mat4r>>(io, IkFkMatchRests());
    const auto &channelValues =
        *In<RigExecArray<rigExec::RigExecReal>>(io, IkFkMatchChannels());
    if (sources.Size() != 10 || rests.Size() != 8 ||
        channelValues.Size() != 5 * kMatchChannelStride)
        return Fail(error, "IkFkMatch",
                    "needs 10 sources, 8 rests and 5 "
                    "controls' channels");
    const Mat4r *input = sources.Data();
    const Mat4r *rest = rests.Data();
    const Mat4r *control = input + 5;
    RigExecIkFkMatchChannels channels[5];
    for (size_t i = 0; i < 5; ++i)
        channels[i] = ChannelsAt(channelValues, i);
    rigExec::RigExecLimbStretch limb;
    limb.stretch = *In<rigExec::RigExecReal>(io, IkFkMatchStretch());
    limb.softDistance = *In<rigExec::RigExecReal>(io, IkFkMatchSoftDistance());
    limb.upperScale = *In<rigExec::RigExecReal>(io, IkFkMatchUpperScale());
    limb.lowerScale = *In<rigExec::RigExecReal>(io, IkFkMatchLowerScale());
    limb.pin = *In<rigExec::RigExecReal>(io, IkFkMatchPin());
    limb.scaleCalibration = p.scaleCalibration;
    // The IK solve's space carries its rest lengths and soft distance.
    rigExec::RigExecReal space[16];
    const rigExec::RigExecReal *spaceMatrix = nullptr;
    if (*In<uint8_t>(io, IkFkMatchHasSpace())) {
        const Mat4r carry = In<Mat4r>(io, IkFkMatchSpaceRest())->GetInverse() *
                            *In<Mat4r>(io, IkFkMatchSpacePosed());
        std::copy(Rows(carry), Rows(carry) + 16, space);
        spaceMatrix = space;
    }
    rigExec::RigExecReal restOrigins[3][3], restUpper = 0, restLower = 0,
                                            spaceFactor = 1;
    for (size_t i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k)
            restOrigins[i][k] = rest[i]._mtx[3][k];
    rigExec::RigExecIkFkMatchRestLengths(
        restOrigins, spaceMatrix, p.upperLengthOffset, p.lowerLengthOffset,
        &restUpper, &restLower, &spaceFactor);
    limb.softDistance *= spaceFactor;
    rigExec::RigExecIkFkMatchIkInputs ikIn;
    for (size_t i = 0; i < 3; ++i)
        ikIn.joints[i] = Rows(input[i]);
    ikIn.root = Rows(input[3]);
    ikIn.effectorPosed = Rows(input[4]);
    ikIn.ikPosed = Rows(control[0]);
    ikIn.ik = channels[0];
    ikIn.twistRadians =
        *In<rigExec::RigExecReal>(io, IkFkMatchTwist()) *
        rigExec::RigExecScratchAcos(-rigExec::RigExecReal(1.0)) /
        rigExec::RigExecReal(180.0);
    ikIn.poleDistance =
        (rest[4].ExtractTranslation() - rest[1].ExtractTranslation())
            .GetLength() *
        spaceFactor;
    ikIn.polePosed = Rows(control[1]);
    ikIn.hasStretch = p.stretchLimb;
    ikIn.limb = limb;
    ikIn.restUpper = restUpper;
    ikIn.restLower = restLower;
    rigExec::RigExecIkFkMatchIkResult ik;
    rigExec::RigExecIkFkMatchIk(ikIn, &ik);
    // The pole's parent once the IK control has moved: its own space switch
    // re-run with every source that rides the IK control carried by the
    // move, or its namespace parent carried the same way.
    RigExecIkFkMatchChannels pole = channels[1];
    rigExec::RigExecReal poleFrame[16];
    bool poleOk = false;
    if (ik.ok) {
        const Mat4r moved = control[0].GetInverse() * FromRows(ik.ikFrame);
        const auto composed = rigExec::ikFkMatchKernel::Compose(channels[1]);
        Mat4r parent = FromRows(composed.data()).GetInverse() * control[1];
        const auto mode = IkFkPoleMode(*In<uint32_t>(io, IkFkMatchPoleMode()));
        if (mode == IkFkPoleMode::Switch) {
            IkFkMatchState &state = *static_cast<IkFkMatchState *>(
                rigExec::RigExecBatchState(batch, k));
            SwitchInputs &inputs = state.inputs;
            if (!SwitchInputsOf(io, p.poleSwitch, IkFkSwitchPorts(), &inputs))
                return Fail(error, "IkFkMatch",
                            "the pole switch's sources do not match it");
            inputs.active = *In<rigExec::RigExecReal>(io, IkFkMatchActive());
            for (size_t k = 0;
                 k < inputs.sources.size() && k < p.poleSourceRides.Size(); ++k)
                if (p.poleSourceRides[k] && !inputs.sources[k].world)
                    inputs.sources[k].posedSpace =
                        inputs.sources[k].posedSpace * moved;
            SwitchRecord &record = state.record;
            record.filters.assign(p.poleSwitch.filters.begin(),
                                  p.poleSwitch.filters.end());
            record.twistAxis = p.poleSwitch.twistAxis;
            record.affectTranslation = p.poleSwitch.affectTranslation;
            record.affectRotation = p.poleSwitch.affectRotation;
            record.affectScale = p.poleSwitch.affectScale;
            Mat4r switched(1.0);
            if (RunSwitch(record, inputs, &switched))
                parent = switched;
        } else if (mode == IkFkPoleMode::Ride) {
            parent = parent * moved;
        }
        poleOk = rigExec::RigExecIkFkMatchPole(ik.poleTarget, Rows(parent),
                                               &pole, poleFrame);
    }
    rigExec::RigExecIkFkMatchFkInputs fkIn;
    Mat4r offsets[3];
    for (size_t i = 0; i < 3; ++i) {
        fkIn.joints[i] = Rows(input[i]);
        fkIn.fkPosed[i] = Rows(control[2 + i]);
        fkIn.fk[i] = channels[2 + i];
        offsets[i] = rest[5 + i] * rest[i].GetInverse();
        fkIn.offsets[i] = Rows(offsets[i]);
    }
    fkIn.hasStretch = p.stretchLimb;
    fkIn.upperScale = limb.upperScale;
    fkIn.lowerScale = limb.lowerScale;
    fkIn.restUpper = restUpper;
    fkIn.restLower = restLower;
    rigExec::RigExecIkFkMatchFkResult fk;
    rigExec::RigExecIkFkMatchFk(fkIn, &fk);
    if (ik.ok && poleOk && fk.ok) {
        rigExec::RigExecIkFkMatchPack(ik, pole, fk, ikValues.Data(),
                                      fkValues.Data());
        shownMask = kIkFkMatchMatched;
    }
    const auto show = [&](size_t k, const rigExec::RigExecReal *frame) {
        shown[k] = FromRows(frame);
        shownMask |= 1u << k;
    };
    const rigExec::RigExecReal weight =
        *In<rigExec::RigExecReal>(io, IkFkMatchWeight());
    switch (rigExec::RigExecIkFkMatchShownSide(
        *In<rigExec::RigExecReal>(io, IkFkMatchSwitch()), p.ikValue,
        std::isfinite(weight) ? weight : rigExec::RigExecReal(0.0))) {
    case rigExec::RigExecIkFkMatchShown::IkSide:
        if (ik.ok && poleOk) {
            show(0, ik.ikFrame);
            show(1, poleFrame);
        }
        break;
    case rigExec::RigExecIkFkMatchShown::FkSide:
        if (fk.ok)
            for (size_t i = 0; i < 3; ++i)
                show(2 + i, fk.frames[i]);
        break;
    case rigExec::RigExecIkFkMatchShown::None:
        break;
    }
    return true;
}

bool
RunIkFkMatch(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(
        batch, failed, [&](size_t k) { return IkFkMatchOne(batch, k, error); });
}

// The space match of a switched control: per space, the channels that keep
// it on Target with that space selected (RigExecSpaceMatchSolveAll).
bool
SpaceMatchOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const struct {
        SwitchSettings space;
    } p = {SwitchAt(batch, k)};
    auto &values =
        Out<RigExecArray<rigExec::RigExecReal>>(io, SpaceMatchValues());
    auto &status = Out<uint32_t>(io, SpaceMatchStatus());
    SwitchInputs trial;
    if (!SwitchInputsOf(io, p.space, SpaceSwitchPorts(), &trial))
        return Fail(error, "SpaceMatch", "its sources do not match it");
    const auto &channelValues =
        *In<RigExecArray<rigExec::RigExecReal>>(io, SpaceMatchChannels());
    if (channelValues.Size() != kMatchChannelStride)
        return Fail(error, "SpaceMatch", "needs one control's channels");
    const size_t spaces = trial.sources.size();
    values.Resize(spaces * rigExec::RigExecSpaceMatchStride);
    const SwitchRecord record = RecordOf(p.space);
    const auto compose = [&](const rigExec::RigExecReal *avars,
                             rigExec::RigExecReal active, Mat4r *composed) {
        trial.avars = FromRows(avars);
        trial.active = active;
        return rigExec::RigExecRunSpaceSwitchArithmetic<SwitchMath>(
            record, trial, composed);
    };
    switch (rigExec::RigExecSpaceMatchT<rigExec::RrMat3r, Vec3r>(
        *In<Mat4r>(io, SpaceMatchTarget()), ChannelsAt(channelValues, 0),
        spaces, compose, values.Data())) {
    case rigExec::RigExecSpaceMatchOutcome::Matched:
        status = uint32_t(rigExec::RigExecSpaceMatchStatus::Matched);
        return true;
    case rigExec::RigExecSpaceMatchOutcome::NotFinite:
        status = uint32_t(rigExec::RigExecSpaceMatchStatus::NotFinite);
        return true;
    case rigExec::RigExecSpaceMatchOutcome::Unsolved:
        break;
    }
    status = uint32_t(rigExec::RigExecSpaceMatchStatus::Unsolved);
    return true;
}

bool
RunSpaceMatch(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return SpaceMatchOne(batch, k, error);
    });
}

enum PresentField : uint32_t {
    kControlCount,
    kControls,
    kRiderCount,
    kRiders,
};

using rigExecRig::PointFrame;
using PresentMath = rigExec::RrPoseMathT<PointFrame>;

bool
CheckIkFkMatchPresent(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (ListAt<int32_t>(check.batch, kControls, check.k).Size() != 5 ||
        ListAt<int32_t>(check.batch, kRiders, check.k).Size() % 2 != 0)
        return Fail(error, "IkFkMatchPresent",
                    "needs five controls and whole rider pairs");
    return true;
}

bool
IkFkMatchPresentOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto controls = ListAt<int32_t>(batch, kControls, k);
    const auto riders = ListAt<int32_t>(batch, kRiders, k);
    const auto &entering =
        *In<RigExecArray<PointFrame>>(io, IkFkMatchPresentEntering());
    const auto &shown = *In<RigExecArray<Mat4r>>(io, IkFkMatchPresentShown());
    const uint32_t mask = *In<uint32_t>(io, IkFkMatchPresentShownMask()) & 31u;
    auto &presented =
        Out<RigExecArray<PointFrame>>(io, IkFkMatchPresentPresented());
    const size_t count = entering.Size();
    presented.Resize(count);
    for (size_t i = 0; i < count; ++i)
        presented[i] = entering[i];
    if (!mask)
        return true;
    if (shown.Size() != 5 || controls.Size() != 5)
        return Fail(error, "IkFkMatchPresent",
                    "needs five shown frames and five controls");
    const auto at = [&](int32_t index) -> PointFrame * {
        return index >= 0 && size_t(index) < count ? &presented[size_t(index)]
                                                   : nullptr;
    };
    const std::array<Vec3r, 4> identity =
        rigExec::RigExecIdentityLandmarksT<Vec3r>();
    Mat4r delta[5];
    bool deltaOk[5] = {false, false, false, false, false};
    for (size_t c = 0; c < 5; ++c) {
        PointFrame *frame = at(controls[c]);
        if (!(mask & (1u << c)) || !frame)
            continue;
        PointFrame after;
        unsigned flags = 0;
        rigExec::eval::pose_ops::FrameFromMatrix<PresentMath>(
            shown[c], &after.points, &flags);
        after.flags = flags;
        Mat4r before(1.0), afterMatrix(1.0);
        deltaOk[c] = rigExec::RigExecPointsToMatrixT<rigExecStd::Mat3r>(
                         identity, frame->points, &before) &&
                     rigExec::RigExecPointsToMatrixT<rigExecStd::Mat3r>(
                         identity, after.points, &afterMatrix);
        if (deltaOk[c])
            delta[c] = before.GetInverse() * afterMatrix;
        *frame = after;
    }
    for (size_t r = 0; r + 1 < riders.Size(); r += 2) {
        const int32_t rides = riders[r + 1];
        PointFrame *frame = at(riders[r]);
        if (!frame || rides < 0 || rides >= 5 || !deltaOk[rides])
            continue;
        Mat4r matrix(1.0);
        if (!rigExec::RigExecPointsToMatrixT<rigExecStd::Mat3r>(
                identity, frame->points, &matrix))
            continue;
        frame->flags = rigExec::RigExecMatrixLandmarksT(
                           Mat4r(matrix * delta[rides]), &frame->points)
                           ? rigExecRig::kPointFrameValid
                           : rigExecRig::kPointFrameDegenerate;
    }
    return true;
}

bool
RunIkFkMatchPresent(const RigExecOpBatch &batch, size_t *failed,
                    std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return IkFkMatchPresentOne(batch, k, error);
    });
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kIn = kRigExecPortInput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;
constexpr uint32_t kOut = kRigExecPortOutput;

const rigExec::RigExecPortDesc kIkFkPorts[] = {
    {&IkFkMatchEnabled(), &rigExecStd::BoolType(), kIn, "enabled"},
    {&IkFkMatchWeight(), &rigExecStd::RealType(), kIn, "weight"},
    {&IkFkMatchSwitch(), &rigExecStd::RealType(), kIn, "switch"},
    {&IkFkMatchStretch(), &rigExecStd::RealType(), kIn, "stretch"},
    {&IkFkMatchSoftDistance(), &rigExecStd::RealType(), kIn, "softDistance"},
    {&IkFkMatchUpperScale(), &rigExecStd::RealType(), kIn, "upperScale"},
    {&IkFkMatchLowerScale(), &rigExecStd::RealType(), kIn, "lowerScale"},
    {&IkFkMatchPin(), &rigExecStd::RealType(), kIn, "pin"},
    {&IkFkMatchTwist(), &rigExecStd::RealType(), kIn, "twist"},
    {&IkFkMatchSources(), &rigExecStd::Mat4rArray(), kIn, "sources"},
    {&IkFkMatchRests(), &rigExecStd::Mat4rArray(), kIn, "rests"},
    {&IkFkMatchChannels(), &rigExecStd::RealArray(), kIn, "channels"},
    {&IkFkMatchHasSpace(), &rigExecStd::BoolType(), kIn, "hasSpace"},
    {&IkFkMatchSpaceRest(), &rigExecStd::Mat4rType(), kIn, "spaceRest"},
    {&IkFkMatchSpacePosed(), &rigExecStd::Mat4rType(), kIn, "spacePosed"},
    {&IkFkMatchPoleMode(), &rigExecStd::UIntType(), kIn, "poleMode"},
    {&IkFkMatchPosedDefault(), &rigExecStd::Mat4rType(), kIn,
     "polePosedDefault"},
    {&IkFkMatchParentDefaultInverse(), &rigExecStd::Mat4rType(), kIn,
     "poleParentDefaultInverse"},
    {&IkFkMatchParentPosed(), &rigExecStd::Mat4rType(), kIn, "poleParentPosed"},
    {&IkFkMatchParentDefault(), &rigExecStd::Mat4rType(), kIn,
     "poleParentDefault"},
    {&IkFkMatchSwitchSpaceDefault(), &rigExecStd::Mat4rType(), kOptional,
     "poleSpaceDefault"},
    {&IkFkMatchSwitchSpacePosed(), &rigExecStd::Mat4rType(), kOptional,
     "poleSpacePosed"},
    {&IkFkMatchSourceDefaults(), &rigExecStd::Mat4rArray(), kIn,
     "poleSourceDefaults"},
    {&IkFkMatchSourcePosed(), &rigExecStd::Mat4rArray(), kIn,
     "poleSourcePosed"},
    {&IkFkMatchActive(), &rigExecStd::RealType(), kIn, "poleActive"},
    {&IkFkMatchIkValues(), &rigExecStd::RealArray(), kOut, "ikValues",
     rigExec::RigExecOutputBound::Fixed, nullptr, nullptr,
     rigExec::kRigExecInvalidIndex, 11},
    {&IkFkMatchFkValues(), &rigExecStd::RealArray(), kOut, "fkValues",
     rigExec::RigExecOutputBound::Fixed, nullptr, nullptr,
     rigExec::kRigExecInvalidIndex, 20},
    {&IkFkMatchShown(), &rigExecStd::Mat4rArray(), kOut, "shown",
     rigExec::RigExecOutputBound::Fixed, nullptr, nullptr,
     rigExec::kRigExecInvalidIndex, 5},
    {&IkFkMatchShownMask(), &rigExecStd::UIntType(), kOut, "shownMask"},
};

void
IkFkValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const IkFkMatchPayload *>(payload);
    SetSwitch(out, p.poleSwitch);
    SetList(out, kRideCount, p.poleSourceRides);
    out.Set(kIkValue, p.ikValue);
    out.Set(kScaleCalibration, p.scaleCalibration);
    out.Set(kUpperLengthOffset, p.upperLengthOffset);
    out.Set(kLowerLengthOffset, p.lowerLengthOffset);
    SetFlag(out, kStretchLimb, p.stretchLimb);
}

void
SpaceValues(const void *payload, RigExecFieldValues &out)
{
    SetSwitch(out, static_cast<const SpaceMatchPayload *>(payload)->space);
}

const rigExec::RigExecFieldDesc kIkFkFields[] = {
    Count("filterCount"),
    Items("filters", rigExecStd::IntType(), kFilterCount),
    Value("twistAxis", rigExecStd::Vec3rType()),
    Fixed(Flag("affectTranslation"), 3),
    Fixed(Flag("affectRotation"), 3),
    Fixed(Flag("affectScale"), 3),
    Flag("hasCarry"),
    Count("worldCount"),
    Items("world", rigExecStd::BoolType(), kWorldCount),
    Count("rideCount"),
    Items("poleSourceRides", rigExecStd::BoolType(), kRideCount),
    Value("ikValue", rigExecStd::RealType()),
    Value("scaleCalibration", rigExecStd::RealType()),
    Value("upperLengthOffset", rigExecStd::RealType()),
    Value("lowerLengthOffset", rigExecStd::RealType()),
    Flag("stretchLimb"),
};

/// SpaceMatch saves the space switch alone: the first fields above.
constexpr size_t kSpaceFieldCount = kRideCount;

constexpr rigExec::RigExecSchemaInfo kIkFkSchema = authoring::HandAuthored(
    rigExec::SchemaTypeName::RigExecIkFkMatchConstraint);
constexpr rigExec::RigExecSchemaInfo kSpaceSchema =
    authoring::HandAuthored(rigExec::SchemaTypeName::RigExecSpaceSwitch);
const rigExec::RigExecPropertyInfo kSpaceTarget =
    authoring::Relationship(rigExec::SchemaAttrText::rigExecTarget);

const rigExec::RigExecOpDesc kIkFk = [] {
    rigExec::RigExecOpDesc op;
    op.nameSpace = "rig";
    op.name = "IkFkMatch";
    op.schema = &kIkFkSchema;
    op.ports = kIkFkPorts;
    op.portCount = std::size(kIkFkPorts);
    op.runBatch = &RunIkFkMatch;
    op.validate = &CheckIkFkMatch;
    op.state = opIo::StateOf<IkFkMatchState>();
    op.capabilities = rigExec::kRigExecOpBakeable;
    op.payloadFields = kIkFkFields;
    op.payloadFieldCount = std::size(kIkFkFields);
    op.payloadVersion = 1;
    op.payloadValues = &IkFkValues;
    return op;
}();

const rigExec::RigExecPortDesc kSpacePorts[] = {
    authoring::Authored(
        {&SpaceMatchTarget(), &rigExecStd::Mat4rType(), kIn, "target"},
        kSpaceTarget),
    {&SpaceMatchChannels(), &rigExecStd::RealArray(), kIn, "channels"},
    {&SpaceMatchPosedDefault(), &rigExecStd::Mat4rType(), kIn, "posedDefault"},
    {&SpaceMatchParentDefaultInverse(), &rigExecStd::Mat4rType(), kIn,
     "parentDefaultInverse"},
    {&SpaceMatchParentPosed(), &rigExecStd::Mat4rType(), kIn, "parentPosed"},
    {&SpaceMatchParentDefault(), &rigExecStd::Mat4rType(), kIn,
     "parentDefault"},
    {&SpaceMatchSpaceDefault(), &rigExecStd::Mat4rType(), kOptional,
     "spaceDefault"},
    {&SpaceMatchSpacePosed(), &rigExecStd::Mat4rType(), kOptional,
     "spacePosed"},
    {&SpaceMatchSourceDefaults(), &rigExecStd::Mat4rArray(), kIn,
     "sourceDefaults"},
    {&SpaceMatchSourcePosed(), &rigExecStd::Mat4rArray(), kIn, "sourcePosed"},
    {&SpaceMatchValues(), &rigExecStd::RealArray(), kOut, "values",
     rigExec::RigExecOutputBound::Input, &SpaceMatchSourceDefaults(), nullptr,
     rigExec::kRigExecInvalidIndex, rigExec::RigExecSpaceMatchStride},
    {&SpaceMatchStatus(), &rigExecStd::UIntType(), kOut, "status"},
};

const rigExec::RigExecOpDesc kSpace = [] {
    rigExec::RigExecOpDesc op;
    op.nameSpace = "rig";
    op.name = "SpaceMatch";
    op.schema = &kSpaceSchema;
    op.ports = kSpacePorts;
    op.portCount = std::size(kSpacePorts);
    op.runBatch = &RunSpaceMatch;
    op.validate = &CheckSpaceMatch;
    op.capabilities = rigExec::kRigExecOpBakeable;
    op.payloadFields = kIkFkFields;
    op.payloadFieldCount = kSpaceFieldCount;
    op.payloadVersion = 1;
    op.payloadValues = &SpaceValues;
    return op;
}();

const rigExec::RigExecPortDesc kPresentPorts[] = {
    {&IkFkMatchPresentEntering(), &rigExecRig::PointFrameList(), kIn,
     "entering"},
    {&IkFkMatchPresentShown(), &rigExecStd::Mat4rArray(), kIn, "shown"},
    {&IkFkMatchPresentShownMask(), &rigExecStd::UIntType(), kIn, "shownMask"},
    {&IkFkMatchPresentPresented(), &rigExecRig::PointFrameList(), kOut,
     "presented", rigExec::RigExecOutputBound::Input,
     &IkFkMatchPresentEntering()},
};

void
PresentValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const IkFkMatchPresentPayload *>(payload);
    SetList(out, kControlCount, p.controls);
    SetList(out, kRiderCount, p.riders);
}

const rigExec::RigExecFieldDesc kPresentFields[] = {
    Count("controlCount"),
    Items("controls", rigExecStd::IntType(), kControlCount),
    Count("riderCount"),
    Items("riders", rigExecStd::IntType(), kRiderCount),
};

const rigExec::RigExecOpDesc kPresent = [] {
    rigExec::RigExecOpDesc op;
    op.nameSpace = "rig";
    op.name = "IkFkMatchPresent";
    op.schema = &internalOps::kIkFkMatchPresent;
    op.ports = kPresentPorts;
    op.portCount = std::size(kPresentPorts);
    op.runBatch = &RunIkFkMatchPresent;
    op.validate = &CheckIkFkMatchPresent;
    op.capabilities = rigExec::kRigExecOpBakeable;
    op.payloadFields = kPresentFields;
    op.payloadFieldCount = std::size(kPresentFields);
    op.payloadVersion = 1;
    op.payloadValues = &PresentValues;
    return op;
}();

} // namespace

void
RegisterMatchOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(IkFkMatch(), kIkFk);
    registrar.Add(SpaceMatch(), kSpace);
    registrar.Add(IkFkMatchPresent(), kPresent);
}

} // namespace rigExecOps
