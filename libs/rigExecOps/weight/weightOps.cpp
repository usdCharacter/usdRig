#include "rigExecOps/weight/weightOps.h"

#include "rigExecOps/authoring.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/internalOps.h"
#include "rigExecOps/opIo.h"
#include "rigExecEvalCore/weights.h"
#include "rigExecMath/epsilons.h"
#include "rigExecMath/real.h"
#include "rigExecMath/spatialAccel.h"
#include "rigExecMath/weightFieldKernel.h"
#include "rigExecRigTypes/rigTypes.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecSchema/schemaNames.h"
#include "rigExecMath/realConvert.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <memory>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(SphereWeight)
RIGEXEC_DEFINE_OP_HANDLE(PlaneWeight)
RIGEXEC_DEFINE_OP_HANDLE(CurveWeight)
RIGEXEC_DEFINE_OP_HANDLE(CombineWeights)
RIGEXEC_DEFINE_OP_HANDLE(VolumePlacement)
RIGEXEC_DEFINE_PORT_HANDLE(VolumePlacementFrame)
RIGEXEC_DEFINE_PORT_HANDLE(VolumePlacementOut)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightsInputs)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightsTargetCount)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightsStrength)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightsInvert)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightsOut)
RIGEXEC_DEFINE_OP_HANDLE(StaticWeights)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightsValues)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightsIndices)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightsDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightsOut)
RIGEXEC_DEFINE_OP_HANDLE(DynamicWeights)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightsBase)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightsDriver)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightsScale)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightsBias)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightsOut)
RIGEXEC_DEFINE_OP_HANDLE(VolumeWeights)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsFrame)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsPoints)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsSamples)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsCurve)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsStrength)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsInvert)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsFalloffMin)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsFalloffMax)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsFalloffSamples)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsScale)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsPositiveScale)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsNegativeScale)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsExtentU)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsExtentV)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeWeightsOut)
RIGEXEC_DEFINE_OP_HANDLE(StaticWeightField)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightFieldValues)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightFieldIndices)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightFieldDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightFieldTargetCount)
RIGEXEC_DEFINE_PORT_HANDLE(StaticWeightFieldOut)
RIGEXEC_DEFINE_OP_HANDLE(DynamicWeightField)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldBase)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldDriver)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldScale)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldBias)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldTargetCount)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldOut)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldIndices)
RIGEXEC_DEFINE_PORT_HANDLE(DynamicWeightFieldBaseIndices)
RIGEXEC_DEFINE_OP_HANDLE(CombineWeightFields)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightFieldsInputs)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightFieldsTargetCount)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightFieldsStrength)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightFieldsInvert)
RIGEXEC_DEFINE_PORT_HANDLE(CombineWeightFieldsOut)

#define RIGEXEC_DEFINE_WEIGHT_FIELD_PORTS(Op)                                  \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##Points)                                     \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##Placement)                                  \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##Strength)                                   \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##Invert)                                     \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##FalloffMin)                                 \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##FalloffMax)                                 \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##FalloffSamples)                             \
    RIGEXEC_DEFINE_PORT_HANDLE(Op##Out)

RIGEXEC_DEFINE_WEIGHT_FIELD_PORTS(SphereWeight)
RIGEXEC_DEFINE_PORT_HANDLE(SphereWeightScale)
RIGEXEC_DEFINE_PORT_HANDLE(SphereWeightPositiveScale)
RIGEXEC_DEFINE_PORT_HANDLE(SphereWeightNegativeScale)

RIGEXEC_DEFINE_WEIGHT_FIELD_PORTS(PlaneWeight)
RIGEXEC_DEFINE_PORT_HANDLE(PlaneWeightExtentU)
RIGEXEC_DEFINE_PORT_HANDLE(PlaneWeightExtentV)
RIGEXEC_DEFINE_PORT_HANDLE(PlaneWeightAxis)
RIGEXEC_DEFINE_PORT_HANDLE(PlaneWeightBounded)

RIGEXEC_DEFINE_WEIGHT_FIELD_PORTS(CurveWeight)
RIGEXEC_DEFINE_PORT_HANDLE(CurveWeightScale)
RIGEXEC_DEFINE_PORT_HANDLE(CurveWeightCurve)

#undef RIGEXEC_DEFINE_WEIGHT_FIELD_PORTS

namespace {

using rigExec::RigExecOpBatch;
using rigExec::RigExecOpIo;
using rigExec::RigExecPortHandle;
using rigExecStd::Mat4r;
using rigExecStd::Vec3f;
using rigExecStd::Vec3r;
using Weights = rigExecStd::RigExecArray<float>;
using namespace opIo;
using namespace fieldIo;

/// The weight field payload's declared fields, in saved order.
enum WeightField : uint32_t {
    kFalloffCount,
    kFalloffCurve,
    kClamp,
    kPlaneAxis,
    kPlaneBounded,
};
/// CombineWeights'.
enum CombineField : uint32_t { kMode, kInputs, kCombineClamp };

/// One instance's WeightFieldPayload, its falloff curve read in place.
struct WeightFieldSettings {
    rigExec::RigExecFieldView<const float> falloffCurve;
    bool clamp = false;
    WeightFieldAxis planeAxis = kWeightFieldAxisFallback;
    bool planeBounded = false;
};

WeightFieldSettings
SettingsAt(const RigExecOpBatch &batch, size_t k)
{
    WeightFieldSettings p;
    p.falloffCurve = ListAt<float>(batch, kFalloffCurve, k);
    p.clamp = FlagAt(batch, kClamp, k);
    p.planeAxis = EnumAt<WeightFieldAxis>(batch, kPlaneAxis, k);
    p.planeBounded = FlagAt(batch, kPlaneBounded, k);
    return p;
}

/// One op's shared ports.
struct FieldPorts {
    const RigExecPortHandle &points, &placement, &strength, &invert,
        &falloffMin, &falloffMax, &falloffSamples, &out;
};

#define RIGEXEC_FIELD_PORTS(Op)                                                \
    FieldPorts                                                                 \
    {                                                                          \
        Op##Points(), Op##Placement(), Op##Strength(), Op##Invert(),           \
            Op##FalloffMin(), Op##FalloffMax(), Op##FalloffSamples(),          \
            Op##Out()                                                          \
    }

/// What every field reads before its kernel.
struct Field {
    const Points *points = nullptr;
    Mat4r worldToLocal;
    rigExec::RigExecFalloffKernelParams falloff;
};

bool
BeginField(const WeightFieldSettings &p, const RigExecOpIo &io,
           const FieldPorts &ports, const char *op, std::string *error,
           Field *field)
{
    field->points = In<Points>(io, ports.points);
    const Mat4r rigid = In<Mat4r>(io, ports.placement)->RemoveScaleShear();
    const rigExec::RigExecReal det =
        rigExec::RigExecToReal(rigid.GetDeterminant());
    if (!std::isfinite(det) ||
        std::abs(det) < rigExec::kRigExecWeightFrameSingularDeterminant)
        return Fail(error, op, "degenerate placement");
    field->worldToLocal = rigid.GetInverse();
    auto &f = field->falloff;
    f.falloffMin = InOr(io, ports.falloffMin, 0.0f);
    f.falloffMax = InOr(io, ports.falloffMax, 1.0f);
    f.invert = InOr(io, ports.invert, 0.0f);
    f.strength = InOr(io, ports.strength, 1.0f);
    const Weights *samples = In<Weights>(io, ports.falloffSamples);
    f.curve = samples ? samples->Data() : p.falloffCurve.data;
    f.curveCount = samples ? samples->Size() : p.falloffCurve.Size();
    Out<Weights>(io, ports.out).Resize(field->points->Size());
    return true;
}

bool
Positive(const Vec3f &v)
{
    for (size_t a = 0; a < 3; ++a)
        if (!std::isfinite(v[a]) || v[a] <= 0.0f)
            return false;
    return true;
}

/// worldToLocal followed by 1 / \p scale per axis.
bool
ApplyScale(const RigExecOpIo &io, const RigExecPortHandle &port, const char *op,
           std::string *error, Mat4r *worldToLocal)
{
    const Vec3f scale = InOr(io, port, Vec3f(1.0f));
    if (!Positive(scale))
        return Fail(error, op, "scale must be finite and positive");
    Mat4r divide(rigExec::RigExecReal(1.0));
    divide.Set(rigExec::RigExecReal(1.0) / rigExec::RigExecReal(scale[0]),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(1.0) / rigExec::RigExecReal(scale[1]),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(1.0) / rigExec::RigExecReal(scale[2]),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(0.0), rigExec::RigExecReal(0.0),
               rigExec::RigExecReal(1.0));
    *worldToLocal = *worldToLocal * divide;
    return true;
}

bool
FinishField(const WeightFieldSettings &p, const RigExecOpIo &io,
            const FieldPorts &ports, const char *op, std::string *error)
{
    for (float &w : Out<Weights>(io, ports.out))
        if (!rigExec::RigExecApplyWeightRangeKernel(p.clamp, &w))
            return Fail(error, op,
                        p.clamp ? "non-finite weight" : "weight out of range");
    return true;
}

bool
SphereWeightOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const WeightFieldSettings p = SettingsAt(batch, k);
    const FieldPorts ports = RIGEXEC_FIELD_PORTS(SphereWeight);
    Field f;
    if (!BeginField(p, io, ports, "SphereWeight", error, &f) ||
        !ApplyScale(io, SphereWeightScale(), "SphereWeight", error,
                    &f.worldToLocal))
        return false;
    const Vec3f positive = InOr(io, SphereWeightPositiveScale(), Vec3f(1.0f));
    const Vec3f negative = InOr(io, SphereWeightNegativeScale(), Vec3f(1.0f));
    if (!Positive(positive) || !Positive(negative))
        return Fail(error, "SphereWeight",
                    "signed scales must be finite and positive");
    rigExec::RigExecSphereWeightFieldKernel<Vec3f, Vec3r>(
        f.points->Data(), 0, f.points->Size(), f.worldToLocal, f.falloff,
        positive, negative, Out<Weights>(io, ports.out).Data());
    return FinishField(p, io, ports, "SphereWeight", error);
}

bool
RunSphereWeight(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return SphereWeightOne(batch, k, error);
    });
}

bool
PlaneWeightOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const WeightFieldSettings p = SettingsAt(batch, k);
    const FieldPorts ports = RIGEXEC_FIELD_PORTS(PlaneWeight);
    Field f;
    if (!BeginField(p, io, ports, "PlaneWeight", error, &f))
        return false;
    const uint32_t axis = InOr(io, PlaneWeightAxis(), uint32_t(p.planeAxis));
    const bool bounded =
        InOr(io, PlaneWeightBounded(), uint32_t(p.planeBounded)) != 0;
    if (axis > uint32_t(WeightFieldAxis::Z))
        return Fail(error, "PlaneWeight", "unknown axis");
    const float extentU = InOr(io, PlaneWeightExtentU(), 1.0f);
    const float extentV = InOr(io, PlaneWeightExtentV(), 1.0f);
    if (bounded)
        for (float extent : {extentU, extentV})
            if (!std::isfinite(extent) || extent <= 0.0f)
                return Fail(error, "PlaneWeight",
                            "extents must be finite and positive");
    rigExec::RigExecPlaneWeightFieldKernel<Vec3f, Vec3r>(
        f.points->Data(), 0, f.points->Size(), f.worldToLocal, int(axis),
        f.falloff, bounded, extentU, extentV,
        Out<Weights>(io, ports.out).Data());
    return FinishField(p, io, ports, "PlaneWeight", error);
}

bool
RunPlaneWeight(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return PlaneWeightOne(batch, k, error);
    });
}

/// Op state: the curve carried into local space and its segment BVH.
struct CurveState {
    std::vector<Vec3f> local;
    rigExec::RigExecSegmentBvhCache<Vec3f> bvh;
};

bool
CurveWeightOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const WeightFieldSettings p = SettingsAt(batch, k);
    const FieldPorts ports = RIGEXEC_FIELD_PORTS(CurveWeight);
    Field f;
    if (!BeginField(p, io, ports, "CurveWeight", error, &f) ||
        !ApplyScale(io, CurveWeightScale(), "CurveWeight", error,
                    &f.worldToLocal))
        return false;
    const Points &curve = *In<Points>(io, CurveWeightCurve());
    if (curve.Size() == 0)
        return Fail(error, "CurveWeight", "needs a curve");
    auto &s = *static_cast<CurveState *>(rigExec::RigExecBatchState(batch, k));
    std::vector<Vec3f> &local = s.local;
    local.resize(curve.Size());
    for (size_t k = 0; k < curve.Size(); ++k)
        local[k] = rigExec::RigExecWeightToLocal<Vec3f, Vec3r>(f.worldToLocal,
                                                               curve[k]);
    float *const out = Out<Weights>(io, ports.out).Data();
    const size_t count = f.points->Size();
    // The same nearest segment as the scan, found faster on long curves.
    if (local.size() - 1 >= rigExec::kRigExecBvhMinSegments &&
        count >= rigExec::kRigExecBvhMinQueries &&
        s.bvh.Update(local.data(), local.size())) {
        const rigExec::RigExecSegmentBvh<Vec3f> &bvh = s.bvh.bvh;
        rigExec::RigExecCurveWeightFieldKernel<Vec3f, Vec3r>(
            f.points->Data(), 0, count, f.worldToLocal, f.falloff,
            [&](const Vec3f &q) {
                return bvh.QueryNearest(
                    q, local.data(),
                    [](const Vec3f &x, const Vec3f &a, const Vec3f &b) {
                        return rigExec::RigExecSegmentDistanceKernel(x, a, b);
                    });
            },
            out);
    } else {
        rigExec::RigExecCurveWeightFieldKernel<Vec3f, Vec3r>(
            f.points->Data(), 0, count, f.worldToLocal, f.falloff,
            [&](const Vec3f &q) {
                return rigExec::RigExecCurveDistanceKernel(q, local.data(),
                                                           local.size());
            },
            out);
    }
    return FinishField(p, io, ports, "CurveWeight", error);
}

bool
RunCurveWeight(const RigExecOpBatch &batch, size_t *failed, std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return CurveWeightOne(batch, k, error);
    });
}

using rigExecRig::PointWeights;
using WeightList = InList<PointWeights>;

static_assert(int(WeightCombineMode::Overlay) ==
                      int(rigExec::RigExecWeightCombine::Overlay) &&
                  int(rigExecRig::WeightRepresentation::Sparse) ==
                      rigExec::kRigExecWeightSparse &&
                  int(rigExecRig::WeightRepresentation::Dense) ==
                      rigExec::kRigExecWeightDense,
              "weight codes follow rigExecMath");

/// \p w read in place.
rigExec::RigExecWeightPacketView
ViewOf(const PointWeights &w)
{
    rigExec::RigExecWeightPacketView view;
    view.valid = w.valid != 0;
    view.representation = int(w.representation);
    view.defaultWeight = w.defaultWeight;
    view.values = w.values.Data();
    view.valueCount = w.values.Size();
    view.indices = w.indices.Data();
    view.indexCount = w.indices.Size();
    return view;
}

/// Writes \p built to \p out as a valid packet.
void
WritePacket(const rigExec::RigExecWeightPacketBuild &built,
            rigExecRig::WeightRepresentation representation, bool clamp,
            PointWeights *out)
{
    out->values.Resize(built.values.size());
    if (!built.values.empty())
        std::memcpy(out->values.Data(), built.values.data(),
                    built.values.size() * sizeof(float));
    out->indices.Resize(built.indices.size());
    if (!built.indices.empty())
        std::memcpy(out->indices.Data(), built.indices.data(),
                    built.indices.size() * sizeof(int32_t));
    out->defaultWeight = built.defaultWeight;
    out->representation = uint32_t(representation);
    out->rangePolicy = uint32_t(clamp ? rigExecRig::WeightRange::Clamp
                                      : rigExecRig::WeightRange::Strict);
    out->valid = 1;
}

/// Op state: the combine fold's scratch and packet.
struct CombineState {
    std::vector<float> combineField;
    std::vector<rigExec::RigExecWeightPacketView> views;
    rigExec::RigExecWeightPacketBuild built;
};

void
WriteDense(const std::vector<float> &values, const CombineWeightsPayload &p,
           bool valid, PointWeights *out)
{
    out->values.Resize(values.size());
    if (!values.empty())
        std::memcpy(out->values.Data(), values.data(),
                    values.size() * sizeof(float));
    out->indices.Resize(0);
    out->defaultWeight = 0.0f;
    out->representation = uint32_t(rigExecRig::WeightRepresentation::Dense);
    out->rangePolicy = uint32_t(p.clamp ? rigExecRig::WeightRange::Clamp
                                        : rigExecRig::WeightRange::Strict);
    out->valid = valid ? 1 : 0;
}

bool
CombineWeightsOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    CombineWeightsPayload p;
    p.mode = EnumAt<WeightCombineMode>(batch, kMode, k);
    p.inputs = EnumAt<WeightCombineInputs>(batch, kInputs, k);
    p.clamp = FlagAt(batch, kCombineClamp, k);
    auto &s =
        *static_cast<CombineState *>(rigExec::RigExecBatchState(batch, k));
    const WeightList inputs(io, CombineWeightsInputs());
    const size_t targetCount =
        size_t(InOr(io, CombineWeightsTargetCount(), uint32_t(0)));
    const float strength = InOr(io, CombineWeightsStrength(), 1.0f);
    const float invert = InOr(io, CombineWeightsInvert(), 0.0f);
    PointWeights &out = Out<PointWeights>(io, CombineWeightsOut());

    if (p.inputs == WeightCombineInputs::Fields) {
        std::vector<float> &folded = s.combineField;
        if (!rigExec::RigExecCombineWeightFieldsStreamed(
                rigExec::RigExecWeightCombine(p.mode), inputs.Size(),
                targetCount,
                [&](size_t k, const float **data, size_t *size) {
                    const PointWeights &w = inputs[k];
                    if (!w.valid ||
                        w.representation !=
                            uint32_t(rigExecRig::WeightRepresentation::Dense))
                        return false;
                    *data = w.values.Data();
                    *size = w.values.Size();
                    return true;
                },
                &folded))
            return Fail(error, "CombineWeights",
                        "inputs disagree on element count");
        for (float &w : folded)
            w = (w + (1.0f - 2.0f * w) * invert) * strength;
        WriteDense(folded, p, true, &out);
        return true;
    }

    std::vector<rigExec::RigExecWeightPacketView> &views = s.views;
    views.resize(inputs.Size());
    for (size_t i = 0; i < inputs.Size(); ++i)
        views[i] = ViewOf(inputs[i]);
    if (const char *why = rigExec::RigExecCombineWeightPacketKernel(
            rigExec::RigExecWeightCombine(p.mode), p.clamp, strength, invert,
            views.size(),
            [&](size_t i) -> const rigExec::RigExecWeightPacketView & {
                return views[i];
            },
            targetCount, &s.combineField, &s.built))
        return Fail(error, "CombineWeights", why);
    WritePacket(s.built, rigExecRig::WeightRepresentation::Dense, p.clamp,
                &out);
    return true;
}

bool
CheckCurveWeight(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (CheckElements(check, CurveWeightCurve()) == 0)
        return Fail(error, "CurveWeight", "needs a curve");
    return true;
}

bool
CheckCombineWeights(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (EnumAt<WeightCombineInputs>(check.batch, kInputs, check.k) ==
            WeightCombineInputs::Packets &&
        CheckElements(check, CombineWeightsInputs()) == 0 &&
        !Fed(check, CombineWeightsTargetCount()))
        return Fail(error, "CombineWeights",
                    "needs an input or a target count for its element count");
    return true;
}

bool
RunCombineWeights(const RigExecOpBatch &batch, size_t *failed,
                  std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return CombineWeightsOne(batch, k, error);
    });
}

bool
RunVolumePlacement(const RigExecOpBatch &batch, size_t *failed,
                   std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
        const rigExecRig::PointFrame &frame =
            *In<rigExecRig::PointFrame>(io, VolumePlacementFrame());
        const auto placed = rigExec::RigExecVolumePlacement(
            frame.points, (frame.flags & rigExecRig::kPointFrameValid) != 0,
            (frame.flags & rigExecRig::kPointFrameDegenerate) != 0,
            [](const rigExecRig::PointLandmarks &rest,
               const rigExecRig::PointLandmarks &pose, Mat4r *matrix) {
                return rigExec::RrDualQuatPointsToMatrix(rest, pose, matrix);
            },
            &Out<Mat4r>(io, VolumePlacementOut()));
        if (placed == rigExec::RigExecVolumePlacementResult::NotFinite)
            return Fail(error, "VolumePlacement",
                        "a landmark of the volume's frame is not finite");
        return true;
    });
}

/// Op state: a painted packet's sort memo and packet.
struct StaticState {
    rigExec::RigExecStaticWeightScratch scratch;
    rigExec::RigExecWeightPacketBuild built;
};

/// A weight packet op's declared fields, in saved order.
enum PacketField : uint32_t { kRepresentation, kPacketClamp };

bool
StaticWeightsOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto representation =
        EnumAt<rigExecRig::WeightRepresentation>(batch, kRepresentation, k);
    const bool clamp = FlagAt(batch, kPacketClamp, k);
    auto &s = *static_cast<StaticState *>(rigExec::RigExecBatchState(batch, k));
    const Weights &values = *In<Weights>(io, StaticWeightsValues());
    const auto *indices =
        In<rigExecStd::RigExecArray<int32_t>>(io, StaticWeightsIndices());
    if (const char *why = rigExec::RigExecStaticWeightPacketKernel(
            int(representation), clamp,
            InOr(io, StaticWeightsDefaultWeight(), 0.0f), values.Data(),
            values.Size(), indices ? indices->Data() : nullptr,
            indices ? indices->Size() : 0, &s.scratch, &s.built))
        return Fail(error, "StaticWeights", why);
    WritePacket(s.built, representation, clamp,
                &Out<PointWeights>(io, StaticWeightsOut()));
    return true;
}

bool
RunStaticWeights(const RigExecOpBatch &batch, size_t *failed,
                 std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return StaticWeightsOne(batch, k, error);
    });
}

bool
DynamicWeightsOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto representation =
        EnumAt<rigExecRig::WeightRepresentation>(batch, kRepresentation, k);
    const bool clamp = FlagAt(batch, kPacketClamp, k);
    auto &built = *static_cast<rigExec::RigExecWeightPacketBuild *>(
        rigExec::RigExecBatchState(batch, k));
    const PointWeights *base = In<PointWeights>(io, DynamicWeightsBase());
    const rigExec::RigExecWeightPacketView view =
        base ? ViewOf(*base) : rigExec::RigExecWeightPacketView();
    if (const char *why = rigExec::RigExecDynamicWeightPacketKernel(
            int(representation), clamp, InOr(io, DynamicWeightsDriver(), 1.0f),
            InOr(io, DynamicWeightsScale(), 1.0f),
            InOr(io, DynamicWeightsBias(), 0.0f), base ? &view : nullptr,
            &built))
        return Fail(error, "DynamicWeights", why);
    WritePacket(built, representation, clamp,
                &Out<PointWeights>(io, DynamicWeightsOut()));
    return true;
}

bool
RunDynamicWeights(const RigExecOpBatch &batch, size_t *failed,
                  std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return DynamicWeightsOne(batch, k, error);
    });
}

/// The vector and matrix types rigExecEvalCore's field bodies run over.
struct VolumeMath {
    using Vec3f = rigExecStd::Vec3f;
    using Vec3r = rigExecStd::Vec3r;
    using Mat4 = rigExecStd::Mat4r;
    static Vec3r ToDouble(const Vec3f &p)
    {
        return {p[0], p[1], p[2]};
    }
    static Vec3f ToFloat(const Vec3r &p)
    {
        return {float(p[0]), float(p[1]), float(p[2])};
    }
    static float Dot(const Vec3f &a, const Vec3f &b)
    {
        return rigExec::RrDot(a, b);
    }
};

/// VolumeWeights' declared fields, in saved order.
enum VolumeField : uint32_t {
    kShape,
    kVolumeClamp,
    kVolumePlaneAxis,
    kVolumePlaneBounded
};

/// Op state: the field, and a curve carried into local space.
struct VolumeState {
    std::vector<float> weights;
    std::vector<Vec3f> localCurve;
    rigExec::RigExecSegmentBvhCache<Vec3f> curveBvh;
};

bool
VolumeWeightsOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    namespace detail = rigExec::eval::weights_detail;
    using View = rigExec::eval::WeightPointViewT<VolumeMath>;
    const char *const op = "VolumeWeights";
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto shape = EnumAt<VolumeWeightShape>(batch, kShape, k);
    const bool clamp = FlagAt(batch, kVolumeClamp, k);
    auto &s = *static_cast<VolumeState *>(rigExec::RigExecBatchState(batch, k));
    const rigExecRig::PointFrame &frame =
        *In<rigExecRig::PointFrame>(io, VolumeWeightsFrame());
    Mat4r worldToLocal;
    if (!rigExec::RigExecRigidWorldToLocalKernel(
            frame.points, (frame.flags & rigExecRig::kPointFrameValid) != 0,
            (frame.flags & rigExecRig::kPointFrameDegenerate) != 0,
            [](const rigExecRig::PointLandmarks &rest,
               const rigExecRig::PointLandmarks &pose, Mat4r *matrix) {
                return rigExec::RrDualQuatPointsToMatrix(rest, pose, matrix);
            },
            [](const Mat4r &m) { return m.RemoveScaleShear(); }, &worldToLocal))
        return Fail(error, op,
                    "the volume's frame does not place it: it is not valid, "
                    "is degenerate or is not invertible");
    const Vec3f scale = InOr(io, VolumeWeightsScale(), Vec3f(1.0f));
    if (shape != VolumeWeightShape::Plane && !Positive(scale))
        return Fail(error, op, "scale must be finite and positive");
    const Points &target = *In<Points>(io, VolumeWeightsPoints());
    const Points *samples = In<Points>(io, VolumeWeightsSamples());
    const size_t sampled = samples ? samples->Size() : 0;
    if (!target.Size())
        return Fail(error, op, "the target has no points");
    if (sampled && sampled != target.Size())
        return Fail(error, op, "sampled point count does not match the target");
    const View points = sampled ? View{samples->Data(), sampled}
                                : View{target.Data(), target.Size()};
    rigExec::eval::WeightFalloffFacts params;
    params.falloffMin = InOr(io, VolumeWeightsFalloffMin(), 0.0f);
    params.falloffMax = InOr(io, VolumeWeightsFalloffMax(), 1.0f);
    params.invert = InOr(io, VolumeWeightsInvert(), 0.0f);
    params.strength = InOr(io, VolumeWeightsStrength(), 1.0f);
    if (const Weights *curve = In<Weights>(io, VolumeWeightsFalloffSamples())) {
        params.curve = curve->Data();
        params.curveCount = curve->Size();
    }
    if (shape == VolumeWeightShape::Plane) {
        const auto axis = EnumAt<WeightFieldAxis>(batch, kVolumePlaneAxis, k);
        const bool bounded = FlagAt(batch, kVolumePlaneBounded, k);
        const float extentU = InOr(io, VolumeWeightsExtentU(), 1.0f);
        const float extentV = InOr(io, VolumeWeightsExtentV(), 1.0f);
        if (bounded)
            for (float extent : {extentU, extentV})
                if (!std::isfinite(extent) || extent <= 0.0f)
                    return Fail(error, op,
                                "extents must be finite and positive");
        detail::PlaneWeightField<VolumeMath>(
            points, worldToLocal, int(axis), params, &s.weights,
            bounded ? extentU : 1.0f, bounded ? extentV : 1.0f, bounded,
            nullptr);
    } else if (shape == VolumeWeightShape::Sphere) {
        const Vec3f positive =
            InOr(io, VolumeWeightsPositiveScale(), Vec3f(1.0f));
        const Vec3f negative =
            InOr(io, VolumeWeightsNegativeScale(), Vec3f(1.0f));
        if (!Positive(positive) || !Positive(negative))
            return Fail(error, op, "signed scales must be finite and positive");
        detail::SphereWeightField<VolumeMath>(
            points, detail::ApplyAxisScales<VolumeMath>(worldToLocal, scale),
            params, &s.weights, positive, negative, nullptr);
    } else {
        const Points *curve = In<Points>(io, VolumeWeightsCurve());
        if (!curve || !curve->Size())
            return Fail(error, op, "needs a curve");
        detail::CurveWeightField<VolumeMath>(
            points, View{curve->Data(), curve->Size()},
            detail::ApplyAxisScales<VolumeMath>(worldToLocal, scale), params,
            &s.weights, &s.localCurve, nullptr, &s.curveBvh);
    }
    for (float &weight : s.weights)
        if (!rigExec::RigExecApplyWeightRangeKernel(clamp, &weight))
            return Fail(error, op, rigExec::RigExecWeightRangeFailure(clamp));
    PointWeights &out = Out<PointWeights>(io, VolumeWeightsOut());
    out.values.Resize(s.weights.size());
    if (!s.weights.empty())
        std::memcpy(out.values.Data(), s.weights.data(),
                    s.weights.size() * sizeof(float));
    out.indices.Resize(0);
    out.defaultWeight = 0.0f;
    out.representation = uint32_t(rigExecRig::WeightRepresentation::Dense);
    out.rangePolicy = uint32_t(clamp ? rigExecRig::WeightRange::Clamp
                                     : rigExecRig::WeightRange::Strict);
    out.valid = 1;
    return true;
}

bool
RunVolumeWeights(const RigExecOpBatch &batch, size_t *failed,
                 std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return VolumeWeightsOne(batch, k, error);
    });
}

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
using rigExec::RigExecPortDesc;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

namespace names = rigExec::SchemaAttrText;
namespace values = rigExec::SchemaValueText;
namespace types = rigExec::SchemaTypeName;
using authoring::Authored;

const float kZero = 0.0f;
const float kOne = 1.0f;
const uint32_t kAxisFallback = uint32_t(kWeightFieldAxisFallback);
const uint32_t kUnbounded = 0;
const uint32_t kMultiplyMode = uint32_t(WeightCombineMode::Multiply);
const rigExecStd::RigExecArray<float> kNoFloats;
const rigExecStd::RigExecArray<int32_t> kNoInts;

const char *const kAxes[] = {values::x, values::y, values::z};
const char *const kBounds[] = {values::unbounded, values::bounded};
const char *const kCombineModes[] = {
    values::multiply, values::add,     values::subtract, values::max,
    values::min,      values::average, values::overlay};

const rigExec::RigExecPropertyInfo kValues =
    authoring::Uniform(names::rigExecValues, &kNoFloats);
const rigExec::RigExecPropertyInfo kIndices =
    authoring::Uniform(names::rigExecIndices, &kNoInts);
const rigExec::RigExecPropertyInfo kDefaultWeight =
    authoring::Uniform(names::rigExecDefaultWeight, &kZero);

const rigExec::RigExecPropertyInfo kBaseWeight =
    authoring::Relationship(names::rigExecBaseWeight);
const rigExec::RigExecPropertyInfo kDriver =
    authoring::Property(names::inputsDriver, &kOne);
const rigExec::RigExecPropertyInfo kScale =
    authoring::Property(names::inputsScale, &kOne);
const rigExec::RigExecPropertyInfo kBias =
    authoring::Property(names::inputsBias, &kZero);

const rigExec::RigExecPropertyInfo kInputWeights = authoring::Relationship(
    names::rigExecInputWeights,
    R"(Ordered weight objects to fold. Every input must resolve to the same
element count as this combine's own weightTarget; a mismatch fails the
packet rather than folding a truncated field, because a short input
would silently read as identity over its missing tail.)",
    rigExec::RigExecPropertyBinding::ConnectionList);
const rigExec::RigExecPropertyInfo kCombineMode = authoring::Tokens(
    names::rigExecCombineMode, &kMultiplyMode, kCombineModes,
    R"(multiply, add, max, min, and average are order independent. subtract and
overlay are NOT: they seed from the first input and fold the rest in
authored target order, which is where weight composition departs from
the rule that target-list permutation cannot change a result. Authors
who need a permutation-proof composition use a commutative mode.)");
const rigExec::RigExecPropertyInfo kStrength =
    authoring::Property(names::inputsStrength, &kOne);
const rigExec::RigExecPropertyInfo kInvert = authoring::Property(
    names::inputsInvert, &kZero,
    R"(Reflects the folded field about 0.5; lerped, as elsewhere.)");

const rigExec::RigExecPropertyInfo kPlaneAxisProperty = authoring::Tokens(
    names::rigExecPlaneAxis, &kAxisFallback, kAxes,
    R"(Local axis the signed distance is measured along. Y by default, matching
the planar-shape convention the control guides already use (circle and
box are drawn in the local XZ plane with normal +Y).)");
const rigExec::RigExecPropertyInfo kPlaneBoundsProperty = authoring::Tokens(
    names::rigExecPlaneBounds, &kUnbounded, kBounds,
    R"(Whether the field extends forever across the plane, or stops at the
inputs:extentU x inputs:extentV rectangle.

`unbounded` is the default because it is the behaviour a half-space
falloff wants. `bounded` zeroes the field outside the rectangle -- HARD,
with no edge ramp, so the region is exactly the drawn one. Softening the
border is composition's job: multiply the bounded plane by a sphere or a
second plane and the edge gets whatever falloff that volume has.

Structural rather than animatable: it selects which field function runs,
so it is hashed into the compiled rig digest alongside
rigExec:planeAxis. The extents themselves are ordinary per-frame floats.)");
const rigExec::RigExecPropertyInfo kExtentU = authoring::Property(
    names::inputsExtentU, &kOne,
    R"(Half-extent of the bounded rectangle along the first IN-PLANE axis, U =
(planeAxis + 1) % 3.

Separate from the falloff band on purpose, and the separation is the
whole point: falloffMin/falloffMax are distances ALONG the axis and say
where the gradient starts and stops, while the extents are the size
ACROSS it and say how far the sheet reaches. They are different
directions and different quantities. Deriving one from the other --
sizing the drawn square from the band -- makes scrubbing the falloff
appear to resize the plane, and leaves no way at all to say "this
influence ends at the edge of this patch".

The extents size the drawn guide whether or not the field is bounded, so
an unbounded plane still gets a square an artist can aim; only
rigExec:planeBounds decides whether that square is a boundary or a
label. A non-positive or non-finite extent is rejected when bounded
(there is no such rectangle), exactly as inputs:scaleX/Y/Z is on the
other shapes.)");
const rigExec::RigExecPropertyInfo kExtentV = authoring::Property(
    names::inputsExtentV, &kOne,
    R"(Half-extent along the second in-plane axis, V = (planeAxis + 2) % 3. See
inputs:extentU.

The (axis+1, axis+2) convention is shared with the guide drawing code,
so U and V mean the same pair of directions everywhere: for the default
planeAxis = y they are Z and X.)");

const rigExec::RigExecSchemaPlugInfo kStaticPlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/static_weight.png"}};
const rigExec::RigExecSchemaInfo kStaticSchema{
    types::RigExecStaticWeight,
    R"(Time-invariant constant, dense, or sparse authored weight field; every
target element resolves to an explicit value or rigExec:defaultWeight.)",
    types::RigExecWeightObject,
    rigExec::RigExecSchemaMode::Generated,
    "StaticWeight",
    kStaticPlugInfo,
    1};
const rigExec::RigExecSchemaInfo kDynamicSchema{
    types::RigExecDynamicWeight, nullptr, types::RigExecWeightObject,
    rigExec::RigExecSchemaMode::HandAuthored};
const rigExec::RigExecSchemaInfo kCombineSchema{
    types::RigExecCombineWeight, nullptr, types::RigExecWeightObject,
    rigExec::RigExecSchemaMode::HandAuthored};
const rigExec::RigExecSchemaPlugInfo kPlanePlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/plane_weight.png"}};
const rigExec::RigExecSchemaInfo kPlaneSchema{
    types::RigExecPlaneWeight,
    R"(Gradient across a plane: d is the SIGNED local coordinate along
rigExec:planeAxis.

Signed rather than absolute so a falloffMin/falloffMax pair straddling
zero authors a gradient ACROSS the plane -- the useful planar-falloff
behaviour -- rather than a band mirrored on both sides of it. An author
who wants the mirrored band places the plane at the band's centre with
falloffMin = 0, or composes two planes with `min`.

The plane is infinite by default. rigExec:planeBounds = `bounded` clips
it to the rectangle inputs:extentU x inputs:extentV, which is the
difference between "everything above this height" and "this patch of the
surface".)",
    types::RigExecVolumeWeight,
    rigExec::RigExecSchemaMode::Generated,
    "PlaneWeight",
    kPlanePlugInfo,
    1};

const rigExec::RigExecPropertyInfo kSphereScaleAxes[] = {
    authoring::Property(
        names::inputsScaleX, &kOne,
        R"(Per-axis divisor applied to the local coordinate before
the radial distance, so the iso-surfaces are ellipsoids. Three
separate floats rather than a vec3, per the Ir alignment. A
non-positive or non-finite value on any axis is rejected and the
packet is invalid, rather than silently collapsing the volume.)"),
    authoring::Property(names::inputsScaleY, &kOne),
    authoring::Property(names::inputsScaleZ, &kOne),
};
const rigExec::RigExecPropertyInfo kSpherePositiveAxes[] = {
    authoring::Property(names::inputsScaleXPos, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the positive local X half-axis."),
    authoring::Property(names::inputsScaleYPos, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the positive local Y half-axis."),
    authoring::Property(names::inputsScaleZPos, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the positive local Z half-axis."),
};
const rigExec::RigExecPropertyInfo kSphereNegativeAxes[] = {
    authoring::Property(names::inputsScaleXNeg, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the negative local X half-axis."),
    authoring::Property(names::inputsScaleYNeg, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the negative local Y half-axis."),
    authoring::Property(names::inputsScaleZNeg, &kOne,
                        "Positive, finite multiplier of the shared axis scale "
                        "on the negative local Z half-axis."),
};
const rigExec::RigExecPropertyInfo kSphereScale =
    authoring::Components(kSphereScaleAxes);
const rigExec::RigExecPropertyInfo kSpherePositiveScale =
    authoring::Components(kSpherePositiveAxes);
const rigExec::RigExecPropertyInfo kSphereNegativeScale =
    authoring::Components(kSphereNegativeAxes);

const rigExec::RigExecPropertyInfo kCurveScaleAxes[] = {
    authoring::Property(names::inputsScaleX, &kOne,
                        "Per-axis divisor making the tube elliptical; see "
                        "RigExecSphereWeight."),
    authoring::Property(names::inputsScaleY, &kOne),
    authoring::Property(names::inputsScaleZ, &kOne),
};
const rigExec::RigExecPropertyInfo kCurveScale =
    authoring::Components(kCurveScaleAxes);
const rigExec::RigExecPropertyInfo kCurveProperty = authoring::Relationship(
    names::rigExecCurve,
    R"(Exactly one native points source for the curve -- a
UsdGeomBasisCurves prim or an exact point3f[] property. Its
points are read in the same space as the weighted domain's, so
both are carried into volume-local space together.)");

const rigExec::RigExecSchemaPlugInfo kSpherePlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/sphere_weight.png"}};
const rigExec::RigExecSchemaInfo kSphereSchema{
    types::RigExecSphereWeight,
    R"(Radial falloff about the volume's placed origin:
d = |(px/sx, py/sy, pz/sz)| in rigid volume-local space, so
inputs:falloffMin/falloffMax are the inner and outer radii and
inputs:scaleX/Y/Z make the iso-surfaces ellipsoidal. The
scaleXPos/YPos/ZPos and scaleXNeg/YNeg/ZNeg inputs multiply the shared
scale on each local half-axis independently, keeping the origin fixed.)",
    types::RigExecVolumeWeight,
    rigExec::RigExecSchemaMode::Generated,
    "SphereWeight",
    kSpherePlugInfo,
    1};
const rigExec::RigExecSchemaPlugInfo kCurvePlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/curve_weight.png"}};
const rigExec::RigExecSchemaInfo kCurveSchema{
    types::RigExecCurveWeight,
    R"(Tubular falloff about a curve: d is the distance to the
nearest point on the polyline through the target curve's points,
measured in rigid volume-local space after inputs:scaleX/Y/Z.

The polyline through the control points is deliberate rather than a
basis evaluation: a weight field wants a stable, cheap, monotone
distance, and the control polygon bounds the curve it hulls, so the
field never reaches somewhere the drawn guide does not.)",
    types::RigExecVolumeWeight,
    rigExec::RigExecSchemaMode::Generated,
    "CurveWeight",
    kCurvePlugInfo,
    1};

#define RIGEXEC_FIELD_PORT_DESCS(Op)                                           \
    {&Op##Points(), &rigExecStd::Vec3fArray(), kRigExecPortInput, "points"},   \
        {&Op##Placement(), &rigExecStd::Mat4rType(), kRigExecPortInput,        \
         "placement"},                                                         \
        {&Op##Strength(), &rigExecStd::FloatType(), kOptional, "strength"},    \
        {&Op##Invert(), &rigExecStd::FloatType(), kOptional, "invert"},        \
        {&Op##FalloffMin(), &rigExecStd::FloatType(), kOptional,               \
         "falloffMin"},                                                        \
        {&Op##FalloffMax(), &rigExecStd::FloatType(), kOptional,               \
         "falloffMax"},                                                        \
        {&Op##FalloffSamples(), &rigExecStd::FloatArray(), kOptional,          \
         "falloffSamples"},                                                    \
    {                                                                          \
        &Op##Out(), &rigExecStd::FloatArray(), kRigExecPortOutput, "out",      \
            rigExec::RigExecOutputBound::Input, &Op##Points()                  \
    }

const RigExecPortDesc kSpherePorts[] = {
    RIGEXEC_FIELD_PORT_DESCS(SphereWeight),
    Authored(
        {&SphereWeightScale(), &rigExecStd::Vec3fType(), kOptional, "scale"},
        kSphereScale),
    Authored({&SphereWeightPositiveScale(), &rigExecStd::Vec3fType(), kOptional,
              "positiveScale"},
             kSpherePositiveScale),
    Authored({&SphereWeightNegativeScale(), &rigExecStd::Vec3fType(), kOptional,
              "negativeScale"},
             kSphereNegativeScale),
};
const RigExecPortDesc kPlanePorts[] = {
    RIGEXEC_FIELD_PORT_DESCS(PlaneWeight),
    Authored(
        {&PlaneWeightExtentU(), &rigExecStd::FloatType(), kOptional, "extentU"},
        kExtentU),
    Authored(
        {&PlaneWeightExtentV(), &rigExecStd::FloatType(), kOptional, "extentV"},
        kExtentV),
    Authored({&PlaneWeightAxis(), &rigExecStd::UIntType(), kOptional, "axis"},
             kPlaneAxisProperty),
    Authored(
        {&PlaneWeightBounded(), &rigExecStd::UIntType(), kOptional, "bounded"},
        kPlaneBoundsProperty),
};
const RigExecPortDesc kCurvePorts[] = {
    RIGEXEC_FIELD_PORT_DESCS(CurveWeight),
    Authored(
        {&CurveWeightScale(), &rigExecStd::Vec3fType(), kOptional, "scale"},
        kCurveScale),
    Authored({&CurveWeightCurve(), &rigExecStd::Vec3fArray(), kRigExecPortInput,
              "curve"},
             kCurveProperty),
};
#undef RIGEXEC_FIELD_PORT_DESCS

void
FieldValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const WeightFieldPayload *>(payload);
    SetList(out, kFalloffCount, p.falloffCurve);
    SetFlag(out, kClamp, p.clamp);
    SetEnum(out, kPlaneAxis, p.planeAxis);
    SetFlag(out, kPlaneBounded, p.planeBounded);
}

void
CombineValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const CombineWeightsPayload *>(payload);
    SetEnum(out, kMode, p.mode);
    SetEnum(out, kInputs, p.inputs);
    SetFlag(out, kCombineClamp, p.clamp);
}

const rigExec::RigExecFieldDesc kFieldFields[] = {
    Count("falloffCount"),
    Items("falloffCurve", rigExecStd::FloatType(), kFalloffCount),
    Flag("clamp"),
    Enum("planeAxis", WeightFieldAxis::Z),
    Flag("planeBounded"),
};

const rigExec::RigExecFieldDesc kCombineFields[] = {
    Authored(Enum("mode", WeightCombineMode::Overlay), kCombineMode),
    Enum("inputs", WeightCombineInputs::Fields),
    Flag("clamp"),
};

rigExec::RigExecOpDesc
FieldDesc(const char *name, const RigExecPortDesc *ports, size_t count,
          rigExec::RigExecOpBatchFn runBatch,
          bool (*validate)(const rigExec::RigExecOpCheck &,
                           std::string *) = nullptr)
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = name;
    d.ports = ports;
    d.portCount = count;
    d.runBatch = runBatch;
    d.validate = validate;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = kFieldFields;
    d.payloadFieldCount = std::size(kFieldFields);
    d.payloadVersion = 1;
    d.payloadValues = &FieldValues;
    return d;
}

constexpr rigExec::RigExecSchemaInfo kVolumeSchema =
    authoring::HandAuthored(types::RigExecVolumeWeight);

const rigExec::RigExecOpDesc kSphere = internalOps::WithSchema(
    FieldDesc("SphereWeight", kSpherePorts, std::size(kSpherePorts),
              &RunSphereWeight),
    kSphereSchema);
const rigExec::RigExecOpDesc kPlane =
    internalOps::WithSchema(FieldDesc("PlaneWeight", kPlanePorts,
                                      std::size(kPlanePorts), &RunPlaneWeight),
                            kPlaneSchema);
const rigExec::RigExecOpDesc kCurve = [] {
    rigExec::RigExecOpDesc d =
        FieldDesc("CurveWeight", kCurvePorts, std::size(kCurvePorts),
                  &RunCurveWeight, &CheckCurveWeight);
    d.state = opIo::StateOf<CurveState>();
    d.schema = &kCurveSchema;
    return d;
}();

const RigExecPortDesc kCombinePorts[] = {
    Authored({&CombineWeightsInputs(), &rigExecRig::PointWeightsType(),
              kOptional | rigExec::kRigExecPortArray, "inputs"},
             kInputWeights),
    {&CombineWeightsTargetCount(), &rigExecStd::UIntType(), kOptional,
     "targetCount"},
    Authored({&CombineWeightsStrength(), &rigExecStd::FloatType(), kOptional,
              "strength"},
             kStrength),
    Authored({&CombineWeightsInvert(), &rigExecStd::FloatType(), kOptional,
              "invert"},
             kInvert),
    {&CombineWeightsOut(), &rigExecRig::PointWeightsType(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::InputValue,
     &CombineWeightsTargetCount(), &CombineWeightsInputs()},
};

const rigExec::RigExecOpDesc kCombine = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "CombineWeights";
    d.schema = &kCombineSchema;
    d.ports = kCombinePorts;
    d.portCount = std::size(kCombinePorts);
    d.runBatch = &RunCombineWeights;
    d.validate = &CheckCombineWeights;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = kCombineFields;
    d.payloadFieldCount = std::size(kCombineFields);
    d.payloadVersion = 1;
    d.payloadValues = &CombineValues;
    d.state.size = sizeof(CombineState);
    d.state.align = alignof(CombineState);
    d.state.create = [](void *dst) {
        std::uninitialized_value_construct_n(static_cast<CombineState *>(dst),
                                             1);
    };
    d.state.destroy = [](void *dst) {
        std::destroy_at(static_cast<CombineState *>(dst));
    };
    return d;
}();

const RigExecPortDesc kVolumePlacementPorts[] = {
    {&VolumePlacementFrame(), &rigExecRig::PointFrameType(), kRigExecPortInput,
     "frame"},
    {&VolumePlacementOut(), &rigExecStd::Mat4rType(), kRigExecPortOutput,
     "out"},
};

const rigExec::RigExecOpDesc kVolumePlacement = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "VolumePlacement";
    d.schema = &internalOps::kVolumePlacement;
    d.ports = kVolumePlacementPorts;
    d.portCount = std::size(kVolumePlacementPorts);
    d.runBatch = &RunVolumePlacement;
    d.capabilities = rigExec::kRigExecOpBakeable;
    return d;
}();

const RigExecPortDesc kStaticPorts[] = {
    Authored({&StaticWeightsValues(), &rigExecStd::FloatArray(),
              kRigExecPortInput, "values"},
             kValues),
    Authored({&StaticWeightsIndices(), &rigExecStd::IntArray(), kOptional,
              "indices"},
             kIndices),
    Authored({&StaticWeightsDefaultWeight(), &rigExecStd::FloatType(),
              kOptional, "defaultWeight"},
             kDefaultWeight),
    {&StaticWeightsOut(), &rigExecRig::PointWeightsType(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::Input, &StaticWeightsValues()},
};

const RigExecPortDesc kDynamicPorts[] = {
    Authored({&DynamicWeightsBase(), &rigExecRig::PointWeightsType(), kOptional,
              "base"},
             kBaseWeight),
    Authored({&DynamicWeightsDriver(), &rigExecStd::FloatType(), kOptional,
              "driver"},
             kDriver),
    Authored(
        {&DynamicWeightsScale(), &rigExecStd::FloatType(), kOptional, "scale"},
        kScale),
    Authored(
        {&DynamicWeightsBias(), &rigExecStd::FloatType(), kOptional, "bias"},
        kBias),
    {&DynamicWeightsOut(), &rigExecRig::PointWeightsType(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::Input, &DynamicWeightsBase()},
};

const RigExecPortDesc kVolumePorts[] = {
    {&VolumeWeightsFrame(), &rigExecRig::PointFrameType(), kRigExecPortInput,
     "frame"},
    {&VolumeWeightsPoints(), &rigExecStd::Vec3fArray(), kRigExecPortInput,
     "points"},
    {&VolumeWeightsSamples(), &rigExecStd::Vec3fArray(), kOptional, "samples"},
    {&VolumeWeightsCurve(), &rigExecStd::Vec3fArray(), kOptional, "curve"},
    {&VolumeWeightsStrength(), &rigExecStd::FloatType(), kOptional, "strength"},
    {&VolumeWeightsInvert(), &rigExecStd::FloatType(), kOptional, "invert"},
    {&VolumeWeightsFalloffMin(), &rigExecStd::FloatType(), kOptional,
     "falloffMin"},
    {&VolumeWeightsFalloffMax(), &rigExecStd::FloatType(), kOptional,
     "falloffMax"},
    {&VolumeWeightsFalloffSamples(), &rigExecStd::FloatArray(), kOptional,
     "falloffSamples"},
    {&VolumeWeightsScale(), &rigExecStd::Vec3fType(), kOptional, "scale"},
    {&VolumeWeightsPositiveScale(), &rigExecStd::Vec3fType(), kOptional,
     "positiveScale"},
    {&VolumeWeightsNegativeScale(), &rigExecStd::Vec3fType(), kOptional,
     "negativeScale"},
    {&VolumeWeightsExtentU(), &rigExecStd::FloatType(), kOptional, "extentU"},
    {&VolumeWeightsExtentV(), &rigExecStd::FloatType(), kOptional, "extentV"},
    {&VolumeWeightsOut(), &rigExecRig::PointWeightsType(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::Input, &VolumeWeightsPoints()},
};

void
PacketValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const WeightPacketPayload *>(payload);
    SetEnum(out, kRepresentation, p.representation);
    SetFlag(out, kPacketClamp, p.clamp);
}

void
VolumeValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const VolumeWeightsPayload *>(payload);
    SetEnum(out, kShape, p.shape);
    SetFlag(out, kVolumeClamp, p.clamp);
    SetEnum(out, kVolumePlaneAxis, p.planeAxis);
    SetFlag(out, kVolumePlaneBounded, p.planeBounded);
}

const rigExec::RigExecFieldDesc kPacketFields[] = {
    Enum("representation", rigExecRig::WeightRepresentation::Sparse),
    Flag("clamp"),
};

const rigExec::RigExecFieldDesc kVolumeFields[] = {
    Enum("shape", VolumeWeightShape::Curve),
    Flag("clamp"),
    Enum("planeAxis", WeightFieldAxis::Z),
    Flag("planeBounded"),
};

template <class State>
rigExec::RigExecOpDesc
PacketDesc(const char *name, const RigExecPortDesc *ports, size_t count,
           rigExec::RigExecOpBatchFn runBatch,
           const rigExec::RigExecFieldDesc *fields, size_t fieldCount,
           void (*values)(const void *, RigExecFieldValues &))
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = name;
    d.ports = ports;
    d.portCount = count;
    d.runBatch = runBatch;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = fields;
    d.payloadFieldCount = fieldCount;
    d.payloadVersion = 1;
    d.payloadValues = values;
    d.state.size = sizeof(State);
    d.state.align = alignof(State);
    d.state.create = [](void *dst) {
        std::uninitialized_value_construct_n(static_cast<State *>(dst), 1);
    };
    d.state.destroy = [](void *dst) {
        std::destroy_at(static_cast<State *>(dst));
    };
    return d;
}

/// Applies the range policy to every weight of \p out.
bool
FinishWeightField(Weights &out, bool clamp, const char *op, std::string *error)
{
    for (float &w : out)
        if (!rigExec::RigExecApplyWeightRangeKernel(clamp, &w))
            return Fail(error, op, rigExec::RigExecWeightRangeFailure(clamp));
    return true;
}

/// Op state: which points a sparse field painted, by generation.
struct StaticFieldState {
    std::vector<uint32_t> seen;
    uint32_t generation = 0;
};

bool
StaticWeightFieldOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const char *const kOp = "StaticWeightField";
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto representation =
        EnumAt<rigExecRig::WeightRepresentation>(batch, kRepresentation, k);
    const bool clamp = FlagAt(batch, kPacketClamp, k);
    auto &s =
        *static_cast<StaticFieldState *>(rigExec::RigExecBatchState(batch, k));
    const size_t count =
        size_t(InOr(io, StaticWeightFieldTargetCount(), uint32_t(0)));
    const float defaultWeight =
        InOr(io, StaticWeightFieldDefaultWeight(), 0.0f);
    const Weights &values = *In<Weights>(io, StaticWeightFieldValues());
    const auto *indices =
        In<rigExecStd::RigExecArray<int32_t>>(io, StaticWeightFieldIndices());
    Weights &out = Out<Weights>(io, StaticWeightFieldOut());
    using Representation = rigExecRig::WeightRepresentation;
    if (representation == Representation::Constant) {
        if (values.Size())
            return Fail(error, kOp, "a constant field paints no values");
        out.Resize(count);
        std::fill(out.begin(), out.end(), defaultWeight);
    } else if (representation == Representation::Dense) {
        if (values.Size() != count)
            return Fail(error, kOp, "dense weights do not cover the target");
        if (defaultWeight != 0.0f)
            return Fail(error, kOp, "dense weights need defaultWeight 0");
        out.Resize(count);
        if (count)
            std::memcpy(out.Data(), values.Data(), count * sizeof(float));
    } else {
        const size_t painted = indices ? indices->Size() : 0;
        if (painted != values.Size())
            return Fail(error, kOp,
                        "sparse indices and values differ in length");
        out.Resize(count);
        std::fill(out.begin(), out.end(), defaultWeight);
        s.seen.resize(count, 0);
        if (++s.generation == 0) {
            std::fill(s.seen.begin(), s.seen.end(), 0);
            s.generation = 1;
        }
        for (size_t i = 0; i < painted; ++i) {
            const int32_t index = indices->Data()[i];
            if (index < 0 || size_t(index) >= count)
                return Fail(error, kOp, "sparse index out of range");
            if (s.seen[size_t(index)] == s.generation)
                return Fail(error, kOp, "duplicate sparse index");
            s.seen[size_t(index)] = s.generation;
            out.Data()[size_t(index)] = values.Data()[i];
        }
    }
    return FinishWeightField(out, clamp, kOp, error);
}

bool
RunStaticWeightField(const RigExecOpBatch &batch, size_t *failed,
                     std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return StaticWeightFieldOne(batch, k, error);
    });
}

/// Op state: the sparse supports last compared, as fed and as sorted sets,
/// and whether they matched.
struct DynamicFieldState {
    std::vector<int32_t> own, base, ownSet, baseSet;
    bool checked = false, same = false;
};

/// Whether \p own and \p base index the same points, compared again only
/// when either array's bits change.
bool
SameSupport(DynamicFieldState &s, const rigExecStd::RigExecArray<int32_t> *own,
            const rigExecStd::RigExecArray<int32_t> *base)
{
    const auto kept = [](const std::vector<int32_t> &held,
                         const rigExecStd::RigExecArray<int32_t> *now) {
        const size_t n = now ? now->Size() : 0;
        return held.size() == n &&
               (n == 0 || std::memcmp(held.data(), now->Data(),
                                      n * sizeof(int32_t)) == 0);
    };
    if (s.checked && kept(s.own, own) && kept(s.base, base))
        return s.same;
    const auto hold = [](std::vector<int32_t> &held, std::vector<int32_t> &set,
                         const rigExecStd::RigExecArray<int32_t> *now) {
        held.clear();
        if (now)
            held.assign(now->Data(), now->Data() + now->Size());
        set.assign(held.begin(), held.end());
        std::sort(set.begin(), set.end());
        set.erase(std::unique(set.begin(), set.end()), set.end());
    };
    hold(s.own, s.ownSet, own);
    hold(s.base, s.baseSet, base);
    s.checked = true;
    s.same = s.ownSet == s.baseSet;
    return s.same;
}

bool
DynamicWeightFieldOne(const RigExecOpBatch &batch, size_t k, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const bool clamp = FlagAt(batch, kPacketClamp, k);
    const Weights *base = In<Weights>(io, DynamicWeightFieldBase());
    const size_t count =
        base ? base->Size()
             : size_t(InOr(io, DynamicWeightFieldTargetCount(), uint32_t(0)));
    const float driver = InOr(io, DynamicWeightFieldDriver(), 1.0f);
    const float scale = InOr(io, DynamicWeightFieldScale(), 1.0f);
    const float bias = InOr(io, DynamicWeightFieldBias(), 0.0f);
    using Indices = rigExecStd::RigExecArray<int32_t>;
    const auto *own = In<Indices>(io, DynamicWeightFieldIndices());
    const auto *baseOwn = In<Indices>(io, DynamicWeightFieldBaseIndices());
    auto &s =
        *static_cast<DynamicFieldState *>(rigExec::RigExecBatchState(batch, k));
    if (own && own->Size() && !SameSupport(s, own, baseOwn))
        return Fail(error, "DynamicWeightField",
                    "dynamic/base sparse support mismatch");
    Weights &out = Out<Weights>(io, DynamicWeightFieldOut());
    out.Resize(count);
    for (size_t i = 0; i < count; ++i) {
        const float b = base ? base->Data()[i] : 1.0f;
        out.Data()[i] = (b * driver) * scale + bias;
    }
    return FinishWeightField(out, clamp, "DynamicWeightField", error);
}

bool
RunDynamicWeightField(const RigExecOpBatch &batch, size_t *failed,
                      std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return DynamicWeightFieldOne(batch, k, error);
    });
}

/// CombineWeightFields' declared fields, in saved order.
enum CombineFieldsField : uint32_t { kFieldsMode, kFieldsClamp };

bool
CombineWeightFieldsOne(const RigExecOpBatch &batch, size_t k,
                       std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const auto mode = EnumAt<WeightCombineMode>(batch, kFieldsMode, k);
    const bool clamp = FlagAt(batch, kFieldsClamp, k);
    auto &folded = *static_cast<std::vector<float> *>(
        rigExec::RigExecBatchState(batch, k));
    const InList<Weights> inputs(io, CombineWeightFieldsInputs());
    const size_t count =
        size_t(InOr(io, CombineWeightFieldsTargetCount(), uint32_t(0)));
    if (!rigExec::RigExecCombineWeightFieldsStreamed(
            rigExec::RigExecWeightCombine(mode), inputs.Size(), count,
            [&](size_t i, const float **data, size_t *size) {
                *data = inputs[i].Data();
                *size = inputs[i].Size();
                return true;
            },
            &folded))
        return Fail(error, "CombineWeightFields",
                    "inputs disagree on element count");
    const float strength = InOr(io, CombineWeightFieldsStrength(), 1.0f);
    const float invert = InOr(io, CombineWeightFieldsInvert(), 0.0f);
    Weights &out = Out<Weights>(io, CombineWeightFieldsOut());
    out.Resize(folded.size());
    for (size_t i = 0; i < folded.size(); ++i) {
        const float w = folded[i];
        out.Data()[i] = (w + (1.0f - 2.0f * w) * invert) * strength;
    }
    return FinishWeightField(out, clamp, "CombineWeightFields", error);
}

bool
RunCombineWeightFields(const RigExecOpBatch &batch, size_t *failed,
                       std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return CombineWeightFieldsOne(batch, k, error);
    });
}

void
CombineFieldsValues(const void *payload, RigExecFieldValues &out)
{
    const auto &p = *static_cast<const CombineWeightFieldsPayload *>(payload);
    SetEnum(out, kFieldsMode, p.mode);
    SetFlag(out, kFieldsClamp, p.clamp);
}

const rigExec::RigExecFieldDesc kCombineFieldsFields[] = {
    Authored(Enum("mode", WeightCombineMode::Overlay), kCombineMode),
    Flag("clamp"),
};

const RigExecPortDesc kStaticFieldPorts[] = {
    Authored({&StaticWeightFieldValues(), &rigExecStd::FloatArray(),
              kRigExecPortInput, "values"},
             kValues),
    Authored({&StaticWeightFieldIndices(), &rigExecStd::IntArray(), kOptional,
              "indices"},
             kIndices),
    Authored({&StaticWeightFieldDefaultWeight(), &rigExecStd::FloatType(),
              kOptional, "defaultWeight"},
             kDefaultWeight),
    {&StaticWeightFieldTargetCount(), &rigExecStd::UIntType(),
     kRigExecPortInput, "targetCount"},
    {&StaticWeightFieldOut(), &rigExecStd::FloatArray(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::InputValue,
     &StaticWeightFieldTargetCount()},
};

const RigExecPortDesc kDynamicFieldPorts[] = {
    Authored({&DynamicWeightFieldBase(), &rigExecStd::FloatArray(), kOptional,
              "base"},
             kBaseWeight),
    Authored({&DynamicWeightFieldDriver(), &rigExecStd::FloatType(), kOptional,
              "driver"},
             kDriver),
    Authored({&DynamicWeightFieldScale(), &rigExecStd::FloatType(), kOptional,
              "scale"},
             kScale),
    Authored({&DynamicWeightFieldBias(), &rigExecStd::FloatType(), kOptional,
              "bias"},
             kBias),
    {&DynamicWeightFieldTargetCount(), &rigExecStd::UIntType(), kOptional,
     "targetCount"},
    {&DynamicWeightFieldOut(), &rigExecStd::FloatArray(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::InputValue,
     &DynamicWeightFieldTargetCount(), &DynamicWeightFieldBase()},
    {&DynamicWeightFieldIndices(), &rigExecStd::IntArray(), kOptional,
     "indices"},
    {&DynamicWeightFieldBaseIndices(), &rigExecStd::IntArray(), kOptional,
     "baseIndices"},
};

const RigExecPortDesc kCombineFieldPorts[] = {
    Authored({&CombineWeightFieldsInputs(), &rigExecStd::FloatArray(),
              kOptional | rigExec::kRigExecPortArray, "inputs"},
             kInputWeights),
    {&CombineWeightFieldsTargetCount(), &rigExecStd::UIntType(),
     kRigExecPortInput, "targetCount"},
    Authored({&CombineWeightFieldsStrength(), &rigExecStd::FloatType(),
              kOptional, "strength"},
             kStrength),
    Authored({&CombineWeightFieldsInvert(), &rigExecStd::FloatType(), kOptional,
              "invert"},
             kInvert),
    {&CombineWeightFieldsOut(), &rigExecStd::FloatArray(), kRigExecPortOutput,
     "out", rigExec::RigExecOutputBound::InputValue,
     &CombineWeightFieldsTargetCount(), &CombineWeightFieldsInputs()},
};

const rigExec::RigExecOpDesc kStatic = internalOps::WithSchema(
    PacketDesc<StaticState>("StaticWeights", kStaticPorts,
                            std::size(kStaticPorts), &RunStaticWeights,
                            kPacketFields, std::size(kPacketFields),
                            &PacketValues),
    kStaticSchema);
const rigExec::RigExecOpDesc kDynamic = internalOps::WithSchema(
    PacketDesc<rigExec::RigExecWeightPacketBuild>(
        "DynamicWeights", kDynamicPorts, std::size(kDynamicPorts),
        &RunDynamicWeights, kPacketFields, std::size(kPacketFields),
        &PacketValues),
    kDynamicSchema);
const rigExec::RigExecOpDesc kVolume = internalOps::WithSchema(
    PacketDesc<VolumeState>("VolumeWeights", kVolumePorts,
                            std::size(kVolumePorts), &RunVolumeWeights,
                            kVolumeFields, std::size(kVolumeFields),
                            &VolumeValues),
    kVolumeSchema);
const rigExec::RigExecOpDesc kStaticField = internalOps::WithSchema(
    PacketDesc<StaticFieldState>("StaticWeightField", kStaticFieldPorts,
                                 std::size(kStaticFieldPorts),
                                 &RunStaticWeightField, kPacketFields,
                                 std::size(kPacketFields), &PacketValues),
    kStaticSchema);
const rigExec::RigExecOpDesc kDynamicField = internalOps::WithSchema(
    PacketDesc<DynamicFieldState>("DynamicWeightField", kDynamicFieldPorts,
                                  std::size(kDynamicFieldPorts),
                                  &RunDynamicWeightField, kPacketFields,
                                  std::size(kPacketFields), &PacketValues),
    kDynamicSchema);
const rigExec::RigExecOpDesc kCombineFieldsOp = internalOps::WithSchema(
    PacketDesc<std::vector<float>>(
        "CombineWeightFields", kCombineFieldPorts,
        std::size(kCombineFieldPorts), &RunCombineWeightFields,
        kCombineFieldsFields, std::size(kCombineFieldsFields),
        &CombineFieldsValues),
    kCombineSchema);

} // namespace

void
RegisterWeightOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(VolumePlacement(), kVolumePlacement);
    registrar.Add(SphereWeight(), kSphere);
    registrar.Add(PlaneWeight(), kPlane);
    registrar.Add(CurveWeight(), kCurve);
    registrar.Add(CombineWeights(), kCombine);
    registrar.Add(StaticWeights(), kStatic);
    registrar.Add(DynamicWeights(), kDynamic);
    registrar.Add(VolumeWeights(), kVolume);
    registrar.Add(StaticWeightField(), kStaticField);
    registrar.Add(DynamicWeightField(), kDynamicField);
    registrar.Add(CombineWeightFields(), kCombineFieldsOp);
}

} // namespace rigExecOps
