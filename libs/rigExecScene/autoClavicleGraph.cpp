#include "rigExecSchema/schemaNames.h"
#include "autoClavicleGraph.h"
#include "poseOps.h"
#include "rigExec/internal/frameExtraction.h"
#include "rigExec/internal/pathText.h"
#include "rigExecMath/rbf.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/realMath.h"
#include "rigExec/api/gfMath.h"
#include "pxr/base/gf/quatf.h"
#include "pxr/base/vt/types.h"
#include "pxr/base/tf/staticTokens.h"
#include <algorithm>
#include <cmath>

namespace rigExec {
TF_DEFINE_PRIVATE_TOKENS(_tokens,
    (preceding) (base) (gaussian)
    ((rigExecTarget,SchemaAttrText::rigExecTarget)) ((rigExecPivot,SchemaAttrText::rigExecPivot))
    ((rigExecAnchor,SchemaAttrText::rigExecAnchor)) ((rigExecIkTarget,SchemaAttrText::rigExecIkTarget))
    ((rigExecPoleControl,SchemaAttrText::rigExecPoleControl)) ((rigExecIkBlendAttribute,SchemaAttrText::rigExecIkBlendAttribute))
    ((rigExecAmountAttribute,SchemaAttrText::rigExecAmountAttribute)) ((rigExecFkControls,SchemaAttrText::rigExecFkControls))
    ((rigExecIkValue,SchemaAttrText::rigExecIkValue)) ((inputsGain,SchemaAttrText::inputsGain)) ((rigExecBasis,SchemaAttrText::rigExecBasis))
    ((rigExecPoseRotations,SchemaAttrText::rigExecPoseRotations)) ((rigExecPoseFalloffs,SchemaAttrText::rigExecPoseFalloffs))
    ((rigExecPoseGains,SchemaAttrText::rigExecPoseGains)) ((rigExecKernel,SchemaAttrText::rigExecKernel))
    ((rigExecRegularization,SchemaAttrText::rigExecRegularization)) ((rigExecEffectorControl,SchemaAttrText::rigExecEffectorControl))
    ((rigExecStretchPolicy,SchemaAttrText::rigExecStretchPolicy)) ((rigExecJoints,SchemaAttrText::rigExecJoints))
    ((inputsStretch,SchemaAttrText::inputsStretch)) ((inputsPin,SchemaAttrText::inputsPin))
    ((inputsUpperScale,SchemaAttrText::inputsUpperScale)) ((inputsLowerScale,SchemaAttrText::inputsLowerScale))
    ((inputsSoftDistance,SchemaAttrText::inputsSoftDistance)) ((rigExecScaleCalibration,SchemaAttrText::rigExecScaleCalibration))
    ((inputsTwist,SchemaAttrText::inputsTwist)) ((rigExecUpperLengthOffset,SchemaAttrText::rigExecUpperLengthOffset))
    ((rigExecLowerLengthOffset,SchemaAttrText::rigExecLowerLengthOffset))
);
namespace {
bool
Fail(std::string *error, const std::string &message)
{
    if (error)
        *error = message;
    return false;
}
std::string
PathText(const SdfPath &path)
{
    std::string text;
    if (!RigExecSpellPathText(path, &text) && !path.IsEmpty())
        text = path.GetAsString();
    return text;
}
template <class T>
bool
Constant(const RigExecSceneCompileInputs &source, const SdfPath &path, T *value,
         std::string *error)
{
    const auto *attribute = source.Attribute(path);
    if (!attribute)
        return true;
    if (!attribute->fact.sampleTimes.empty())
        return Fail(error,
                    "auto clavicle constant is animated: " + path.GetString());
    RigExecSceneBoundInput binding;
    VtValue boxed;
    if (!source.Bind(path, RigExecSceneReadRoute::Raw, &binding, error) ||
        !source.Read(binding, UsdTimeCode::Default(), &boxed, nullptr, error))
        return false;
    if (boxed.IsHolding<T>())
        *value = boxed.UncheckedGet<T>();
    return true;
}
} // namespace
bool
RigExecBindAutoClavicle(const RigExecSceneDescriptors &scene,
                        const SdfPath &path,
                        const RigExecSceneGraphBindingContext &context,
                        RigExecValueId incoming, RigExecValueId output,
                        RigExecBoundAutoClavicle *destination,
                        std::string *error)
{
    if (!destination || !context.resolve)
        return Fail(error, "missing auto clavicle graph linker");
    RigExecSceneCompileInputs source(scene);
    RigExecBoundAutoClavicle result;
    result.output = output;
    result.frames[0] = incoming;
    result.reads.push_back(incoming);
    result.unavailable =
        PathText(path) +
        " has no usable frame for its limb; the clavicle is not carried";
    const auto property = [&](const TfToken &name) {
        return path.AppendProperty(name);
    };
    const auto one = [&](const TfToken &name, bool required, SdfPath *out) {
        const auto targets = source.Targets(property(name));
        if (targets.size() > 1 || (required && targets.empty()))
            return Fail(error,
                        path.GetString() + " requires " + name.GetText());
        if (!targets.empty())
            *out = targets.front();
        return true;
    };
    SdfPath target, pivot, anchor, ik, pole, blend, amount;
    if (!one(_tokens->rigExecTarget, true, &target) ||
        !one(_tokens->rigExecPivot, true, &pivot) ||
        !one(_tokens->rigExecAnchor, true, &anchor) ||
        !one(_tokens->rigExecIkTarget, false, &ik) ||
        !one(_tokens->rigExecPoleControl, false, &pole) ||
        !one(_tokens->rigExecIkBlendAttribute, false, &blend) ||
        !one(_tokens->rigExecAmountAttribute, false, &amount))
        return false;
    const auto fk = source.Targets(property(_tokens->rigExecFkControls));
    if (fk.size() != 3)
        return Fail(error, path.GetString() + " requires three FK controls");
    const auto frame = [&](const SdfPath &provider, const char *computation,
                           size_t index) {
        if (provider.IsEmpty())
            return true;
        const auto *node = source.Node(provider);
        if (!node || !node->fact.active || !node->transformProvider)
            return Fail(
                error, "auto clavicle input is not an active frame provider: " +
                           provider.GetString());
        RigExecSceneGraphReadRequest request;
        request.consumer = path;
        request.reader = path;
        request.source = provider;
        request.domain = RigExecSceneValueDomain::Pose;
        // Own descendants are measured on the entering revision, avoiding
        // self-feedback. Independent providers are read as their channels
        // put them, as the solvers read them, not as a constraint revises
        // them later.
        request.phase =
            provider.HasPrefix(target) ? _tokens->preceding : _tokens->base;
        if (computation)
            request.computation = computation;
        if (!context.resolve(request, result.frames[index], error))
            return false;
        result.reads.push_back(result.frames[index]);
        return true;
    };
    if (!frame(pivot, nullptr, 1) || !frame(anchor, nullptr, 2) ||
        !frame(anchor, SchemaComputationText::computeDefaultFrame, 3) ||
        !frame(fk[0], nullptr, 4) ||
        !frame(fk[0], SchemaComputationText::computeDefaultFrame, 5) ||
        !frame(fk[1], SchemaComputationText::computeDefaultFrame, 6) ||
        !frame(fk[2], SchemaComputationText::computeDefaultFrame, 7) ||
        !frame(ik, nullptr, 8) || !frame(pole, nullptr, 9))
        return false;
    auto &c = result.constants;
    GfMatrix4d basis(1.0);
    VtQuatfArray rotations;
    VtFloatArray falloffs;
    VtDoubleArray gains;
    TfToken kernel = _tokens->gaussian;
    float regularization = 0;
    double ikValue = c.ikValue;
    double gain = c.gain;
    if (!Constant(source, property(_tokens->rigExecIkValue), &ikValue, error) ||
        !Constant(source, property(_tokens->inputsGain), &gain, error) ||
        !Constant(source, property(_tokens->rigExecBasis), &basis, error) ||
        !Constant(source, property(_tokens->rigExecPoseRotations), &rotations,
                  error) ||
        !Constant(source, property(_tokens->rigExecPoseFalloffs), &falloffs,
                  error) ||
        !Constant(source, property(_tokens->rigExecPoseGains), &gains, error) ||
        !Constant(source, property(_tokens->rigExecKernel), &kernel, error) ||
        !Constant(source, property(_tokens->rigExecRegularization),
                  &regularization, error))
        return false;
    c.ikValue = rigExec::RigExecToReal(ikValue);
    c.gain = rigExec::RigExecToReal(gain);
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k)
            c.basis[r * 3 + k] = RigExecToReal(basis[r][k]);
    if (falloffs.size() != rotations.size() || gains.size() != rotations.size())
        return Fail(
            error,
            path.GetString() +
                " pose rotations, falloffs and gains must have equal counts");
    if (!rotations.empty()) {
        RigExecRbfSolverDesc desc;
        desc.kernel = kernel == SchemaValueText::linear
                          ? RigExecRbfKernel::Linear
                          : RigExecRbfKernel::Gaussian;
        desc.regularization = regularization;
        desc.twistAxis = RrVec3d(1, 0, 0);
        for (size_t i = 0; i < rotations.size(); ++i) {
            const GfVec3d imaginary(rotations[i].GetImaginary());
            desc.poses.push_back(rbfScratch::ToEuler(
                rbfScratch::MakeQuat(rotations[i].GetReal(), imaginary[0],
                                     imaginary[1], imaginary[2])));
            desc.falloffs.push_back(falloffs[i]);
            desc.poseTypes.push_back(RigExecRbfPoseType::Swing);
        }
        RigExecRbfSolver solver(desc);
        if (!solver.Solve() || solver.GetWeights().size() != rotations.size())
            return Fail(error,
                        path.GetString() + " has unsolvable swing poses");
        c.kernel = desc.kernel == RigExecRbfKernel::Linear ? 1 : 0;
        c.normalize = desc.normalize;
        const auto &radii = solver.GetRadii();
        for (size_t i = 0; i < rotations.size(); ++i) {
            RrQuatr swing, twist;
            const RrVec3d &pose = solver.GetPoses()[i];
            RigExecRbfSwingTwist(RigExecRbfQuaternionFromEuler(RrVec3r(
                                     RigExecReal(pose[0]), RigExecReal(pose[1]),
                                     RigExecReal(pose[2]))),
                                 RrVec3r(1, 0, 0), &swing, &twist);
            c.swings.push_back(swing.GetReal());
            for (int k = 0; k < 3; ++k)
                c.swings.push_back(swing.GetImaginary()[k]);
            c.widths.push_back(
                RigExecReal(i < radii.size() ? radii[i] : solver.GetRadius()));
            c.gains.push_back(RigExecToReal(gains[i]));
            for (RigExecScratch w : solver.GetWeights()[i])
                c.weights.push_back(RigExecReal(w));
        }
    }
    const auto scalar = [&](const SdfPath &attribute, size_t index) {
        if (attribute.IsEmpty())
            return true;
        const auto *fact = source.Attribute(attribute);
        if (!fact || (fact->fact.type != SdfValueTypeNames->Float &&
                      fact->fact.type != SdfValueTypeNames->Double))
            return Fail(error,
                        "auto clavicle input requires a float or double: " +
                            attribute.GetString());
        RigExecSceneTypedRead read;
        if (!RigExecBindSceneTypedRead(scene, attribute, fact->fact.type, &read,
                                       error) ||
            !RigExecBindGraphTypedRead(read, context, &result.scalars[index],
                                       error))
            return false;
        const auto &bound = result.scalars[index];
        if (bound.effective != UINT64_MAX)
            result.reads.push_back(bound.effective);
        for (const auto *hops : {&bound.hops, &bound.doubleHops})
            for (const auto &hop : *hops)
                for (auto id : {hop.raw, hop.overlay})
                    if (id != UINT64_MAX)
                        result.reads.push_back(id);
        return true;
    };
    if (!scalar(blend, 0) || !scalar(amount, 1))
        return false;
    if (!ik.IsEmpty() && !pole.IsEmpty())
        for (const auto &[owner, node] : scene.nodes) {
            if (!node.fact.active ||
                node.fact.type != SchemaTypeName::RigExecTwoBoneIk)
                continue;
            const auto prop = [&](const TfToken &name) {
                return owner.AppendProperty(name);
            };
            if (source.Targets(prop(_tokens->rigExecEffectorControl)) !=
                    SdfPathVector{ik} ||
                source.Targets(prop(_tokens->rigExecPoleControl)) !=
                    SdfPathVector{pole})
                continue;
            TfToken policy;
            if (!Constant(source, prop(_tokens->rigExecStretchPolicy), &policy,
                          error))
                return false;
            const auto joints = source.Targets(prop(_tokens->rigExecJoints));
            if (policy != SchemaValueText::softDistance || joints.size() != 3)
                continue;
            result.hasLimb = true;
            for (size_t i = 0; i < 3; ++i)
                if (!frame(joints[i], SchemaComputationText::computeRestFrame,
                           10 + i))
                    return false;
            const TfToken names[] = {_tokens->inputsStretch,
                                     _tokens->inputsPin,
                                     _tokens->inputsUpperScale,
                                     _tokens->inputsLowerScale,
                                     _tokens->inputsSoftDistance,
                                     _tokens->rigExecScaleCalibration,
                                     _tokens->inputsTwist,
                                     _tokens->rigExecUpperLengthOffset,
                                     _tokens->rigExecLowerLengthOffset};
            for (size_t i = 0; i < 9; ++i)
                if (!scalar(prop(names[i]), i + 2))
                    return false;
            break;
        }
    std::sort(result.reads.begin(), result.reads.end());
    result.reads.erase(std::unique(result.reads.begin(), result.reads.end()),
                       result.reads.end());
    *destination = std::move(result);
    return true;
}
bool
RigExecRunAutoClavicle(const RigExecBoundAutoClavicle &op,
                       RigExecTypedValueStore *values, std::string *error)
{
    if (!values)
        return Fail(error, "missing auto clavicle values");
    std::array<GfMatrix4d, 13> matrices;
    bool usable = true;
    for (size_t i = 0; i < op.frames.size(); ++i) {
        if (op.frames[i] == UINT64_MAX)
            continue;
        const auto *frame = values->Read<RrPointFrame>(op.frames[i]);
        RrMat4r matrix(1);
        usable = usable && frame && frame->IsValid() &&
                 !frame->IsDegenerate() &&
                 RigExecPointsToMatrix(RigExecIdentityLandmarksT<RrVec3r>(),
                                       frame->points, &matrix);
        matrices[i] = RigExecToGf(matrix);
    }
    const auto passThrough = [&] {
        const auto &source = values->values[size_t(op.frames[0])];
        const auto *frame = std::get_if<RrPointFrame>(&source.value);
        if (frame)
            values->Publish(op.output, *frame, source.blocked, false,
                            source.count, op.unavailable);
        else
            values->Publish(op.output, std::monostate(), true, false, 0,
                            op.unavailable);
        return true;
    };
    if (!usable)
        return passThrough();
    const auto scalar = [&](size_t index, double fallback) {
        VtValue value;
        if (!RigExecReadGraphTypedRead(op.scalars[index], *values, &value,
                                       nullptr))
            return fallback;
        if (value.IsHolding<double>())
            return value.UncheckedGet<double>();
        if (value.IsHolding<float>())
            return double(value.UncheckedGet<float>());
        return fallback;
    };
    RigExecAutoClavicleOpInputs in;
    for (size_t i = 0; i < op.frames.size(); ++i)
        if (op.frames[i] != UINT64_MAX)
            in.frames[i] = &matrices[i];
    in.ikBlend = scalar(0, 1 - op.constants.ikValue);
    in.amount = scalar(1, 1);
    in.hasLimb = op.hasLimb;
    if (op.hasLimb) {
        in.stretch = scalar(2, 1);
        in.pin = scalar(3, 0);
        in.upperScale = scalar(4, 1);
        in.lowerScale = scalar(5, 1);
        in.softDistance = scalar(6, 0);
        in.scaleCalibration = scalar(7, 0);
        in.twistDegrees = scalar(8, 0);
        in.upperOffset = scalar(9, 0);
        in.lowerOffset = scalar(10, 0);
    }
    RigExecReal delta[3];
    GfMatrix4d shifted = matrices[0];
    std::array<std::vector<RigExecReal>, 10> scratch;
    const auto rows = [&](size_t k) {
        return RigExecElementsAs(matrices[k].data(), 16, &scratch[k]);
    };
    RigExecAutoClavicleFrames frames;
    frames.targetPosed = rows(0);
    frames.pivotPosed = rows(1);
    frames.anchorPosed = rows(2);
    frames.anchorDefault = rows(3);
    frames.fkPosed = rows(4);
    for (size_t i = 0; i < 3; ++i)
        frames.fkDefault[i] = rows(5 + i);
    if (op.frames[8] != UINT64_MAX)
        frames.ikTargetPosed = rows(8);
    if (op.frames[9] != UINT64_MAX)
        frames.polePosed = rows(9);
    frames.ikBlend = rigExec::RigExecToReal(in.ikBlend);
    frames.amount = rigExec::RigExecToReal(in.amount);
    frames.hasLimb = op.hasLimb;
    if (op.hasLimb) {
        frames.limb.stretch = rigExec::RigExecToReal(in.stretch);
        frames.limb.pin = rigExec::RigExecToReal(in.pin);
        frames.limb.upperScale = rigExec::RigExecToReal(in.upperScale);
        frames.limb.lowerScale = rigExec::RigExecToReal(in.lowerScale);
        frames.limb.softDistance = rigExec::RigExecToReal(in.softDistance);
        frames.limb.scaleCalibration =
            rigExec::RigExecToReal(in.scaleCalibration);
        frames.twistRadians =
            rigExec::RigExecToReal(in.twistDegrees * std::acos(-1.0) / 180);
        frames.limbRestUpper =
            RigExecToReal((matrices[11].ExtractTranslation() -
                           matrices[10].ExtractTranslation())
                              .GetLength() +
                          in.upperOffset);
        frames.limbRestLower =
            RigExecToReal((matrices[12].ExtractTranslation() -
                           matrices[11].ExtractTranslation())
                              .GetLength() +
                          in.lowerOffset);
    }
    RigExecAutoClavicleShift(op.constants, frames, delta);
    shifted.SetTranslateOnly(shifted.ExtractTranslation() +
                             GfVec3d(delta[0], delta[1], delta[2]));
    if (delta[0] == 0 && delta[1] == 0 && delta[2] == 0)
        values->Copy(op.output, op.frames[0], false);
    else
        values->Publish(op.output,
                        RigExecFrameFromMatrix(RigExecToRr(shifted)));
    return true;
}
} // namespace rigExec
