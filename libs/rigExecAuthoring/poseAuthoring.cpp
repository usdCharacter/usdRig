// Poses and the controls that reach them. See poseAuthoring.h for the
// contract.
#include "poseAuthoring.h"
#include "rigBuilder.h"
#include "rigExecMath/rbf.h"
#include "rigExecSchema/schemaNames.h"
#include "schemaAuthoring.h"
#include "shapeAuthoring.h"
#include "stageEdit.h"

#include "pxr/base/gf/math.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

namespace rigExec {

namespace {

const TfToken _tRoot(SchemaTypeName::RigExecRoot);
const TfToken _tPose(SchemaTypeName::RigExecPose);
const TfToken _tInterpolator(SchemaTypeName::RigExecPoseInterpolator);
const TfToken _tJoint(SchemaTypeName::RigExecJoint);
const TfToken _tControl(SchemaTypeName::RigExecControl);
const TfToken _tMoves(SchemaAttrText::rigExecMoves);
const TfToken _tDriver(SchemaAttrText::rigExecDriver);
const TfToken _tDriverAttributes(SchemaAttrText::rigExecDriverAttributes);
const TfToken _tPoseControls(SchemaAttrText::rigExecPoseControls);
const TfToken _tPoseControlValues(SchemaAttrText::rigExecPoseControlValues);
const TfToken _tPoseType(SchemaAttrText::rigExecPoseType);
const TfToken _tRotation(SchemaAttrText::rigExecRotation);
const TfToken _tTranslation(SchemaAttrText::rigExecTranslation);
const TfToken _tEnabled(SchemaAttrText::inputsEnabled);
const TfToken _tKernel(SchemaAttrText::rigExecKernel);
const TfToken _tSolver(SchemaAttrText::rigExecSolver);
const TfToken _tTwistAxis(SchemaAttrText::rigExecTwistAxis);
const TfToken _tAngleMetric(SchemaAttrText::rigExecAngleMetric);
const TfToken _tConstantTerm(SchemaAttrText::rigExecConstantTerm);
const TfToken _tEnableRotation(SchemaAttrText::rigExecEnableRotation);
const TfToken _tEnableTranslation(SchemaAttrText::rigExecEnableTranslation);
const TfToken _tControls(SchemaAttrText::rigExecControls);
const TfToken _tJoints(SchemaAttrText::rigExecJoints);
const TfToken _tRotationAvars[] = {TfToken(SchemaAttrText::avarsRx),
                                   TfToken(SchemaAttrText::avarsRy),
                                   TfToken(SchemaAttrText::avarsRz)};

/// rigExec:falloff's default, and the share a fitted width stands for.
constexpr float _kFalloff = 0.3f;

[[noreturn]] void
_Refuse(const SdfPath &path, const std::string &why)
{
    throw std::invalid_argument(path.GetString() + ": " + why);
}

UsdPrim
_Typed(const UsdStagePtr &stage, const SdfPath &path, const TfToken &type)
{
    const UsdPrim prim =
        stage && path.IsPrimPath() ? stage->GetPrimAtPath(path) : UsdPrim();
    if (!prim || prim.GetTypeName() != type) {
        _Refuse(path, "is not a " + type.GetString());
    }
    return prim;
}

SdfPathVector
_Targets(const UsdPrim &prim, const TfToken &name)
{
    SdfPathVector targets;
    if (const UsdRelationship rel = prim.GetRelationship(name)) {
        rel.GetTargets(&targets);
    }
    return targets;
}

template <class T>
T
_Value(const UsdPrim &prim, const TfToken &name, T fallback)
{
    if (const UsdAttribute attribute = prim.GetAttribute(name)) {
        attribute.Get(&fallback);
    }
    return fallback;
}

/// Every property a mover under \p rig writes.
std::set<SdfPath>
_Moved(const UsdPrim &rig)
{
    std::set<SdfPath> moved;
    for (const UsdPrim &prim : UsdPrimRange(rig)) {
        for (const SdfPath &target : _Targets(prim, _tMoves)) {
            if (target.IsPropertyPath()) {
                moved.insert(target);
            }
        }
    }
    return moved;
}

/// Why \p property cannot hold a number of its own, or empty.
std::string
_Driven(const UsdStagePtr &stage, const std::set<SdfPath> &moved,
        const SdfPath &property)
{
    const UsdAttribute attribute = stage->GetAttributeAtPath(property);
    if (!attribute) {
        return "does not exist";
    }
    const TfType type = attribute.GetTypeName().GetType();
    if (type != SdfValueTypeNames->Double.GetType() &&
        type != SdfValueTypeNames->Float.GetType()) {
        return "is not a number";
    }
    if (attribute.HasAuthoredConnections()) {
        SdfPathVector sources;
        attribute.GetConnections(&sources);
        return "is driven by " +
               (sources.empty() ? "a connection" : sources[0].GetString());
    }
    if (moved.count(property)) {
        return "is driven by a mover";
    }
    return std::string();
}

double
_Rest(const UsdAttribute &attribute)
{
    VtValue value;
    if (const UsdPrimDefinition *definition =
            &attribute.GetPrim().GetPrimDefinition();
        definition->GetAttributeFallbackValue(attribute.GetName(), &value) &&
        value.CanCast<double>()) {
        return value.Cast<double>().UncheckedGet<double>();
    }
    return 0.0;
}

UsdPrim
_RigOf(const UsdPrim &prim)
{
    for (UsdPrim p = prim; p; p = p.GetParent()) {
        if (p.GetTypeName() == _tRoot) {
            return p;
        }
    }
    _Refuse(prim.GetPath(), "is not under a RigExecRoot");
}

RigExecRbfPoseType
_PoseType(const TfToken &type)
{
    return type == "twist"   ? RigExecRbfPoseType::Twist
           : type == "whole" ? RigExecRbfPoseType::Whole
                             : RigExecRbfPoseType::Swing;
}

void
_Append(RigExecRbfSolverDesc *desc, const GfQuatf &q, const GfVec3f &t,
        const TfToken &type)
{
    const GfVec3f &v = q.GetImaginary();
    desc->poses.push_back(rbfScratch::ToEuler(
        rbfScratch::MakeQuat(q.GetReal(), v[0], v[1], v[2])));
    // The solver measures meters, the schema centimeters.
    desc->translations.push_back(
        RrVec3d(t[0] / 100.0, t[1] / 100.0, t[2] / 100.0));
    desc->poseTypes.push_back(_PoseType(type));
}

/// \p text as a prim name's words, "Fore" and "rz" to "Fore_rz".
std::string
_ProposedName(const RigExecNewPose &pose)
{
    std::string name = pose.driver.GetName();
    if (pose.controls.empty()) {
        return name + "_pose";
    }
    // The channel that moved most from its neighbors tells poses apart best.
    const RigExecControlValue *most = &pose.controls[0];
    for (const RigExecControlValue &control : pose.controls) {
        if (std::abs(control.value) > std::abs(most->value)) {
            most = &control;
        }
    }
    const std::string channel = most->property.GetName();
    const long value = std::lround(most->value);
    return TfMakeValidIdentifier(
        name + "_" + channel.substr(channel.rfind(':') + 1) + "_" +
        (value < 0 ? "m" : "") + std::to_string(std::labs(value)));
}

std::string
_UniqueName(const UsdStagePtr &stage, const SdfPathVector &parents,
            const std::string &name)
{
    std::string unique = name;
    const auto taken = [&] {
        for (const SdfPath &parent : parents) {
            if (stage->GetPrimAtPath(parent.AppendChild(TfToken(unique)))) {
                return true;
            }
        }
        return false;
    };
    for (int n = 1; taken(); ++n) {
        unique = name + "_" + std::to_string(n);
    }
    return unique;
}

struct _Plan {
    RigExecAddedPose added;
    TfToken type;
    /// The width of a new interpolator's Neutral pose.
    float neutralRadius = 0.0f;
};

_Plan
_PlanPose(const UsdStagePtr &stage, const SdfPath &rig,
          const RigExecNewPose &pose, const SdfPath &mover)
{
    const UsdPrim root = _Typed(stage, rig, _tRoot);
    const UsdPrim driver = stage->GetPrimAtPath(pose.driver);
    if (!driver || (driver.GetTypeName() != _tJoint &&
                    driver.GetTypeName() != _tControl)) {
        _Refuse(pose.driver, "is not a joint or control");
    }
    if (!pose.driver.HasPrefix(rig)) {
        _Refuse(pose.driver, "is not under " + rig.GetString());
    }
    const float length = pose.rotation.GetLength();
    if (!std::isfinite(length) || std::abs(length - 1.0f) > 1e-3f ||
        !std::isfinite(pose.translation.GetLengthSq())) {
        _Refuse(pose.driver, "has no usable rotation in this pose");
    }
    if (!pose.type.IsEmpty() && pose.type != "swing" && pose.type != "twist" &&
        pose.type != "whole") {
        throw std::invalid_argument(
            "pose type must be swing, twist or whole, got: " +
            pose.type.GetString());
    }
    for (const RigExecControlValue &control : pose.controls) {
        if (!stage->GetAttributeAtPath(control.property)) {
            _Refuse(control.property, "does not exist");
        }
    }

    _Plan plan;
    plan.type = pose.type;
    RigExecAddedPose &added = plan.added;
    added.interpolator =
        pose.interpolator.IsEmpty()
            ? RigExecFindPoseInterpolator(stage, rig, pose.driver)
            : pose.interpolator;
    added.newInterpolator = added.interpolator.IsEmpty();

    RigExecRbfSolverDesc desc;
    desc.twistAxis = RrVec3d(1, 0, 0);
    bool rigLogic = false;
    std::vector<UsdPrim> poses;
    if (added.newInterpolator) {
        added.interpolator =
            rig.AppendChild(TfToken("PoseInterpolators"))
                .AppendChild(TfToken(_UniqueName(
                    stage, {rig.AppendChild(TfToken("PoseInterpolators"))},
                    pose.driver.GetName())));
        if (plan.type.IsEmpty()) {
            plan.type = TfToken("whole");
        }
        _Append(&desc, GfQuatf(1.0f), GfVec3f(0.0f), plan.type);
    } else {
        const UsdPrim prim = _Typed(stage, added.interpolator, _tInterpolator);
        if (_RigOf(prim) != root) {
            _Refuse(added.interpolator, "is in another rig");
        }
        if (prim.IsInstanceProxy()) {
            _Refuse(added.interpolator, "is inside an instance");
        }
        const SdfPathVector drivers = _Targets(prim, _tDriver);
        if (drivers.size() != 1 || drivers[0] != pose.driver ||
            !_Targets(prim, _tDriverAttributes).empty()) {
            _Refuse(added.interpolator, "does not measure " +
                                            pose.driver.GetString() +
                                            " and nothing else");
        }
        if (!_Value(prim, _tEnabled, true)) {
            _Refuse(added.interpolator, "is disabled, so no pose of it fires");
        }
        const TfToken kernel = _Value(prim, _tKernel, TfToken("gaussian"));
        desc.kernel = kernel == "linear"        ? RigExecRbfKernel::Linear
                      : kernel == "exponential" ? RigExecRbfKernel::Exponential
                      : kernel == "cubic"       ? RigExecRbfKernel::Cubic
                      : kernel == "quintic"     ? RigExecRbfKernel::Quintic
                      : kernel == "multiquadric"
                          ? RigExecRbfKernel::Multiquadric
                      : kernel == "distance" ? RigExecRbfKernel::Distance
                                             : RigExecRbfKernel::Gaussian;
        const TfToken axis = _Value(prim, _tTwistAxis, TfToken("X"));
        desc.twistAxis = axis == "Y"   ? RrVec3d(0, 1, 0)
                         : axis == "Z" ? RrVec3d(0, 0, 1)
                                       : RrVec3d(1, 0, 0);
        desc.metric = _Value(prim, _tAngleMetric, TfToken("arc")) == "axis"
                          ? RigExecRbfMetric::Axis
                          : RigExecRbfMetric::Arc;
        desc.constantTerm = _Value(prim, _tConstantTerm, false);
        desc.enableRotation = _Value(prim, _tEnableRotation, true);
        desc.enableTranslation = _Value(prim, _tEnableTranslation, false);
        rigLogic = _Value(prim, _tSolver, TfToken("pose")) != "pose";
        TfToken shared;
        for (const UsdPrim &child : prim.GetChildren()) {
            if (child.GetTypeName() != _tPose ||
                !_Value(child, _tEnabled, true)) {
                continue;
            }
            const TfToken type = _Value(child, _tPoseType, TfToken("swing"));
            shared = poses.empty() || shared == type ? type : TfToken("whole");
            _Append(&desc, _Value(child, _tRotation, GfQuatf(1.0f)),
                    _Value(child, _tTranslation, GfVec3f(0.0f)), type);
            poses.push_back(child);
        }
        if (plan.type.IsEmpty()) {
            plan.type = shared.IsEmpty() ? TfToken("whole") : shared;
        }
    }

    // Where a pose of the same type stands within 1e-3 the solve has no
    // answer. A unit width Gaussian measures that in the solver's own metric.
    RigExecRbfSolverDesc probe = desc;
    _Append(&probe, pose.rotation, pose.translation, plan.type);
    probe.kernel = RigExecRbfKernel::Gaussian;
    probe.radius = probe.translationRadius = 1.0;
    probe.constantTerm = false;
    const RigExecRbfSolver metric(probe);
    std::vector<RigExecScratch> closeness;
    metric.Kernels(probe.poses.back(), &probe.translations.back(), &closeness);
    for (size_t i = 0; i + 1 < closeness.size(); ++i) {
        if (probe.poseTypes[i] == probe.poseTypes.back() &&
            closeness[i] > 1.0 - 1e-6) {
            _Refuse(poses.empty() ? pose.driver : poses[i].GetPath(),
                    poses.empty()
                        ? "stands at its rest, so there is no pose to add"
                        : "already stands at this pose");
        }
    }

    const SdfPath shapes = rig.AppendChild(TfToken("BlendInputs"));
    added.pose = added.interpolator.AppendChild(TfToken(
        _UniqueName(stage,
                    mover.IsEmpty() ? SdfPathVector{added.interpolator}
                                    : SdfPathVector{added.interpolator, shapes},
                    pose.name.empty() ? _ProposedName(pose) : pose.name)));
    if (rigLogic) {
        return plan;
    }
    if (desc.constantTerm) {
        // rigExec:rotationRadius: a share of half a turn, doubled for a twist
        // pose, and the whole of it for a distance kernel.
        const double turn = plan.type == "twist" ? 2.0 * M_PI : M_PI;
        added.rotationRadius =
            float(desc.kernel == RigExecRbfKernel::Distance ? turn
                                                            : turn * _kFalloff);
        for (const RrVec3d &other : probe.translations) {
            const GfVec3d gap = GfVec3d(other[0], other[1], other[2]) * 100.0 -
                                GfVec3d(pose.translation);
            added.translationRadius =
                std::max(added.translationRadius, float(gap.GetLength()));
        }
        return plan;
    }
    probe = desc;
    _Append(&probe, pose.rotation, pose.translation, plan.type);
    const RigExecRbfSolver fitted = RigExecRbfFitWidth(probe);
    const auto width = [](const std::vector<RigExecScratch> &radii,
                          RigExecScratch common, size_t index) {
        return float(index < radii.size() ? radii[index] : common);
    };
    const size_t last = probe.poses.size() - 1;
    added.rotationRadius = width(fitted.GetRadii(), fitted.GetRadius(), last);
    if (desc.enableTranslation) {
        added.translationRadius =
            100.0f * width(fitted.GetTranslationRadii(),
                           fitted.GetTranslationRadius(), last);
    }
    plan.neutralRadius = width(fitted.GetRadii(), fitted.GetRadius(), 0);
    if (!(added.rotationRadius > 0.0f) && !(added.translationRadius > 0.0f)) {
        _Refuse(added.interpolator, "has no width that fits its poses");
    }
    return plan;
}

/// The words of a name: split at '_' and where a capital starts a new one.
std::vector<std::string>
_Words(const std::string &name)
{
    std::vector<std::string> words(1);
    const auto kind = [](char c) {
        const unsigned char u = static_cast<unsigned char>(c);
        return std::isupper(u) ? 2 : std::islower(u) ? 1 : 0;
    };
    for (size_t i = 0; i < name.size(); ++i) {
        const bool starts =
            i > 0 && (kind(name[i]) == 0 || kind(name[i - 1]) == 0 ||
                      (kind(name[i]) == 2 &&
                       (kind(name[i - 1]) == 1 ||
                        (i + 1 < name.size() && kind(name[i + 1]) == 1))));
        if (starts) {
            words.emplace_back();
        }
        words.back() += name[i];
    }
    return words;
}

/// \p name with its side word turned to the other side, or empty.
std::string
_OtherSideName(const std::string &name)
{
    static const std::pair<const char *, const char *> sides[] = {
        {"L", "R"},        {"l", "r"},   {"Left", "Right"}, {"left", "right"},
        {"LEFT", "RIGHT"}, {"lf", "rt"}, {"Lf", "Rt"},      {"LF", "RT"}};
    std::string out;
    bool turned = false;
    for (std::string word : _Words(name)) {
        for (const auto &[left, right] : sides) {
            if (word == left || word == right) {
                word = word == left ? right : left;
                turned = true;
                break;
            }
        }
        out += word;
    }
    return turned ? out : std::string();
}

} // namespace

RigExecPoseGoal
RigExecReadPoseGoal(const UsdStagePtr &stage, const SdfPath &pose, float amount)
{
    const UsdPrim prim = _Typed(stage, pose, _tPose);
    if (!std::isfinite(amount)) {
        _Refuse(pose, "needs a finite amount");
    }
    const SdfPathVector controls = _Targets(prim, _tPoseControls);
    const VtDoubleArray values =
        _Value(prim, _tPoseControlValues, VtDoubleArray());
    if (controls.empty()) {
        _Refuse(pose, "does not say which controls reach it "
                      "(rigExec:poseControls is empty)");
    }
    if (controls.size() != values.size()) {
        _Refuse(pose, "names " + std::to_string(controls.size()) +
                          " controls and " + std::to_string(values.size()) +
                          " values");
    }
    const std::set<SdfPath> moved = _Moved(_RigOf(prim));
    RigExecPoseGoal goal;
    for (size_t i = 0; i < controls.size(); ++i) {
        const std::string why = _Driven(stage, moved, controls[i]);
        if (!why.empty()) {
            goal.refused.emplace_back(controls[i], why);
            continue;
        }
        const double rest = _Rest(stage->GetAttributeAtPath(controls[i]));
        const double full = values.AsConst()[i];
        goal.values.push_back(
            {controls[i],
             amount == 1.0f ? full : rest + double(amount) * (full - rest)});
    }
    return goal;
}

std::vector<RigExecControlValue>
RigExecGoToPose(const UsdStagePtr &stage, const SdfPath &pose, float amount,
                UsdTimeCode time)
{
    RigExecPoseGoal goal = RigExecReadPoseGoal(stage, pose, amount);
    const auto sampled = [&](const UsdAttribute &attribute) {
        return !time.IsDefault() && attribute.GetNumTimeSamples() > 0;
    };
    SdfPathVector prims;
    for (const RigExecControlValue &control : goal.values) {
        const UsdAttribute attribute =
            stage->GetAttributeAtPath(control.property);
        const char *why = nullptr;
        if (attribute.GetPrim().IsInstanceProxy()) {
            why = "is inside an instance";
        } else if (attribute.HasSpline()) {
            why = "is animated by a spline";
        } else if (attribute.ValueMightBeTimeVarying() && !sampled(attribute)) {
            why = "is animated, so setting it needs a time";
        }
        if (why) {
            goal.refused.emplace_back(control.property, why);
        }
        prims.push_back(control.property.GetPrimPath());
    }
    if (!goal.refused.empty()) {
        _Refuse(goal.refused[0].first, goal.refused[0].second);
    }
    std::sort(prims.begin(), prims.end());
    prims.erase(std::unique(prims.begin(), prims.end()), prims.end());
    RigExecStageEdit edit(stage, prims);
    {
        SdfChangeBlock block;
        for (const RigExecControlValue &control : goal.values) {
            const UsdAttribute attribute =
                stage->GetAttributeAtPath(control.property);
            const VtValue value = VtValue::CastToTypeid(
                VtValue(control.value),
                attribute.GetTypeName().GetType().GetTypeid());
            if (!attribute.Set(value, sampled(attribute)
                                          ? time
                                          : UsdTimeCode::Default())) {
                throw std::runtime_error("could not set " +
                                         control.property.GetString());
            }
        }
    }
    for (const RigExecControlValue &control : goal.values) {
        double held = 0.0;
        VtValue value;
        if (stage->GetAttributeAtPath(control.property).Get(&value, time) &&
            value.CanCast<double>()) {
            held = value.Cast<double>().UncheckedGet<double>();
        }
        if (!GfIsClose(held, control.value,
                       1e-5 * std::max(1.0, std::abs(control.value)))) {
            _Refuse(control.property,
                    "a stronger layer than the edit target's holds it");
        }
    }
    edit.Keep();
    return goal.values;
}

SdfPath
RigExecFindPoseInterpolator(const UsdStagePtr &stage, const SdfPath &rig,
                            const SdfPath &driver)
{
    for (const UsdPrim &prim : UsdPrimRange(_Typed(stage, rig, _tRoot))) {
        if (prim.GetTypeName() == _tInterpolator &&
            _Targets(prim, _tDriver) == SdfPathVector{driver} &&
            _Targets(prim, _tDriverAttributes).empty()) {
            return prim.GetPath();
        }
    }
    return SdfPath();
}

RigExecAddedPose
RigExecProposePose(const UsdStagePtr &stage, const SdfPath &rig,
                   const RigExecNewPose &pose)
{
    return _PlanPose(stage, rig, pose, SdfPath()).added;
}

RigExecAddedPose
RigExecAddPose(const UsdStagePtr &stagePtr, const SdfPath &rig,
               const RigExecNewPose &pose, const SdfPath &mover)
{
    if (!stagePtr || !stagePtr->GetEditTarget().IsValid() ||
        !stagePtr->GetEditTarget().GetLayer()->PermissionToEdit()) {
        throw std::invalid_argument("adding a pose needs a stage whose edit "
                                    "target can be written");
    }
    const UsdStageRefPtr stage = TfCreateRefPtrFromProtectedWeakPtr(stagePtr);
    _Plan plan = _PlanPose(stage, rig, pose, mover);
    RigExecAddedPose &added = plan.added;
    RigExecStageEdit edit(stage, {rig});

    RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, rig);
    if (added.newInterpolator) {
        RigExecPoseInterpolatorHandle handle = builder.AddPoseInterpolator(
            added.interpolator.GetName(), pose.driver);
        added.interpolator = handle.GetPath();
        RigExecPoseHandle neutral = handle.AddPose("Neutral");
        neutral.SetPoseType(plan.type);
        neutral.SetRotation(GfQuatf(1.0f));
        neutral.SetRadii(plan.neutralRadius);
    }
    RigExecPoseHandle handle =
        RigExecPoseInterpolatorHandle(stage, added.interpolator)
            .AddPose(added.pose.GetName());
    added.pose = handle.GetPath();
    handle.SetPoseType(plan.type);
    handle.SetRotation(pose.rotation);
    handle.SetTranslation(pose.translation);
    handle.SetRadii(added.rotationRadius, added.translationRadius);
    if (!pose.controls.empty()) {
        std::vector<SdfPath> properties;
        std::vector<double> values;
        for (const RigExecControlValue &control : pose.controls) {
            properties.push_back(control.property);
            values.push_back(control.value);
        }
        handle.SetPoseControls(properties, values);
    }
    if (!mover.IsEmpty()) {
        added.shape = RigExecCreateShape(stage, mover, added.pose.GetName());
        RigExecDriveShape(stage, added.shape, handle.GetWeightOutput());
    }
    edit.Keep();
    return added;
}

RigExecJointControls
RigExecFindJointControls(const UsdStagePtr &stage, const SdfPath &rig,
                         const SdfPath &joint)
{
    const UsdPrim root = _Typed(stage, rig, _tRoot);
    const UsdPrim prim = stage->GetPrimAtPath(joint);
    if (!prim) {
        _Refuse(joint, "does not exist");
    }
    const std::set<SdfPath> moved = _Moved(root);
    RigExecJointControls found;
    const auto add = [&](const SdfPath &property) {
        const bool rotation =
            std::find(std::begin(_tRotationAvars), std::end(_tRotationAvars),
                      property.GetNameToken()) != std::end(_tRotationAvars);
        if (rotation && _Driven(stage, moved, property).empty() &&
            std::find(found.properties.begin(), found.properties.end(),
                      property) == found.properties.end()) {
            found.properties.push_back(property);
        }
    };
    const auto done = [&](const char *source) {
        if (!found.properties.empty()) {
            found.source = source;
        }
        return !found.properties.empty();
    };
    bool solved = false;
    SdfPathVector solverControls;
    for (const UsdPrim &node : UsdPrimRange(root)) {
        if (node.GetTypeName() == _tPose &&
            node.GetParent().GetTypeName() == _tInterpolator &&
            _Targets(node.GetParent(), _tDriver) == SdfPathVector{joint}) {
            for (const SdfPath &control : _Targets(node, _tPoseControls)) {
                add(control);
            }
        }
        const SdfPathVector joints = _Targets(node, _tJoints);
        const auto at = std::find(joints.begin(), joints.end(), joint);
        if (at != joints.end()) {
            solved = true;
            const SdfPathVector controls = _Targets(node, _tControls);
            if (controls.size() == joints.size()) {
                solverControls.push_back(controls[size_t(at - joints.begin())]);
            }
        }
    }
    if (done("pose")) {
        return found;
    }
    for (const SdfPath &control : solverControls) {
        for (const TfToken &avar : _tRotationAvars) {
            add(control.GetPrimPath().AppendProperty(avar));
        }
    }
    if (done("solver") || solved) {
        return found;
    }
    for (const TfToken &avar : _tRotationAvars) {
        add(joint.AppendProperty(avar));
    }
    done("joint");
    return found;
}

SdfPath
RigExecFindOtherSide(const UsdStagePtr &stage, const SdfPath &path)
{
    const UsdPrim prim =
        stage && path.IsPrimPath() ? stage->GetPrimAtPath(path) : UsdPrim();
    if (!prim) {
        _Refuse(path, "is not a prim");
    }
    if (_OtherSideName(path.GetName()).empty()) {
        return SdfPath();
    }
    // Each parent on its own side first, then on the other.
    SdfPath other = SdfPath::AbsoluteRootPath();
    for (const SdfPath &prefix : path.GetPrefixes()) {
        const std::string turned = _OtherSideName(prefix.GetName());
        const SdfPath same = other.AppendChild(prefix.GetNameToken());
        const SdfPath swapped =
            turned.empty() ? SdfPath() : other.AppendChild(TfToken(turned));
        const bool leaf = prefix == path;
        if (!swapped.IsEmpty() && stage->GetPrimAtPath(swapped)) {
            other = swapped;
        } else if (!leaf && stage->GetPrimAtPath(same)) {
            other = same;
        } else {
            return SdfPath();
        }
    }
    const UsdPrim partner = stage->GetPrimAtPath(other);
    return partner.GetTypeName() == prim.GetTypeName() ? other : SdfPath();
}

} // namespace rigExec
