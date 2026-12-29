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
#include "pxr/base/work/loops.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace rigExec {

namespace {

const TfToken _tRoot(SchemaTypeName::RigExecRoot);
const TfToken _tPose(SchemaTypeName::RigExecPose);
const TfToken _tInterpolator(SchemaTypeName::RigExecPoseInterpolator);
const TfToken _tJoint(SchemaTypeName::RigExecJoint);
const TfToken _tControl(SchemaTypeName::RigExecControl);
const TfToken _tMover(SchemaTypeName::RigExecBlendShapeMover);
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

const TfToken _tRotationRadius(SchemaAttrText::rigExecRotationRadius);
const TfToken _tTranslationRadius(SchemaAttrText::rigExecTranslationRadius);
const TfToken _tNormalize(SchemaAttrText::rigExecNormalize);
const TfToken _tRegularization(SchemaAttrText::rigExecRegularization);
const TfToken _tNegative(SchemaAttrText::rigExecAllowNegativeWeights);

/// rigExec:falloff's default, and the share a fitted width stands for.
constexpr float _kFalloff = 0.3f;

/// How near poses must stand to be one: a degree, or a millimeter.
constexpr double _kSameAngle = M_PI / 180.0;
constexpr double _kSameGap = 1e-3;

/// How much more a pose may change its neighbors than at its narrowest.
constexpr double _kSpill = 0.05;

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

/// What a pose beside others changes of their weights, by its widths.
class _Neighbors {
public:
    /// \p added's last pose is the new one, and \p radii and \p gaps are the
    /// widths of the others. Where \p metric finds it nearer than \p nearest,
    /// the closest of the others, it is meant to take over, so that does not
    /// count.
    _Neighbors(const RigExecRbfSolverDesc &added,
               const RigExecRbfSolver &metric, RigExecScratch nearest,
               std::vector<RigExecScratch> radii,
               std::vector<RigExecScratch> gaps, bool negative)
        : _added(added), _radii(std::move(radii)), _gaps(std::move(gaps)),
          _negative(negative)
    {
        if (_radii.empty()) {
            return;
        }
        const RigExecRbfSolver before = _Solve(_radii, _gaps);
        // The ways between any two poses, the rest among them.
        RigExecRbfSolverDesc ways = added;
        _Append(&ways, GfQuatf(1.0f), GfVec3f(0.0f), TfToken("whole"));
        const RigExecRbfSolver walk(ways);
        constexpr int kSteps = 16;
        std::vector<RigExecScratch> closeness;
        for (size_t a = 0; a < ways.poses.size(); ++a) {
            for (size_t b = a + 1; b < ways.poses.size(); ++b) {
                for (int step = 0; step <= kSteps; ++step) {
                    _Place place;
                    walk.Walk(a, b, double(step) / kSteps, &place.euler,
                              &place.translation);
                    metric.Kernels(place.euler, _Moved(place), &closeness);
                    if (closeness.back() > nearest) {
                        continue;
                    }
                    before.EvaluateScratch(place.euler, _Moved(place),
                                           &place.was, negative);
                    _places.push_back(std::move(place));
                }
            }
        }
    }

    /// The most it changes the weight of another with these widths, and
    /// which one.
    double Change(RigExecScratch radius, RigExecScratch gap,
                  size_t *which = nullptr) const
    {
        std::vector<RigExecScratch> radii = _radii, gaps = _gaps, is;
        radii.push_back(radius);
        gaps.push_back(gap);
        const RigExecRbfSolver after = _Solve(radii, gaps);
        double most = 0.0;
        for (const _Place &place : _places) {
            after.EvaluateScratch(place.euler, _Moved(place), &is, _negative);
            for (size_t k = 0; k < std::min(place.was.size(), _radii.size());
                 ++k) {
                double change = std::abs(double(is[k] - place.was[k]));
                if (!std::isfinite(change)) {
                    change = std::numeric_limits<double>::infinity();
                }
                if (change > most) {
                    most = change;
                    if (which) {
                        *which = k;
                    }
                }
            }
        }
        return most;
    }

private:
    struct _Place {
        RrVec3d euler, translation;
        /// The weights of the others without the new pose.
        std::vector<RigExecScratch> was;
    };

    const RrVec3d *_Moved(const _Place &place) const
    {
        return _added.enableTranslation ? &place.translation : nullptr;
    }

    /// Solves as many of the poses as there are widths.
    RigExecRbfSolver _Solve(const std::vector<RigExecScratch> &radii,
                            const std::vector<RigExecScratch> &gaps) const
    {
        RigExecRbfSolverDesc desc = _added;
        desc.poses.resize(radii.size());
        desc.poseTypes.resize(radii.size());
        desc.translations.resize(desc.enableTranslation ? radii.size() : 0);
        RigExecRbfSolver solver(desc);
        solver.SetSolvedTable(
            radii,
            desc.enableTranslation ? gaps : std::vector<RigExecScratch>(), {});
        solver.Solve();
        return solver;
    }

    RigExecRbfSolverDesc _added;
    std::vector<RigExecScratch> _radii, _gaps;
    bool _negative;
    std::vector<_Place> _places;
};

/// Narrows the widths \p radius and \p gap of a new pose, as far as its
/// neighbors need it and no further than \p leastRadius and \p leastGap: what
/// it changes of them at those is its own to take, and _kSpill more is let
/// be.
void
_NarrowBeside(const _Neighbors &neighbors, float leastRadius, float leastGap,
              float *radius, float *gap)
{
    leastRadius = std::min(leastRadius, *radius);
    leastGap = std::min(leastGap, *gap);
    const auto at = [](float least, float full, double share) {
        // In equal ratios: a tenth matters as much to a narrow pose as to a
        // wide one.
        return least > 0.0f && share < 1.0
                   ? float(least * std::pow(double(full) / least, share))
                   : full;
    };
    const auto change = [&](double share) {
        return neighbors.Change(at(leastRadius, *radius, share),
                                at(leastGap, *gap, share) / 100.0);
    };
    if (!(leastRadius < *radius) && !(leastGap < *gap)) {
        return;
    }
    const double most = change(0.0) + _kSpill;
    if (change(1.0) <= most) {
        return;
    }
    double kept = 0.0, wide = 1.0;
    for (int halving = 0; halving < 6; ++halving) {
        const double share = 0.5 * (kept + wide);
        (change(share) <= most ? kept : wide) = share;
    }
    *radius = at(leastRadius, *radius, kept);
    *gap = at(leastGap, *gap, kept);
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
    std::set<SdfPath> named;
    for (const RigExecControlValue &control : pose.controls) {
        if (!stage->GetAttributeAtPath(control.property)) {
            _Refuse(control.property, "does not exist");
        }
        if (!named.insert(control.property).second) {
            _Refuse(control.property, "is given twice");
        }
    }
    if (!mover.IsEmpty()) {
        const UsdPrim shapes = _Typed(stage, mover, _tMover);
        if (_RigOf(shapes) != root) {
            _Refuse(mover, "is in another rig");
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
    bool negative = true;
    std::vector<UsdPrim> poses;
    std::vector<RigExecScratch> radii, gaps;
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
        desc.normalize = _Value(prim, _tNormalize, true);
        desc.regularization = _Value(prim, _tRegularization, 0.0f);
        negative = _Value(prim, _tNegative, true);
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
            radii.push_back(_Value(child, _tRotationRadius, 0.0f));
            gaps.push_back(_Value(child, _tTranslationRadius, 0.0f) / 100.0);
        }
        if (plan.type.IsEmpty()) {
            plan.type = shared.IsEmpty() ? TfToken("whole") : shared;
        }
    }

    // Two poses of one type at one place cannot be told apart, and near it
    // they fight over the rig. A Gaussian measures that in the solver's own
    // metric, with widths that make a degree and a millimeter weigh the same.
    RigExecRbfSolverDesc probe = desc;
    _Append(&probe, pose.rotation, pose.translation, plan.type);
    probe.kernel = RigExecRbfKernel::Gaussian;
    probe.radius = 1.0;
    probe.translationRadius = _kSameGap / _kSameAngle;
    probe.constantTerm = false;
    const RigExecRbfSolver metric(probe);
    std::vector<RigExecScratch> closeness;
    metric.Kernels(probe.poses.back(), &probe.translations.back(), &closeness);
    RigExecScratch nearest = 0.0;
    for (size_t i = 0; i + 1 < closeness.size(); ++i) {
        nearest = std::max(nearest, closeness[i]);
        if (probe.poseTypes[i] == probe.poseTypes.back() &&
            closeness[i] > std::exp(-_kSameAngle * _kSameAngle)) {
            _Refuse(poses.empty() ? pose.driver : poses[i].GetPath(),
                    poses.empty()
                        ? "stands at its rest, so there is no pose to add"
                        : "already stands at this pose");
        }
    }

    // The shape is the mover's child and has the pose's name.
    added.pose = added.interpolator.AppendChild(TfToken(
        _UniqueName(stage,
                    mover.IsEmpty() ? SdfPathVector{added.interpolator}
                                    : SdfPathVector{added.interpolator, mover},
                    pose.name.empty() ? _ProposedName(pose) : pose.name)));
    if (rigLogic) {
        added.largestChange = poses.empty() ? 0.0f : -1.0f;
        return plan;
    }
    probe = desc;
    _Append(&probe, pose.rotation, pose.translation, plan.type);
    const _Neighbors neighbors(probe, metric, nearest, std::move(radii),
                               std::move(gaps), negative);
    const auto measureChange = [&] {
        if (poses.empty()) {
            return;
        }
        size_t which = 0;
        added.largestChange = float(neighbors.Change(
            added.rotationRadius, added.translationRadius / 100.0, &which));
        added.mostChanged = poses[which].GetPath();
    };
    // Half the distance to the nearest pose: a radius, and centimeters.
    const auto half = [&](const RigExecRbfSolver &solver) {
        const std::vector<RigExecScratch> turns = solver.Spacing();
        const std::vector<RigExecScratch> moves = solver.TranslationSpacing();
        return std::make_pair(turns.empty() ? 0.0f : float(0.5 * turns.back()),
                              moves.empty() ? 0.0f
                                            : float(50.0 * moves.back()));
    };
    const bool beside = !poses.empty() && !RigExecRbfKernelGrows(desc.kernel);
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
        if (beside) {
            const auto [turn, move] = half(RigExecRbfSolver(probe));
            _NarrowBeside(neighbors, turn > 0.0f ? turn : added.rotationRadius,
                          move > 0.0f ? move : added.translationRadius,
                          &added.rotationRadius, &added.translationRadius);
        }
        measureChange();
        return plan;
    }
    // The widths it tries, each on its own, at once: the same fit sooner.
    const RigExecRbfSolver fitted = RigExecRbfFitWidth(
        probe, nullptr, RigExecRbfCoverageFloor,
        [](size_t count, const std::function<void(size_t)> &tryAt) {
            WorkParallelForN(
                count,
                [&tryAt](size_t begin, size_t end) {
                    for (size_t index = begin; index < end; ++index) {
                        tryAt(index);
                    }
                },
                1);
        });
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
    if (beside) {
        // The others keep the widths they were fitted with, so one as wide
        // beside them would take over their ground.
        const auto [turn, move] = half(fitted);
        if (turn > 0.0f) {
            added.rotationRadius = std::min(added.rotationRadius, turn);
        }
        if (move > 0.0f) {
            added.translationRadius = std::min(added.translationRadius, move);
        }
    }
    measureChange();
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
RigExecReadPoseGoal(const UsdStagePtr &stage, const SdfPath &pose, float amount,
                    const std::vector<RigExecControlValue> &rests)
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
        double rest = _Rest(stage->GetAttributeAtPath(controls[i]));
        for (const RigExecControlValue &given : rests) {
            rest = given.property == controls[i] ? given.value : rest;
        }
        const double full = values.AsConst()[i];
        goal.values.push_back(
            {controls[i],
             amount == 1.0f ? full : rest + double(amount) * (full - rest)});
    }
    return goal;
}

void
RigExecSetControls(const UsdStagePtr &stage,
                   const std::vector<RigExecControlValue> &values,
                   UsdTimeCode time)
{
    if (!stage || !stage->GetEditTarget().IsValid() ||
        !stage->GetEditTarget().GetLayer()->PermissionToEdit()) {
        throw std::invalid_argument("setting controls needs a stage whose edit "
                                    "target can be written");
    }
    struct _Edit {
        UsdAttribute attribute;
        double value;
        /// At a time, the samples to bring along from the layers that hold
        /// them: one sample in the edit target would hide them all.
        bool sampled = false;
        std::vector<std::pair<double, VtValue>> keys;
    };
    const SdfLayerHandle &layer = stage->GetEditTarget().GetLayer();
    std::vector<_Edit> edits;
    SdfPathVector prims;
    std::map<SdfPath, std::set<SdfPath>> moved;
    for (const RigExecControlValue &control : values) {
        const UsdAttribute attribute =
            stage->GetAttributeAtPath(control.property);
        if (!attribute) {
            _Refuse(control.property, "does not exist");
        }
        const UsdPrim rig = _RigOf(attribute.GetPrim());
        if (!moved.count(rig.GetPath())) {
            moved[rig.GetPath()] = _Moved(rig);
        }
        const std::string why =
            _Driven(stage, moved[rig.GetPath()], control.property);
        if (!why.empty()) {
            _Refuse(control.property, why);
        }
        if (!std::isfinite(control.value)) {
            _Refuse(control.property, "needs a finite value");
        }
        if (attribute.GetPrim().IsInstanceProxy()) {
            _Refuse(control.property, "is inside an instance");
        }
        if (attribute.HasSpline()) {
            _Refuse(control.property, "is animated by a spline");
        }
        _Edit edit{attribute, control.value};
        std::vector<double> times;
        attribute.GetTimeSamples(&times);
        // A single sample holds the value for all time, and a default under it
        // shows nowhere.
        if (!times.empty() || attribute.ValueMightBeTimeVarying()) {
            if (time.IsDefault()) {
                _Refuse(control.property,
                        "is animated, so setting it needs a time");
            }
            if (attribute.GetResolveInfo(time).GetSource() ==
                UsdResolveInfoSourceValueClips) {
                _Refuse(control.property, "is animated by value clips");
            }
            edit.sampled = true;
            const SdfPath spec = RigExecEditSpecPath(stage, control.property);
            if (layer->GetNumTimeSamplesForPath(spec) == 0) {
                for (double at : times) {
                    VtValue key;
                    if (!attribute.Get(&key, at)) {
                        key = VtValue(SdfValueBlock());
                    }
                    edit.keys.emplace_back(at, key);
                }
            }
        }
        prims.push_back(control.property.GetPrimPath());
        edits.push_back(std::move(edit));
    }
    std::sort(prims.begin(), prims.end());
    prims.erase(std::unique(prims.begin(), prims.end()), prims.end());
    RigExecStageEdit undo(stage, prims);
    {
        SdfChangeBlock block;
        for (const _Edit &edit : edits) {
            const VtValue value = VtValue::CastToTypeid(
                VtValue(edit.value),
                edit.attribute.GetTypeName().GetType().GetTypeid());
            bool ok = true;
            for (const auto &[at, key] : edit.keys) {
                ok = ok && edit.attribute.Set(key, at);
            }
            if (!ok ||
                !edit.attribute.Set(
                    value, edit.sampled ? time : UsdTimeCode::Default())) {
                throw std::runtime_error("could not set " +
                                         edit.attribute.GetPath().GetString());
            }
        }
    }
    for (const _Edit &edit : edits) {
        double held = 0.0;
        VtValue value;
        if (edit.attribute.Get(&value, time) && value.CanCast<double>()) {
            held = value.Cast<double>().UncheckedGet<double>();
        }
        if (!GfIsClose(held, edit.value,
                       1e-5 * std::max(1.0, std::abs(edit.value)))) {
            _Refuse(edit.attribute.GetPath(),
                    "a stronger layer than the edit target's holds it");
        }
    }
    undo.Keep();
}

std::vector<RigExecControlValue>
RigExecGoToPose(const UsdStagePtr &stage, const SdfPath &pose, float amount,
                UsdTimeCode time, const std::vector<RigExecControlValue> &rest)
{
    const RigExecPoseGoal goal = RigExecReadPoseGoal(stage, pose, amount, rest);
    if (!goal.refused.empty()) {
        _Refuse(goal.refused[0].first, goal.refused[0].second);
    }
    RigExecSetControls(stage, goal.values, time);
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
                   const RigExecNewPose &pose, const SdfPath &mover)
{
    return _PlanPose(stage, rig, pose, mover).added;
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
    RigExecOneEdit once(stagePtr);
    const UsdStageRefPtr stage =
        TfCreateRefPtrFromProtectedWeakPtr(once.GetStage());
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
    once.Commit();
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
    // One walk of the rig, which is thousands of prims on a character, for
    // what its movers write and for what poses and solvers say of the joint;
    // each prim is read on its own, so they are read at once.
    struct Said {
        SdfPathVector moves, poseControls;
        SdfPath solverControl;
        bool solves = false;
    };
    const UsdPrimRange range(root);
    const std::vector<UsdPrim> nodes(range.begin(), range.end());
    std::vector<Said> said(nodes.size());
    WorkParallelForN(nodes.size(), [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            const UsdPrim &node = nodes[i];
            Said &of = said[i];
            of.moves = _Targets(node, _tMoves);
            if (node.GetTypeName() == _tPose &&
                node.GetParent().GetTypeName() == _tInterpolator &&
                _Targets(node.GetParent(), _tDriver) == SdfPathVector{joint}) {
                of.poseControls = _Targets(node, _tPoseControls);
            }
            const SdfPathVector joints = _Targets(node, _tJoints);
            const auto at = std::find(joints.begin(), joints.end(), joint);
            if (at != joints.end()) {
                of.solves = true;
                const SdfPathVector controls = _Targets(node, _tControls);
                if (controls.size() == joints.size()) {
                    of.solverControl = controls[size_t(at - joints.begin())];
                }
            }
        }
    });
    std::set<SdfPath> moved;
    for (const Said &of : said) {
        for (const SdfPath &target : of.moves) {
            if (target.IsPropertyPath()) {
                moved.insert(target);
            }
        }
    }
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
    for (const Said &of : said) {
        for (const SdfPath &control : of.poseControls) {
            add(control);
        }
        if (of.solves) {
            solved = true;
            if (!of.solverControl.IsEmpty()) {
                solverControls.push_back(of.solverControl);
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
