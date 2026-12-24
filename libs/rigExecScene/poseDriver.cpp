// Where a joint or control stands at an evaluated pose. See poseDriver.h for
// the contract.
#include "poseDriver.h"
#include "authoredRestSpace.h"

#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primDefinition.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rigExec {

namespace {

/// Sets \p pose's overrides on an evaluator and puts back what stood.
class _Overrides {
public:
    explicit _Overrides(RigExecRigEvaluator &evaluator)
        : _evaluator(evaluator), _held(evaluator.GetInteractiveOverrides())
    {
    }
    ~_Overrides()
    {
        _evaluator.SetInteractiveOverrides(_held);
    }
    void Set(const RigExecSculptPose &pose)
    {
        std::vector<RigExecValueOverride> overrides;
        for (const auto &[path, value] : pose.overrides) {
            RigExecValueOverride entry;
            entry.prim = path.GetPrimPath();
            entry.attribute = path.GetNameToken();
            entry.value = value;
            overrides.push_back(std::move(entry));
        }
        _evaluator.SetInteractiveOverrides(std::move(overrides));
    }

private:
    RigExecRigEvaluator &_evaluator;
    const std::vector<RigExecValueOverride> _held;
};

} // namespace

RigExecDriverReading
RigExecMeasureDriver(const UsdStagePtr &stage, const SdfPath &driver,
                     const RigExecRigPose &result)
{
    RigExecDriverReading out;
    const auto refuse = [&](const std::string &why) {
        out.reason = driver.GetString() + why;
        return out;
    };
    const RigExecPoseFrameReader frames(result);
    const auto published = [&](const UsdPrim &prim) {
        return prim.GetTypeName() == SchemaTypeName::RigExecJoint ||
               prim.GetTypeName() == SchemaTypeName::RigExecControl;
    };
    // Where a joint or control stands, and where its rest is.
    const auto read = [&](const UsdPrim &prim, RigExecPointFrame *stands,
                          RigExecPointFrame *rest) {
        const RigExecFrameDomain domain =
            prim.GetTypeName() == SchemaTypeName::RigExecJoint
                ? RigExecFrameDomain::JointFrameFinal
                : RigExecFrameDomain::ControlFrame;
        size_t index = 0;
        bool rigid = false;
        if (!frames.FindIndex(domain, prim.GetPath(), &index)) {
            return false;
        }
        *stands = frames.GetPointFrame(domain, index);
        const GfMatrix4d at =
            RigExecAuthoredGuideRestSpace(prim, UsdTimeCode::Default(), &rigid);
        rest->points = {
            at.Transform(GfVec3d(0, 0, 0)), at.Transform(GfVec3d(1, 0, 0)),
            at.Transform(GfVec3d(0, 1, 0)), at.Transform(GfVec3d(0, 0, 1))};
        rest->flags = RigExecPointFrameValid;
        return rigid;
    };
    const UsdPrim prim = stage ? stage->GetPrimAtPath(driver) : UsdPrim();
    if (!prim || !published(prim)) {
        return refuse(" is not a joint or control");
    }
    RigExecPointFrame stands, rest, parentStands, parentRest;
    if (!result.valid || !read(prim, &stands, &rest)) {
        return refuse(" has no frame at this pose");
    }
    UsdPrim parent = prim.GetParent();
    while (parent && !published(parent)) {
        parent = parent.GetParent();
    }
    if (parent && !read(parent, &parentStands, &parentRest)) {
        return refuse(": its parent " + parent.GetPath().GetString() +
                      " has no frame at this pose");
    }
    GfQuatd q(1.0), restQ(1.0), parentQ(1.0), parentRestQ(1.0);
    GfVec3d moved(0.0);
    if (!RigExecFrameRotation(stands, &q) ||
        !RigExecFrameRotation(rest, &restQ) ||
        (parent && (!RigExecFrameRotation(parentStands, &parentQ) ||
                    !RigExecFrameRotation(parentRest, &parentRestQ))) ||
        !RigExecFrameTranslation(stands, rest, parent ? &parentStands : nullptr,
                                 parent ? &parentRest : nullptr, &moved)) {
        return refuse(" is scaled or sheared flat at this pose");
    }
    GfQuatd turned = ((parentRestQ.GetInverse() * restQ).GetInverse() *
                      (parentQ.GetInverse() * q))
                         .GetNormalized();
    if (turned.GetReal() < 0.0) {
        turned = -turned;
    }
    out.ok = true;
    out.rotation = GfQuatf(turned);
    out.translation = GfVec3f(moved);
    out.angle = float(2.0 * std::acos(std::min(1.0, turned.GetReal())));
    return out;
}

SdfPath
RigExecFindTurnedJoint(RigExecRigEvaluator &evaluator, const UsdStagePtr &stage,
                       const SdfPathVector &controls,
                       const RigExecSculptPose &pose)
{
    if (!stage) {
        return SdfPath();
    }
    RigExecSculptPose rested = pose;
    for (const SdfPath &control : controls) {
        const UsdAttribute attribute = stage->GetAttributeAtPath(control);
        VtValue rest;
        if (!attribute) {
            throw std::invalid_argument(control.GetString() +
                                        " does not exist");
        }
        if (!attribute.GetPrim().GetPrimDefinition().GetAttributeFallbackValue(
                attribute.GetName(), &rest)) {
            rest = VtValue(0.0);
        }
        rested.overrides.emplace_back(control, rest);
    }
    _Overrides overrides(evaluator);
    overrides.Set(pose);
    const RigExecRigPose there = evaluator.Evaluate(pose.time);
    overrides.Set(rested);
    const RigExecRigPose before = evaluator.Evaluate(pose.time);
    const RigExecPoseFrameReader frames(there);
    SdfPath turned;
    // Below this a joint only follows, within rounding.
    double most = 1e-3;
    const size_t count = frames.GetCount(RigExecFrameDomain::JointFrameFinal);
    for (size_t i = 0; i < count; ++i) {
        const SdfPath &joint =
            frames.GetPath(RigExecFrameDomain::JointFrameFinal, i);
        const RigExecDriverReading a =
            RigExecMeasureDriver(stage, joint, there);
        const RigExecDriverReading b =
            RigExecMeasureDriver(stage, joint, before);
        if (!a.ok || !b.ok) {
            continue;
        }
        const double dot = std::abs(double(GfDot(a.rotation, b.rotation)));
        const double angle = 2.0 * std::acos(std::min(1.0, dot));
        if (angle > most) {
            most = angle;
            turned = joint;
        }
    }
    return turned;
}

} // namespace rigExec
