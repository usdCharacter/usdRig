#include "rigExecSchema/schemaNames.h"
#include "limbZeroPose.h"

#include "rigExecScene/authoredRestSpace.h"

#include "pxr/base/gf/matrix3d.h"
#include "pxr/base/gf/quatd.h"
#include "pxr/base/gf/quatf.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/token.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/timeCode.h"
#include "pxr/usd/usdGeom/tokens.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rigExec {

namespace {

const TfToken _tControlType(SchemaTypeName::RigExecControl);
const TfToken _tJointType(SchemaTypeName::RigExecJoint);
const TfToken _tFkChainType(SchemaTypeName::RigExecFkChain);
const TfToken _tControls(SchemaAttrText::rigExecControls);
const TfToken _tRestSpace(SchemaAttrText::restSpace);
const TfToken _tRestR[3] = {TfToken(SchemaAttrText::restRx),
                            TfToken(SchemaAttrText::restRy),
                            TfToken(SchemaAttrText::restRz)};
const TfToken _tRestT[3] = {TfToken(SchemaAttrText::restTx),
                            TfToken(SchemaAttrText::restTy),
                            TfToken(SchemaAttrText::restTz)};
const TfToken _tDefaultR[3] = {TfToken(SchemaAttrText::defaultRx),
                               TfToken(SchemaAttrText::defaultRy),
                               TfToken(SchemaAttrText::defaultRz)};
const TfToken _tAvarsR[3] = {TfToken(SchemaAttrText::avarsRx),
                             TfToken(SchemaAttrText::avarsRy),
                             TfToken(SchemaAttrText::avarsRz)};
const TfToken _tAvarsT[3] = {TfToken(SchemaAttrText::avarsTx),
                             TfToken(SchemaAttrText::avarsTy),
                             TfToken(SchemaAttrText::avarsTz)};
const TfToken _tAvarsDefaultSpace(SchemaAttrText::avarsDefaultSpace);
const TfToken _tRotationOrder(SchemaAttrText::avarsRotationOrder);
const TfToken _tRotationSign(SchemaAttrText::avarsRotationSign);
const TfToken _tUnitScaleFactor(SchemaAttrText::avarsUnitScaleFactor);
const TfToken _tGuideOffset(SchemaAttrText::guideOffset);
const TfToken _tGuideOrient(SchemaAttrText::guideOrient);
const std::string _offsetSuffix("_offset");

const GfVec3d _axes[3] = {GfVec3d(1, 0, 0), GfVec3d(0, 1, 0), GfVec3d(0, 0, 1)};
const double _sameFrame = 1e-10;
const double _zeroValue = 1e-9;
const double _gimbal = 1e-9;
const double _degrees = 180.0 / 3.14159265358979323846;

GfMatrix4d
_Rotation(const GfMatrix4d &m)
{
    return GfMatrix4d(1.0).SetRotate(m.ExtractRotationMatrix());
}

GfMatrix4d
_Translation(const GfVec3d &t)
{
    return GfMatrix4d(1.0).SetTranslate(t);
}

GfMatrix4d
_AxisRotation(int axis, double degrees)
{
    return GfMatrix4d(GfRotation(_axes[axis], degrees), GfVec3d(0));
}

int
_AxisOf(char c)
{
    return c == 'X' ? 0 : c == 'Y' ? 1 : 2;
}

// Row vectors: the first letter of the order turns first.
GfMatrix4d
_Euler(const GfVec3d &degrees, const std::string &order)
{
    GfMatrix4d m(1.0);
    for (const char c : order) {
        m = m * _AxisRotation(_AxisOf(c), degrees[_AxisOf(c)]);
    }
    return m;
}

// The inverse of _Euler, as the IK/FK match solves a control's channels:
// of the two triples it returns the one nearer zero.
GfVec3d
_Decompose(const GfMatrix4d &rot, const std::string &order)
{
    const int i = _AxisOf(order[0]), j = _AxisOf(order[1]),
              k = _AxisOf(order[2]);
    const double e = (j == (i + 1) % 3) ? 1.0 : -1.0;
    const double cosB = std::hypot(rot[j][k], rot[k][k]);
    const double b = std::atan2(-e * rot[i][k], cosB);
    double a = 0.0, g = 0.0;
    if (cosB > _gimbal) {
        a = std::atan2(e * rot[j][k], rot[k][k]);
        g = std::atan2(e * rot[i][j], rot[i][i]);
    } else {
        const GfMatrix4d rest =
            _AxisRotation(j, b * _degrees).GetInverse() * rot;
        g = std::atan2(e * rest[i][j], rest[i][i]);
    }
    GfVec3d first(0.0), second(0.0);
    first[i] = a * _degrees;
    first[j] = b * _degrees;
    first[k] = g * _degrees;
    second[i] = first[i] + 180.0;
    second[j] = 180.0 - first[j];
    second[k] = first[k] + 180.0;
    auto wrapped = [](GfVec3d v) {
        for (int n = 0; n < 3; ++n) {
            v[n] -= 360.0 * std::round(v[n] / 360.0);
        }
        return v;
    };
    auto size = [](const GfVec3d &v) {
        return std::abs(v[0]) + std::abs(v[1]) + std::abs(v[2]);
    };
    first = wrapped(first);
    second = wrapped(second);
    return size(second) < size(first) ? second : first;
}

double
_Snapped(double value)
{
    return std::abs(value) < _zeroValue ? 0.0 : value;
}

bool
_IsProvider(const UsdPrim &prim)
{
    const TfToken type = prim.GetTypeName();
    return type == _tControlType || type == _tJointType;
}

UsdPrim
_Provider(const UsdStagePtr &stage, const SdfPath &path, const char *role)
{
    const UsdPrim prim = stage->GetPrimAtPath(path);
    if (!prim || !_IsProvider(prim)) {
        throw std::invalid_argument(std::string(role) + " <" +
                                    path.GetString() +
                                    "> is not a RigExecControl or "
                                    "RigExecJoint");
    }
    return prim;
}

GfMatrix4d
_RestWorld(const UsdPrim &prim)
{
    bool rigid = false;
    const GfMatrix4d rest =
        RigExecAuthoredGuideRestSpace(prim, UsdTimeCode::Default(), &rigid);
    if (!rigid) {
        throw std::invalid_argument(
            "the rest of <" + prim.GetPath().GetString() + "> is not rigid");
    }
    return rest;
}

GfMatrix4d
_ParentRestWorld(const UsdPrim &prim)
{
    for (UsdPrim parent = prim.GetParent(); parent && !parent.IsPseudoRoot();
         parent = parent.GetParent()) {
        if (_IsProvider(parent)) {
            bool rigid = false;
            const GfMatrix4d rest = RigExecAuthoredGuideRestSpace(
                parent, UsdTimeCode::Default(), &rigid);
            if (rigid) {
                return rest;
            }
        }
    }
    return GfMatrix4d(1.0);
}

bool
_Differs(const GfMatrix4d &a, const GfMatrix4d &b)
{
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (std::abs(a[r][c] - b[r][c]) > _sameFrame) {
                return true;
            }
        }
    }
    return false;
}

UsdAttribute
_Attribute(const UsdPrim &prim, const TfToken &name,
           const SdfValueTypeName &type)
{
    const UsdAttribute attr = prim.GetAttribute(name);
    return attr ? attr : prim.CreateAttribute(name, type);
}

void
_SetDouble(const UsdPrim &prim, const TfToken &name, double value)
{
    _Attribute(prim, name, SdfValueTypeNames->Double).Set(value);
}

double
_GetDouble(const UsdPrim &prim, const TfToken &name, double fallback)
{
    double value = fallback;
    if (const UsdAttribute attr = prim.GetAttribute(name)) {
        attr.Get(&value);
    }
    return value;
}

void
_SetMatrix(const UsdPrim &prim, const TfToken &name, const GfMatrix4d &m)
{
    _Attribute(prim, name, SdfValueTypeNames->Matrix4d).Set(m);
}

// rest:space such that the prim's rest becomes world, under the rest its
// nearest provider ancestor has now.
void
_AuthorRestWorld(const UsdPrim &prim, const GfMatrix4d &world)
{
    GfMatrix4d own(1.0);
    for (int axis = 0; axis < 3; ++axis) {
        own = own * _AxisRotation(axis, _GetDouble(prim, _tRestR[axis], 0.0));
    }
    own = own * _Translation(GfVec3d(_GetDouble(prim, _tRestT[0], 0.0),
                                     _GetDouble(prim, _tRestT[1], 0.0),
                                     _GetDouble(prim, _tRestT[2], 0.0)));
    _SetMatrix(prim, _tRestSpace,
               own.GetInverse() * world * _ParentRestWorld(prim).GetInverse());
}

void
_NearProviders(const UsdPrim &prim, std::vector<UsdPrim> *out)
{
    for (const UsdPrim &child : prim.GetChildren()) {
        if (_IsProvider(child)) {
            out->push_back(child);
        } else {
            _NearProviders(child, out);
        }
    }
}

// turn = previous rest rotation * inverse(new rest rotation): the drawn
// shape stays where it was.
void
_KeepGuide(const UsdPrim &prim, const GfMatrix4d &turn)
{
    if (const UsdAttribute offset = prim.GetAttribute(_tGuideOffset)) {
        GfVec3d value(0.0);
        if (offset.Get(&value)) {
            offset.Set(turn.TransformDir(value));
        }
    }
    if (const UsdAttribute orient = prim.GetAttribute(_tGuideOrient)) {
        GfMatrix4d shape = turn;
        GfQuatf authored(1.0f);
        if (orient.HasAuthoredValue() && orient.Get(&authored)) {
            shape =
                GfMatrix4d(GfRotation(GfQuatd(authored)), GfVec3d(0)) * turn;
        }
        orient.Set(GfQuatf(shape.ExtractRotationQuat()));
    }
}

SdfPath
_OffsetPath(const SdfPath &control)
{
    return control.AppendChild(TfToken(control.GetName() + _offsetSuffix));
}

// Re-authors rest:space so each prim's rest becomes worlds[n]; every other
// provider under them keeps its rest. Returns the indices whose rest changed.
std::vector<size_t>
_SetRestWorlds(const UsdStagePtr &stage, const std::vector<UsdPrim> &prims,
               const std::vector<GfMatrix4d> &worlds, bool addOffsets)
{
    std::vector<std::pair<UsdPrim, GfMatrix4d>> targets;
    std::vector<GfMatrix4d> previous;
    for (size_t n = 0; n < prims.size(); ++n) {
        previous.push_back(_RestWorld(prims[n]));
        targets.emplace_back(prims[n], worlds[n]);
    }
    for (const UsdPrim &prim : prims) {
        std::vector<UsdPrim> below;
        _NearProviders(prim, &below);
        for (const UsdPrim &child : below) {
            if (std::find(prims.begin(), prims.end(), child) == prims.end()) {
                targets.emplace_back(child, _RestWorld(child));
            }
        }
    }
    // Ancestors first, so each rest:space is relative to its parent's final
    // rest, wherever kept providers sit between the prims.
    std::stable_sort(targets.begin(), targets.end(),
                     [](const auto &a, const auto &b) {
                         return a.first.GetPath().GetPathElementCount() <
                                b.first.GetPath().GetPathElementCount();
                     });
    for (const auto &[prim, world] : targets) {
        if (_Differs(_RestWorld(prim), world)) {
            _AuthorRestWorld(prim, world);
        }
    }
    std::vector<size_t> changed;
    for (size_t n = 0; n < prims.size(); ++n) {
        if (!_Differs(previous[n], worlds[n])) {
            continue;
        }
        changed.push_back(n);
        _KeepGuide(prims[n],
                   _Rotation(previous[n]) * _Rotation(worlds[n]).GetInverse());
        if (addOffsets) {
            const UsdPrim joint =
                stage->DefinePrim(_OffsetPath(prims[n].GetPath()), _tJointType);
            joint
                .CreateAttribute(UsdGeomTokens->purpose,
                                 SdfValueTypeNames->Token, /* custom = */ false,
                                 SdfVariabilityUniform)
                .Set(UsdGeomTokens->guide);
            _SetMatrix(joint, _tRestSpace,
                       previous[n] * worlds[n].GetInverse());
        }
    }
    return changed;
}

struct _Channels {
    std::string order = "XYZ";
    GfVec3d sign = GfVec3d(1.0);
    double units = 1.0;
};

_Channels
_ChannelsOf(const UsdPrim &prim)
{
    _Channels channels;
    TfToken order;
    if (const UsdAttribute attr = prim.GetAttribute(_tRotationOrder)) {
        if (attr.Get(&order) && order.GetString().size() == 3) {
            channels.order = order.GetString();
        }
    }
    GfVec3d sign(1.0);
    if (const UsdAttribute attr = prim.GetAttribute(_tRotationSign)) {
        attr.Get(&sign);
    }
    for (int n = 0; n < 3; ++n) {
        channels.sign[n] = sign[n] < 0.0 ? -1.0 : 1.0;
    }
    const double units = _GetDouble(prim, _tUnitScaleFactor, 1.0);
    channels.units = units != 0.0 ? units : 1.0;
    return channels;
}

struct _Authoring {
    std::vector<std::pair<SdfPath, double>> *defaults;

    void Rotation(const UsdPrim &prim, const GfMatrix4d &pose) const
    {
        const _Channels channels = _ChannelsOf(prim);
        const GfVec3d r = _Decompose(_Rotation(pose), channels.order);
        for (int n = 0; n < 3; ++n) {
            Set(prim, _tAvarsR[n], r[n] * channels.sign[n]);
        }
    }

    void Translation(const UsdPrim &prim, const GfMatrix4d &pose) const
    {
        const _Channels channels = _ChannelsOf(prim);
        const GfVec3d t = pose.ExtractTranslation();
        for (int n = 0; n < 3; ++n) {
            Set(prim, _tAvarsT[n], t[n] / channels.units);
        }
    }

    void Set(const UsdPrim &prim, const TfToken &name, double value) const
    {
        value = _Snapped(value);
        _SetDouble(prim, name, value);
        defaults->emplace_back(prim.GetPath().AppendProperty(name), value);
    }
};

} // namespace

RigExecLimbZeroPoseResult
RigExecSetLimbZeroPose(const UsdStagePtr &stage,
                       const RigExecLimbZeroPose &limb)
{
    if (!stage) {
        throw std::invalid_argument("RigExecSetLimbZeroPose needs a stage");
    }
    const size_t count = limb.fkControls.size();
    if (count < 2) {
        throw std::invalid_argument(
            "a limb needs at least two FK controls, root first");
    }
    if (limb.ikControl.IsEmpty() != limb.ikEffector.IsEmpty()) {
        throw std::invalid_argument(
            "the IK control and its effector are given together");
    }
    std::vector<UsdPrim> fk;
    std::vector<GfMatrix4d> bind, local;
    for (size_t n = 0; n < count; ++n) {
        if (n > 0 && !limb.fkControls[n].HasPrefix(limb.fkControls[n - 1])) {
            throw std::invalid_argument("FK control <" +
                                        limb.fkControls[n].GetString() +
                                        "> is not under the one before it");
        }
        fk.push_back(_Provider(stage, limb.fkControls[n], "FK control"));
        bind.push_back(_RestWorld(fk.back()));
        if (n > 0 && _ParentRestWorld(fk[n]) != bind[n - 1]) {
            throw std::invalid_argument("a provider sits between FK control <" +
                                        limb.fkControls[n].GetString() +
                                        "> and the one before it");
        }
        local.push_back(bind.back() * _ParentRestWorld(fk.back()).GetInverse());
    }
    UsdPrim ik, effector, pole;
    GfMatrix4d effectorRest(1.0), ikRest(1.0), poleRest(1.0);
    if (!limb.ikControl.IsEmpty()) {
        ik = _Provider(stage, limb.ikControl, "IK control");
        effector = _Provider(stage, limb.ikEffector, "IK effector");
        if (limb.ikEffector != limb.ikControl &&
            !limb.ikEffector.HasPrefix(limb.ikControl)) {
            throw std::invalid_argument("the IK effector is not under the "
                                        "IK control");
        }
        ikRest = _RestWorld(ik);
        effectorRest = _RestWorld(effector);
        std::vector<UsdPrim> below;
        _NearProviders(ik, &below);
        for (const UsdPrim &child : below) {
            _RestWorld(child);
        }
    }
    if (!limb.poleControl.IsEmpty()) {
        pole = _Provider(stage, limb.poleControl, "pole control");
        poleRest = _RestWorld(pole);
    }

    RigExecLimbZeroPoseResult result;
    const _Authoring author{&result.defaults};
    const GfMatrix4d chain = _Euler(limb.orientation, "XYZ");
    const GfMatrix4d rootParent = _ParentRestWorld(fk[0]);
    for (size_t n = 0; n < count; ++n) {
        const GfMatrix4d rest = _Rotation(local[n]);
        // The zero frame's rotation in the parent's zero frame.
        const GfMatrix4d turn = n == 0
                                    ? chain * _Rotation(rootParent).GetInverse()
                                    : GfMatrix4d(1.0);
        const GfMatrix4d zeroLocal =
            turn * _Translation(local[n].ExtractTranslation());
        result.zeroFrames.push_back(
            zeroLocal * (n == 0 ? rootParent : result.zeroFrames[n - 1]));
        if (n == 0) {
            // A matrix, not default:r*: what reads the root's public default
            // frame (an auto clavicle's rest direction) still gets its rest.
            _SetMatrix(fk[0], _tAvarsDefaultSpace, result.zeroFrames[0]);
        } else {
            const GfVec3d zero = _Decompose(turn * rest.GetInverse(), "XYZ");
            for (int axis = 0; axis < 3; ++axis) {
                _SetDouble(fk[n], _tDefaultR[axis], _Snapped(zero[axis]));
            }
        }
        author.Rotation(fk[n], rest * turn.GetInverse());
    }

    if (ik) {
        const GfMatrix4d ikParent = _ParentRestWorld(ik);
        // The effector rides the end control in position and takes the
        // chain's orientation.
        const GfVec3d reach =
            (effectorRest * bind.back().GetInverse()).ExtractTranslation();
        GfMatrix4d effectorZero = chain;
        effectorZero.SetTranslateOnly(
            (_Translation(reach) * result.zeroFrames.back())
                .ExtractTranslation());
        const GfMatrix4d held = chain * _Rotation(ikParent).GetInverse();
        GfMatrix4d turned = held.GetInverse() * _Rotation(effectorRest);
        turned.SetTranslateOnly(ikRest.ExtractTranslation());
        if (_Differs(turned, ikRest)) {
            _SetRestWorlds(stage, {ik}, {turned}, /* addOffsets = */ false);
            result.ikRestReoriented = true;
        }
        result.ikZeroFrame = turned * effectorRest.GetInverse() * effectorZero;
        _SetMatrix(ik, _tAvarsDefaultSpace, result.ikZeroFrame);
        const GfMatrix4d pose = turned * result.ikZeroFrame.GetInverse();
        author.Rotation(ik, pose);
        author.Translation(ik, pose);
    }
    if (pole) {
        const size_t mid = count - 2;
        result.poleZeroFrame = poleRest;
        result.poleZeroFrame.SetTranslateOnly(
            (poleRest * bind[mid].GetInverse() * result.zeroFrames[mid])
                .ExtractTranslation());
        _SetMatrix(pole, _tAvarsDefaultSpace, result.poleZeroFrame);
        author.Translation(pole, poleRest * result.poleZeroFrame.GetInverse());
    }
    return result;
}

RigExecMirroredControlFrames
RigExecMirrorControlFrames(
    const UsdStagePtr &stage,
    const std::vector<std::pair<SdfPath, SdfPath>> &pairs,
    bool mirrorTranslation)
{
    if (!stage) {
        throw std::invalid_argument("RigExecMirrorControlFrames needs a stage");
    }
    // Reflection across YZ followed by negation: a rotation, so the frame
    // stays right-handed.
    const GfMatrix4d flip = GfMatrix4d(1.0).SetScale(GfVec3d(1.0, -1.0, -1.0));
    // A turned control's rest is re-authored before its descendants'.
    std::vector<std::pair<SdfPath, SdfPath>> ordered = pairs;
    std::stable_sort(ordered.begin(), ordered.end(),
                     [](const auto &a, const auto &b) {
                         return a.second.GetPathElementCount() <
                                b.second.GetPathElementCount();
                     });
    for (auto it = ordered.begin(); it != ordered.end(); ++it) {
        const SdfPath &second = it->second;
        if (std::any_of(ordered.begin(), it, [&second](const auto &earlier) {
                return earlier.second == second;
            })) {
            throw std::invalid_argument("<" + second.GetString() +
                                        "> is mirrored twice");
        }
    }
    std::vector<UsdPrim> prims;
    std::vector<GfMatrix4d> worlds, previous;
    for (const auto &[firstPath, secondPath] : ordered) {
        const UsdPrim first = _Provider(stage, firstPath, "control");
        const UsdPrim second = _Provider(stage, secondPath, "control");
        const GfMatrix4d rest = _RestWorld(second);
        GfMatrix4d world = _Rotation(_RestWorld(first)) * flip;
        world.SetTranslateOnly(rest.ExtractTranslation());
        if (_Differs(rest, world) &&
            stage->GetPrimAtPath(_OffsetPath(secondPath))) {
            throw std::invalid_argument(
                "<" + _OffsetPath(secondPath).GetString() + "> already exists");
        }
        prims.push_back(second);
        worlds.push_back(world);
        previous.push_back(rest);
    }

    RigExecMirroredControlFrames result;
    for (const size_t n :
         _SetRestWorlds(stage, prims, worlds, /* addOffsets = */ true)) {
        result.reoriented.push_back(prims[n].GetPath());
        result.offsetJoints.push_back(_OffsetPath(prims[n].GetPath()));
        result.previousToNew.push_back(_Rotation(previous[n]) *
                                       _Rotation(worlds[n]).GetInverse());
    }
    for (const UsdPrim &prim : prims) {
        _Attribute(prim, _tRotationSign, SdfValueTypeNames->Double3)
            .Set(GfVec3d(1.0));
        if (mirrorTranslation) {
            const double units = _GetDouble(prim, _tUnitScaleFactor, 1.0);
            _SetDouble(prim, _tUnitScaleFactor,
                       -std::abs(units != 0.0 ? units : 1.0));
        }
    }
    if (result.reoriented.empty()) {
        return result;
    }
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() != _tFkChainType) {
            continue;
        }
        const UsdRelationship controls = prim.GetRelationship(_tControls);
        SdfPathVector targets;
        if (!controls || !controls.GetTargets(&targets)) {
            continue;
        }
        bool retargeted = false;
        for (SdfPath &target : targets) {
            if (std::find(result.reoriented.begin(), result.reoriented.end(),
                          target) != result.reoriented.end()) {
                target = _OffsetPath(target);
                retargeted = true;
            }
        }
        if (retargeted) {
            controls.SetTargets(targets);
            result.retargetedChains.push_back(prim.GetPath());
        }
    }
    return result;
}

} // namespace rigExec
