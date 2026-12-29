#include "rigExecSchema/schemaNames.h"
#include "authoredRestSpace.h"

#include "pxr/base/gf/rotation.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/tf/token.h"
#include "pxr/usd/usd/attribute.h"

#include <unordered_map>
#include <utility>

namespace rigExec {

namespace {
// Interned when the library loads, never on a caller's lane.
const TfToken _tControlType(SchemaTypeName::RigExecControl);
const TfToken _tJointType(SchemaTypeName::RigExecJoint);
const TfToken _tRestRx(SchemaAttrText::restRx),
    _tRestRy(SchemaAttrText::restRy), _tRestRz(SchemaAttrText::restRz);
const TfToken _tRestTx(SchemaAttrText::restTx),
    _tRestTy(SchemaAttrText::restTy), _tRestTz(SchemaAttrText::restTz);
const TfToken _tRestSpace(SchemaAttrText::restSpace);
const GfVec3d _restAxes[3] = {GfVec3d(1, 0, 0), GfVec3d(0, 1, 0),
                              GfVec3d(0, 0, 1)};

// The rests of the prims asked about and passed on the way up, and whether
// each is rigid.
using _Kept =
    std::unordered_map<SdfPath, std::pair<GfMatrix4d, bool>, SdfPath::Hash>;

GfMatrix4d
_RestSpace(const UsdPrim &prim, UsdTimeCode time, bool *rigid, _Kept *kept)
{
    const auto found = kept->find(prim.GetPath());
    if (found != kept->end()) {
        *rigid = found->second.second;
        return found->second.first;
    }
    auto scalar = [&prim, &time](const TfToken &name) {
        double value = 0.0;
        if (const UsdAttribute a = prim.GetAttribute(name)) {
            a.Get(&value, time);
        }
        return value;
    };
    const double angles[3] = {scalar(_tRestRx), scalar(_tRestRy),
                              scalar(_tRestRz)};
    GfMatrix4d local(1.0);
    for (int index = 0; index < 3; ++index) { // XYZ, the rest-avar order
        if (angles[index] != 0.0) {
            local =
                local * GfMatrix4d(GfRotation(_restAxes[index], angles[index]),
                                   GfVec3d(0));
        }
    }
    GfMatrix4d translate(1.0);
    translate.SetTranslate(
        GfVec3d(scalar(_tRestTx), scalar(_tRestTy), scalar(_tRestTz)));
    local = local * translate;

    GfMatrix4d space(1.0);
    if (const UsdAttribute a = prim.GetAttribute(_tRestSpace)) {
        a.Get(&space, time);
    }
    GfMatrix4d rest = local * space;
    *rigid = rest.Orthonormalize(/* issueWarning = */ false);
    if (!*rigid) {
        kept->emplace(prim.GetPath(), std::make_pair(rest, false));
        return rest;
    }
    // USD row vectors: the local rest precedes the nearest provider rest.
    for (UsdPrim parent = prim.GetParent(); parent && !parent.IsPseudoRoot();
         parent = parent.GetParent()) {
        const TfToken parentType = parent.GetTypeName();
        if (parentType != _tJointType && parentType != _tControlType) {
            continue;
        }
        bool parentRigid = false;
        const GfMatrix4d parentRest =
            _RestSpace(parent, time, &parentRigid, kept);
        if (parentRigid) {
            rest = rest * parentRest;
        }
        break;
    }
    kept->emplace(prim.GetPath(), std::make_pair(rest, true));
    return rest;
}
} // namespace

GfMatrix4d
RigExecAuthoredGuideRestSpace(const UsdPrim &prim, UsdTimeCode time,
                              bool *rigid)
{
    _Kept kept;
    return _RestSpace(prim, time, rigid, &kept);
}

std::vector<GfMatrix4d>
RigExecAuthoredGuideRestSpaces(const std::vector<UsdPrim> &prims,
                               UsdTimeCode time, std::vector<bool> *rigid)
{
    std::vector<GfMatrix4d> rests(prims.size(), GfMatrix4d(1.0));
    rigid->assign(prims.size(), false);
    _Kept kept;
    for (size_t i = 0; i < prims.size(); ++i) {
        if (prims[i]) {
            bool stands = false;
            rests[i] = _RestSpace(prims[i], time, &stands, &kept);
            (*rigid)[i] = stands;
        }
    }
    return rests;
}

} // namespace rigExec
