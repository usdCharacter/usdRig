#ifndef RIGEXEC_API_ASSET_TRANSFORM_H
#define RIGEXEC_API_ASSET_TRANSFORM_H

#include "pxr/base/gf/matrix4d.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/xformCache.h"
#include "pxr/usd/usdGeom/xformable.h"

namespace rigExec {

inline bool
RigExecTransformRelativeToAsset(PXR_NS::UsdGeomXformCache *cache,
                                const PXR_NS::UsdPrim &prim,
                                const PXR_NS::UsdPrim &assetRoot,
                                PXR_NS::GfMatrix4d *out)
{
    using namespace PXR_NS;
    if (!prim || !assetRoot || !UsdGeomXformable(prim))
        return false;
    bool resetsBelowAsset = false;
    GfMatrix4d relative =
        cache->ComputeRelativeTransform(prim, assetRoot, &resetsBelowAsset);
    if (resetsBelowAsset) {
        relative = cache->GetLocalToWorldTransform(prim) *
                   cache->GetLocalToWorldTransform(assetRoot).GetInverse();
    } else if (!prim.GetPath().HasPrefix(assetRoot.GetPath()) &&
               cache->GetLocalToWorldTransform(assetRoot) != GfMatrix4d(1.0)) {
        const UsdPrim common = prim.GetStage()->GetPrimAtPath(
            prim.GetPath().GetCommonPrefix(assetRoot.GetPath()));
        bool primResets = false, assetResets = false;
        GfMatrix4d local =
            cache->ComputeRelativeTransform(prim, common, &primResets);
        GfMatrix4d asset =
            cache->ComputeRelativeTransform(assetRoot, common, &assetResets);
        if (primResets || assetResets) {
            local = cache->GetLocalToWorldTransform(prim);
            asset = cache->GetLocalToWorldTransform(assetRoot);
        }
        relative = local * asset.GetInverse();
    }
    *out = relative;
    return true;
}

inline void
RigExecTransformRelativeToAnchor(PXR_NS::UsdGeomXformCache *cache,
                                 const PXR_NS::UsdPrim &prim,
                                 const PXR_NS::UsdPrim &anchor,
                                 PXR_NS::GfMatrix4d *out)
{
    bool reset = false;
    *out = prim && anchor && prim != anchor
               ? cache->ComputeRelativeTransform(prim, anchor, &reset)
               : PXR_NS::GfMatrix4d(1.0);
    if (reset)
        *out = PXR_NS::GfMatrix4d(1.0);
}

inline bool
RigExecTransformMightVary(const PXR_NS::UsdPrim &prim,
                          const PXR_NS::UsdPrim &assetRoot)
{
    using namespace PXR_NS;
    for (const UsdPrim &start : {prim, assetRoot})
        for (UsdPrim at = start; at && !at.IsPseudoRoot(); at = at.GetParent())
            if (const UsdGeomXformable xformable{at};
                xformable && xformable.TransformMightBeTimeVarying())
                return true;
    return false;
}

} // namespace rigExec

#endif
