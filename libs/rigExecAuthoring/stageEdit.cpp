// All-or-nothing stage edits. See stageEdit.h for the contract.
#include "stageEdit.h"

#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/usd/editTarget.h"

#include <stdexcept>

namespace rigExec {

SdfPath
RigExecEditSpecPath(const UsdStagePtr &stage, const SdfPath &path)
{
    const SdfPath spec = stage->GetEditTarget().MapToSpecPath(path);
    if (spec.IsEmpty()) {
        throw std::invalid_argument(
            path.GetString() + ": is outside what the edit target can author");
    }
    return spec;
}

RigExecStageEdit::RigExecStageEdit(const UsdStagePtr &stage,
                                   const SdfPathVector &prims)
    : _layer(stage->GetEditTarget().GetLayer()),
      _backup(SdfLayer::CreateAnonymous("stageEdit"))
{
    for (const SdfPath &prim : prims) {
        SdfPath spec = RigExecEditSpecPath(stage, prim);
        if (_layer->GetPrimAtPath(spec)) {
            SdfCreatePrimInLayer(_backup, spec);
            SdfCopySpec(_layer, spec, _backup, spec);
            _kept.push_back(spec);
            continue;
        }
        // Authoring below makes every missing ancestor as well.
        while (!spec.GetParentPath().IsAbsoluteRootPath() &&
               !_layer->GetPrimAtPath(spec.GetParentPath())) {
            spec = spec.GetParentPath();
        }
        _absent.push_back(spec);
    }
}

RigExecStageEdit::~RigExecStageEdit()
{
    if (_done) {
        return;
    }
    SdfChangeBlock block;
    for (const SdfPath &spec : _absent) {
        if (const SdfPrimSpecHandle prim = _layer->GetPrimAtPath(spec)) {
            if (const SdfPrimSpecHandle parent = prim->GetNameParent()) {
                parent->RemoveNameChild(prim);
            } else {
                _layer->RemoveRootPrim(prim);
            }
        }
    }
    for (const SdfPath &spec : _kept) {
        SdfCopySpec(_backup, spec, _layer, spec);
    }
}

} // namespace rigExec
