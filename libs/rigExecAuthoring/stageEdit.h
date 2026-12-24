// An edit of several prims that happens whole or not at all.
#ifndef RIGEXEC_AUTHORING_STAGE_EDIT_H
#define RIGEXEC_AUTHORING_STAGE_EDIT_H

#include "pxr/pxr.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

/// Where \p path lives in the edit target's layer. Throws
/// std::invalid_argument when the edit target cannot author it.
SdfPath RigExecEditSpecPath(const UsdStagePtr &stage, const SdfPath &path);

/// Puts prims of the edit target's layer back as they were unless the edit
/// that owns this finishes with Keep. Array values share their storage, so
/// keeping a shape's offsets costs no copy.
class RigExecStageEdit {
public:
    RigExecStageEdit(const UsdStagePtr &stage, const SdfPathVector &prims);
    ~RigExecStageEdit();

    RigExecStageEdit(const RigExecStageEdit &) = delete;
    RigExecStageEdit &operator=(const RigExecStageEdit &) = delete;

    void Keep()
    {
        _done = true;
    }

private:
    SdfLayerHandle _layer;
    SdfLayerRefPtr _backup;
    SdfPathVector _kept, _absent;
    bool _done = false;
};

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_STAGE_EDIT_H
