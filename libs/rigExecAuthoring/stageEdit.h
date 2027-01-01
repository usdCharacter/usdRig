// An edit of several prims that happens whole or not at all, and that a
// stage's listeners see as one change.
#ifndef RIGEXEC_AUTHORING_STAGE_EDIT_H
#define RIGEXEC_AUTHORING_STAGE_EDIT_H

#include "pxr/pxr.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"

#include <memory>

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

/// Makes the many writes of one operation reach the stage's listeners as one
/// change: a listener that compiles the rig on each would compile it dozens
/// of times.
///
/// The operation works on GetStage(), a private stage that composes the same
/// layers but for a copy of the edit target's, so it reads what it has
/// written so far. Commit then makes the same changes in the edit target's
/// layer, in one change block. An operation that throws first has not touched
/// the stage.
///
/// GetStage() is the stage itself inside another such operation, which is on
/// its private stage already, and where no copy can stand in for the edit
/// target's layer: one that a reference or payload brings in, or a muted one.
/// Commit then has nothing to do, and RigExecStageEdit still undoes.
///
/// The private stage sends notices of its own: a listener to every stage's
/// has to look at the sender.
class RigExecOneEdit {
public:
    explicit RigExecOneEdit(const UsdStagePtr &stage);
    ~RigExecOneEdit();

    RigExecOneEdit(const RigExecOneEdit &) = delete;
    RigExecOneEdit &operator=(const RigExecOneEdit &) = delete;

    const UsdStagePtr &GetStage() const
    {
        return _stage;
    }
    void Commit();

private:
    friend class RigExecKeptEdit;
    struct _Private;
    UsdStagePtr _stage;
    std::shared_ptr<_Private> _private;
};

/// Keeps the private stage of a stage's operations from one to the next, as
/// long as this lives: opening it is most of what a small edit of a character
/// costs. The next operation brings it up to what the edit target's layer
/// holds by then, and opens another when the stage has another edit target,
/// other layers or loads other parts since.
///
/// Meanwhile a second composed stage takes memory, holds the layers open and
/// follows the edits of those it shares. So its maker lets it go with the
/// stage, and makes it and all operations on the stage on one thread.
class RigExecKeptEdit {
public:
    explicit RigExecKeptEdit(const UsdStagePtr &stage);
    ~RigExecKeptEdit();

    RigExecKeptEdit(const RigExecKeptEdit &) = delete;
    RigExecKeptEdit &operator=(const RigExecKeptEdit &) = delete;

    /// Opens the private stage or brings it up to date, for a moment when
    /// nobody waits.
    void Ready();

private:
    friend class RigExecOneEdit;
    UsdStagePtr _stage;
    std::shared_ptr<RigExecOneEdit::_Private> _private;
};

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_STAGE_EDIT_H
