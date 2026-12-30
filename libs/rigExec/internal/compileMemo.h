#ifndef RIGEXEC_INTERNAL_COMPILE_MEMO_H
#define RIGEXEC_INTERNAL_COMPILE_MEMO_H

// What one compile of an evaluator leaves for the next: the captured scene and
// the provider program built from it. Each is kept only while what it was read
// from is known to stand, and that is decided here, from the stage's own
// notices and from the rows themselves; no caller says what an edit was.

#include "rigExecScene/providerProgram.h"
#include "rigExecScene/sceneDescriptors.h"

#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/stage.h"

#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

namespace rigExec {

/// Owning thread only.
class RigExecCompileMemo {
public:
    /// What was read or built and what was kept, since construction.
    struct Counts {
        size_t fullCaptures = 0;
        size_t recaptures = 0;
        /// Prims the last recapture read.
        size_t recapturedPrims = 0;
        size_t providerBuilds = 0;
        size_t providerReuses = 0;
        /// Under RIGEXEC_VERIFY_COMPILE_REUSE: kept parts that differed from
        /// the ones made afresh, which were then used instead.
        size_t mismatches = 0;
    };

    /// Records what \p notice says changed. Every notice of the stage comes
    /// here, before anything is made of it: a capture is only as good as this
    /// record, as the evaluator's value caches are.
    void NoteEdits(const UsdNotice::ObjectsChanged &notice);

    /// The scene of \p stage as it stands: the last capture when nothing was
    /// edited since, that capture with the edited prims read again when nobody
    /// else holds it, or a new one. Null with \p error when it cannot be
    /// captured.
    std::shared_ptr<const RigExecSceneDescriptors>
    Scene(const UsdStageRefPtr &stage, const SdfPath &rigRoot,
          const std::vector<UsdTimeCode> &identities, std::string *error);

    /// RigExecBuildProviderProgram, or a copy of what it made for the last
    /// call when \p scene is Scene()'s, \p selected is the same and no prim
    /// that program was built from has been restructured since.
    bool
    ProviderProgram(const std::shared_ptr<const RigExecSceneDescriptors> &scene,
                    const std::set<SdfPath> &selected,
                    RigExecProviderProgram *program, std::string *error);

    /// Forgets which stage it recorded. It captures nothing after.
    void ReleaseStage()
    {
        _stage.Reset();
    }

    const Counts &GetCounts() const
    {
        return _counts;
    }

private:
    struct _Provider {
        std::set<SdfPath> selected;
        std::unordered_set<SdfPath, SdfPath::Hash> readPrims;
        RigExecProviderProgram program;
    };

    /// Drops the provider program when \p restructured touches it.
    void _Restructure(const std::set<SdfPath> &restructured);

    UsdStageWeakPtr _stage;
    std::shared_ptr<RigExecSceneDescriptors> _scene;
    RigExecSceneEdits _edits;
    std::unique_ptr<_Provider> _provider;
    Counts _counts;
};

} // namespace rigExec

#endif
