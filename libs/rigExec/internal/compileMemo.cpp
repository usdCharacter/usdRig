#include "rigExec/internal/compileMemo.h"

#include "rigExec/api/sceneDispatch.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"

#include <atomic>
#include <utility>

namespace rigExec {

namespace {

// RIGEXEC_VERIFY_COMPILE_REUSE=1: whatever a compile keeps is made afresh too
// and compared. Slower than keeping nothing.
const bool _kVerifyReuse = TfGetenvBool("RIGEXEC_VERIFY_COMPILE_REUSE", false);

} // namespace

void
RigExecCompileMemo::NoteEdits(const UsdNotice::ObjectsChanged &notice)
{
    if (!_scene || _edits.all) {
        return;
    }
    const auto note = [this](const SdfPath &path, bool resynced) {
        const SdfPath prim = path.GetAbsoluteRootOrPrimPath();
        if (prim.IsAbsoluteRootPath()) {
            // Stage metadata, or everything.
            _edits.all = true;
        } else if (resynced && path == prim) {
            _edits.subtrees.insert(prim);
        } else {
            _edits.prims.insert(prim);
        }
    };
    for (const SdfPath &path : notice.GetResyncedPaths()) {
        note(path, true);
    }
    for (const SdfPath &path : notice.GetResolvedAssetPathsResyncedPaths()) {
        note(path, true);
    }
    for (const SdfPath &path : notice.GetChangedInfoOnlyPaths()) {
        note(path, false);
    }
}

std::shared_ptr<const RigExecSceneDescriptors>
RigExecCompileMemo::Scene(const UsdStageRefPtr &stage, const SdfPath &rigRoot,
                          const std::vector<UsdTimeCode> &identities,
                          std::string *error)
{
    const bool same = _scene && !_edits.all &&
                      _stage == UsdStageWeakPtr(stage) &&
                      _scene->rigRoot == rigRoot &&
                      _scene->identities == identities && _scene->recapturable;
    // A capture someone else still reads is never written to. The last other
    // holder may have let go on another thread: see what it wrote before.
    const bool alone = _scene && _scene.use_count() == 1;
    if (alone) {
        std::atomic_thread_fence(std::memory_order_acquire);
    }
    if (same && _edits.IsEmpty() && _scene->filePrims.empty()) {
        return _scene;
    }
    // From here on a notice is about the scene being read.
    RigExecSceneEdits edits = std::move(_edits);
    _edits = RigExecSceneEdits();
    if (!same || !alone) {
        _provider.reset();
        _scene = std::make_shared<RigExecSceneDescriptors>();
        edits.all = true;
    }
    _stage = stage;
    RigExecSceneRecapture done;
    if (!RigExecDispatchRecaptureSceneDescriptors(
            stage, rigRoot, identities, edits, _scene.get(), &done, error)) {
        _scene.reset();
        _provider.reset();
        return nullptr;
    }
    if (done.full) {
        ++_counts.fullCaptures;
        _provider.reset();
        return _scene;
    }
    ++_counts.recaptures;
    _counts.recapturedPrims = done.prims;
    _Restructure(done.restructured);
    if (_kVerifyReuse) {
        auto fresh = std::make_shared<RigExecSceneDescriptors>();
        std::string why;
        if (!RigExecDispatchCaptureSceneDescriptors(stage, rigRoot, identities,
                                                    fresh.get(), &why) ||
            !RigExecSceneDescriptorsEqual(*_scene, *fresh, &why)) {
            ++_counts.mismatches;
            TF_WARN("RIGEXEC_VERIFY_COMPILE_REUSE: the scene differs from a "
                    "new capture: %s",
                    why.c_str());
            _scene = std::move(fresh);
            _provider.reset();
        }
    }
    return _scene;
}

void
RigExecCompileMemo::_Restructure(const std::set<SdfPath> &restructured)
{
    if (!_provider) {
        return;
    }
    for (const SdfPath &prim : restructured) {
        // A selected prim that was no provider was not read for being one.
        if (_provider->readPrims.count(prim) ||
            _provider->selected.count(prim)) {
            _provider.reset();
            return;
        }
    }
}

bool
RigExecCompileMemo::ProviderProgram(
    const std::shared_ptr<const RigExecSceneDescriptors> &scene,
    const std::set<SdfPath> &selected, RigExecProviderProgram *program,
    std::string *error)
{
    if (scene != _scene) {
        return RigExecBuildProviderProgram(*scene, program, error, &selected);
    }
    if (_provider && _provider->selected == selected) {
        RigExecCopyProviderProgram(_provider->program, program);
        ++_counts.providerReuses;
        if (!_kVerifyReuse) {
            return true;
        }
        RigExecProviderProgram fresh;
        if (!RigExecBuildProviderProgram(*scene, &fresh, error, &selected)) {
            return false;
        }
        if (!RigExecProviderProgramsEqual(fresh, *program)) {
            ++_counts.mismatches;
            TF_WARN("RIGEXEC_VERIFY_COMPILE_REUSE: the provider program "
                    "differs from a new one");
            *program = std::move(fresh);
            _provider.reset();
        }
        return true;
    }
    _provider.reset();
    auto kept = std::make_unique<_Provider>();
    ++_counts.providerBuilds;
    if (!RigExecBuildProviderProgram(*scene, program, error, &selected,
                                     &kept->readPrims)) {
        return false;
    }
    kept->selected = selected;
    RigExecCopyProviderProgram(*program, &kept->program);
    _provider = std::move(kept);
    return true;
}

} // namespace rigExec
