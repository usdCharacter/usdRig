// All-or-nothing stage edits. See stageEdit.h for the contract.
#include "stageEdit.h"

#include "pxr/base/tf/errorMark.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/changeList.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/fileFormat.h"
#include "pxr/usd/sdf/notice.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/propertySpec.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/stageCacheContext.h"

#include <algorithm>
#include <atomic>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace rigExec {

namespace {

/// A new layer with the contents of \p layer, which is not on disk. It is
/// named in the same folder, so its relative asset paths lead where they did.
SdfLayerRefPtr
_Copy(const SdfLayerHandle &layer)
{
    static std::atomic<unsigned> count{0};
    const SdfLayer::FileFormatArguments &args = layer->GetFileFormatArguments();
    SdfLayerRefPtr copy;
    if (layer->IsAnonymous()) {
        copy = SdfLayer::CreateAnonymous(layer->GetDisplayName(),
                                         layer->GetFileFormat(), args);
    } else {
        std::string path;
        SdfLayer::FileFormatArguments given;
        if (SdfLayer::SplitIdentifier(layer->GetIdentifier(), &path, &given)) {
            const std::string extension = TfGetExtension(path);
            copy = SdfLayer::New(
                layer->GetFileFormat(),
                TfStringGetBeforeSuffix(path) + ".rigExecEdit" +
                    std::to_string(++count) +
                    (extension.empty() ? extension : "." + extension),
                args);
        }
    }
    if (copy) {
        copy->TransferContent(layer);
    }
    return copy;
}

/// The layers a private stage reads in place of its stage's.
struct _StandIns {
    UsdStagePtr stage;
    SdfLayerHandle target;
    SdfLayerRefPtr copy;
    std::vector<SdfLayerRefPtr> others;
    /// The layers that `others` are copies of.
    std::vector<SdfLayerHandle> stoodFor;
    std::vector<SdfLayerHandle> open;

    /// What stands in for \p layer: a copy of the target, or of a layer that
    /// has the target among its sublayers. Null when neither.
    SdfLayerRefPtr For(const SdfLayerHandle &layer)
    {
        if (!layer || stage->IsLayerMuted(layer->GetIdentifier()) ||
            std::find(open.begin(), open.end(), layer) != open.end()) {
            return nullptr;
        }
        if (layer == target) {
            if (!copy) {
                copy = _Copy(layer);
            }
            return copy;
        }
        open.push_back(layer);
        std::vector<std::string> paths = layer->GetSubLayerPaths();
        bool found = false;
        for (std::string &path : paths) {
            if (const SdfLayerRefPtr sub =
                    For(SdfLayer::FindRelativeToLayer(layer, path))) {
                path = sub->GetIdentifier();
                found = true;
            }
        }
        open.pop_back();
        SdfLayerRefPtr standIn = found ? _Copy(layer) : nullptr;
        if (standIn) {
            standIn->SetSubLayerPaths(paths);
            others.push_back(standIn);
            stoodFor.push_back(layer);
        }
        return standIn;
    }
};

/// \p target with \p copy in place of its layer; invalid when the target maps
/// paths in a way that only its own layer can.
UsdEditTarget
_Retarget(const UsdEditTarget &target, const SdfLayerHandle &copy)
{
    const PcpMapFunction &map = target.GetMapFunction();
    if (map.IsIdentityPathMapping()) {
        return UsdEditTarget(copy, map.GetTimeOffset());
    }
    for (const auto &[source, mapped] : map.GetSourceToTargetMap()) {
        if (source.IsPrimVariantSelectionPath()) {
            const UsdEditTarget variant =
                UsdEditTarget::ForLocalDirectVariant(copy, source);
            if (variant.GetMapFunction() == map) {
                return variant;
            }
        }
    }
    return UsdEditTarget();
}

UsdStageRefPtr
_OpenLike(const UsdStagePtr &stage, const SdfLayerHandle &root,
          const SdfLayerHandle &session)
{
    const UsdStageCacheContext context(UsdBlockStageCaches);
    const UsdStageLoadRules rules = stage->GetLoadRules();
    const bool all = rules == UsdStageLoadRules::LoadAll();
    const UsdStageRefPtr made =
        UsdStage::OpenMasked(root, session, stage->GetPathResolverContext(),
                             stage->GetPopulationMask(),
                             all ? UsdStage::LoadAll : UsdStage::LoadNone);
    if (made) {
        if (!all) {
            made->SetLoadRules(rules);
        }
        if (!stage->GetMutedLayers().empty()) {
            made->MuteAndUnmuteLayers(stage->GetMutedLayers(), {});
        }
        made->SetInterpolationType(stage->GetInterpolationType());
    }
    return made;
}

/// The specs that changed in a layer while this lives, and all above them.
class _Changes : public TfWeakBase {
public:
    explicit _Changes(const SdfLayerHandle &layer)
        : _layer(layer), _key(TfNotice::Register(TfCreateWeakPtr(this),
                                                 &_Changes::_Add, layer))
    {
    }
    ~_Changes()
    {
        TfNotice::Revoke(_key);
    }
    std::set<SdfPath> paths;
    /// Whether the layer was read again, or is made of other layers.
    bool anew = false;

private:
    void _Add(const SdfNotice::LayersDidChangeSentPerLayer &notice)
    {
        for (const auto &[layer, changes] : notice.GetChangeListVec()) {
            if (layer != _layer) {
                continue;
            }
            for (const auto &[path, entry] : changes.GetEntryList()) {
                anew = anew || entry.flags.didReloadContent ||
                       entry.flags.didReplaceContent ||
                       entry.flags.didChangeIdentifier ||
                       entry.flags.didChangeResolvedPath ||
                       !entry.subLayerChanges.empty();
                for (SdfPath at : {path, entry.oldPath}) {
                    while (!at.IsEmpty() && paths.insert(at).second) {
                        at = at.GetParentPath();
                    }
                }
            }
        }
    }
    SdfLayerHandle _layer;
    TfNotice::Key _key;
};

/// Makes the specs of one layer that changed what they are in another.
/// Compares only those: a layer can hold a whole character.
class _Transfer {
public:
    _Transfer(const SdfLayerHandle &from, const SdfLayerHandle &to,
              const std::set<SdfPath> &changed)
        : _from(from), _to(to), _changed(changed)
    {
    }

    /// \p path, which both layers hold, and what is below it.
    void Spec(const SdfPath &path)
    {
        if (!_Fields(path)) {
            _Whole(path);
            return;
        }
        if (path.IsPropertyPath()) {
            return;
        }
        _Children(
            path, SdfChildrenKeys->PropertyChildren,
            [&path](const TfToken &name) { return path.AppendProperty(name); });
        _Children(
            path, SdfChildrenKeys->PrimChildren,
            [&path](const TfToken &name) { return path.AppendChild(name); });
        for (const TfToken &set : _Names(_from, path, _tSets)) {
            const SdfPath sets = path.AppendVariantSelection(set, "");
            for (const TfToken &variant : _Names(_from, sets, _tVariants)) {
                const SdfPath below = path.AppendVariantSelection(set, variant);
                if (_changed.count(below)) {
                    Spec(below);
                }
            }
        }
    }

private:
    const TfToken &_tSets = SdfChildrenKeys->VariantSetChildren;
    const TfToken &_tVariants = SdfChildrenKeys->VariantChildren;

    static TfTokenVector _Names(const SdfLayerHandle &layer,
                                const SdfPath &path, const TfToken &children)
    {
        return layer->GetFieldAs<TfTokenVector>(path, children);
    }

    void _Check(bool ok, const SdfPath &path)
    {
        if (!ok) {
            throw std::runtime_error("could not author " + path.GetString());
        }
    }

    void _Whole(const SdfPath &path)
    {
        _Check(SdfCopySpec(_from, path, _to, path), path);
    }

    /// False when the spec has to be copied whole: the paths a property
    /// names are specs under it too, and variants come and go with their set.
    bool _Fields(const SdfPath &path)
    {
        std::vector<TfToken> names = _from->ListFields(path);
        const std::vector<TfToken> old = _to->ListFields(path);
        names.insert(names.end(), old.begin(), old.end());
        std::sort(names.begin(), names.end());
        names.erase(std::unique(names.begin(), names.end()), names.end());
        for (const TfToken &name : names) {
            if (name == SdfChildrenKeys->PrimChildren ||
                name == SdfChildrenKeys->PropertyChildren) {
                continue;
            }
            const VtValue value = _from->GetField(path, name);
            if (value == _to->GetField(path, name)) {
                continue;
            }
            if (name == SdfFieldKeys->TargetPaths ||
                name == SdfFieldKeys->ConnectionPaths ||
                std::find(SdfChildrenKeys->allTokens.begin(),
                          SdfChildrenKeys->allTokens.end(),
                          name) != SdfChildrenKeys->allTokens.end()) {
                return false;
            }
            if (value.IsEmpty()) {
                _to->EraseField(path, name);
            } else {
                _to->SetField(path, name, value);
            }
        }
        return true;
    }

    template <class PathOf>
    void _Children(const SdfPath &path, const TfToken &key,
                   const PathOf &pathOf)
    {
        const TfTokenVector want = _Names(_from, path, key);
        const TfTokenVector have = _Names(_to, path, key);
        // A copy goes last. So the ones to keep are the first ones wanted, as
        // far as they stand in that order already, and the rest are copied
        // after them.
        size_t kept = 0;
        std::vector<TfToken> gone;
        for (const TfToken &name : have) {
            if (kept < want.size() && name == want[kept]) {
                ++kept;
            } else {
                gone.push_back(name);
            }
        }
        for (const TfToken &name : gone) {
            _Remove(path, pathOf(name));
        }
        for (size_t i = 0; i < want.size(); ++i) {
            const SdfPath child = pathOf(want[i]);
            if (i >= kept) {
                _Whole(child);
            } else if (_changed.count(child)) {
                Spec(child);
            }
        }
    }

    void _Remove(const SdfPath &path, const SdfPath &child)
    {
        const SdfPrimSpecHandle owner = _to->GetPrimAtPath(path);
        if (child.IsPropertyPath()) {
            const SdfPropertySpecHandle property =
                _to->GetPropertyAtPath(child);
            _Check(owner && property, child);
            owner->RemoveProperty(property);
        } else {
            const SdfPrimSpecHandle prim = _to->GetPrimAtPath(child);
            _Check(owner && prim, child);
            _Clear(child, prim);
            _Check(owner->RemoveNameChild(prim), child);
        }
    }

    /// Takes out what is below an over that says nothing itself, one by one:
    /// a spec that goes with all it holds is one change of its prim, which is
    /// the whole scene when the layer's last edit goes.
    void _Clear(const SdfPath &path, const SdfPrimSpecHandle &prim)
    {
        if (prim->GetSpecifier() != SdfSpecifierOver) {
            return;
        }
        for (const TfToken &name : _to->ListFields(path)) {
            if (name != SdfFieldKeys->Specifier &&
                name != SdfChildrenKeys->PropertyChildren &&
                name != SdfChildrenKeys->PrimChildren) {
                return;
            }
        }
        for (const TfToken &name :
             _Names(_to, path, SdfChildrenKeys->PrimChildren)) {
            _Remove(path, path.AppendChild(name));
        }
        for (const TfToken &name :
             _Names(_to, path, SdfChildrenKeys->PropertyChildren)) {
            _Remove(path, path.AppendProperty(name));
        }
    }

    SdfLayerHandle _from, _to;
    const std::set<SdfPath> &_changed;
};

/// The private stage of the operation this thread is in, if any.
thread_local const UsdStage *_current = nullptr;

} // namespace

struct RigExecOneEdit::_Private {
    _Private(const UsdStagePtr &of, const UsdStageRefPtr &stage,
             const _StandIns &standIns)
        : stage(stage), copy(standIns.copy), target(standIns.target),
          changes(standIns.copy), theirs(standIns.target),
          editTarget(of->GetEditTarget()), rules(of->GetLoadRules()),
          mask(of->GetPopulationMask()), muted(of->GetMutedLayers()),
          interpolation(of->GetInterpolationType())
    {
        for (const SdfLayerHandle &layer : standIns.stoodFor) {
            around.push_back(std::make_unique<_Changes>(layer));
        }
    }

    /// The private stage of \p of; null where it can have none.
    static std::shared_ptr<_Private> Open(const UsdStagePtr &of);

    /// Whether this is still a private stage of \p of, but for what has
    /// changed in the edit target's layer.
    bool Serves(const UsdStagePtr &of) const
    {
        return target && !theirs.anew && !changes.anew &&
               std::all_of(around.begin(), around.end(),
                           [](const auto &layer) {
                               return !layer->anew && layer->paths.empty();
                           }) &&
               editTarget == of->GetEditTarget() &&
               rules == of->GetLoadRules() && mask == of->GetPopulationMask() &&
               muted == of->GetMutedLayers() &&
               interpolation == of->GetInterpolationType();
    }

    /// Has the copy hold what the layer does now.
    void Follow()
    {
        std::set<SdfPath> changed = std::move(changes.paths);
        changed.insert(theirs.paths.begin(), theirs.paths.end());
        if (!changed.empty()) {
            SdfChangeBlock block;
            _Transfer(target, copy, changed).Spec(SdfPath::AbsoluteRootPath());
        }
        changes.paths.clear();
        theirs.paths.clear();
    }

    UsdStageRefPtr stage;
    SdfLayerRefPtr copy;
    SdfLayerHandle target;
    /// What changed in the copy, and in the layer, since they were the same.
    _Changes changes, theirs;
    std::vector<std::unique_ptr<_Changes>> around;
    /// What the stage was like.
    UsdEditTarget editTarget;
    UsdStageLoadRules rules;
    UsdStagePopulationMask mask;
    std::vector<std::string> muted;
    UsdInterpolationType interpolation;
};

namespace {

/// Those who keep a private stage. An operation on a stage and what keeps
/// its private one are of one thread; other stages' may be of others.
std::mutex _keepersLock;
std::map<const UsdStage *, RigExecKeptEdit *> _keepers;

} // namespace

RigExecKeptEdit::RigExecKeptEdit(const UsdStagePtr &stage) : _stage(stage)
{
    const std::lock_guard<std::mutex> lock(_keepersLock);
    _keepers[get_pointer(stage)] = this;
}

RigExecKeptEdit::~RigExecKeptEdit()
{
    const std::lock_guard<std::mutex> lock(_keepersLock);
    for (auto at = _keepers.begin(); at != _keepers.end(); ++at) {
        if (at->second == this) {
            _keepers.erase(at);
            break;
        }
    }
}

void
RigExecKeptEdit::Ready()
{
    if (_stage) {
        const RigExecOneEdit once(_stage);
    }
}

RigExecOneEdit::RigExecOneEdit(const UsdStagePtr &stage) : _stage(stage)
{
    if (!stage || _current || !stage->GetEditTarget().IsValid() ||
        !stage->GetEditTarget().GetLayer()->PermissionToEdit()) {
        return;
    }
    RigExecKeptEdit *keeper = nullptr;
    {
        const std::lock_guard<std::mutex> lock(_keepersLock);
        const auto found = _keepers.find(get_pointer(stage));
        if (found != _keepers.end() && found->second->_stage == stage) {
            keeper = found->second;
        }
    }
    if (keeper) {
        _private = std::move(keeper->_private);
        if (_private && _private->Serves(stage)) {
            try {
                _private->Follow();
            } catch (const std::exception &) {
                _private.reset();
            }
        } else {
            _private.reset();
        }
    }
    if (!_private) {
        _private = _Private::Open(stage);
    }
    if (_private) {
        if (keeper) {
            keeper->_private = _private;
        }
        _stage = _private->stage;
        _current = get_pointer(_private->stage);
    }
}

std::shared_ptr<RigExecOneEdit::_Private>
RigExecOneEdit::_Private::Open(const UsdStagePtr &stage)
{
    std::shared_ptr<_Private> opened;
    TfErrorMark mark;
    const SdfLayerHandle root = stage->GetRootLayer();
    const SdfLayerHandle session = stage->GetSessionLayer();
    _StandIns standIns{stage, stage->GetEditTarget().GetLayer()};
    const SdfLayerRefPtr newRoot = standIns.For(root);
    const SdfLayerRefPtr newSession = standIns.For(session);
    if (standIns.copy) {
        const UsdEditTarget target =
            _Retarget(stage->GetEditTarget(), standIns.copy);
        const UsdStageRefPtr made =
            target.IsValid()
                ? _OpenLike(stage, newRoot ? SdfLayerHandle(newRoot) : root,
                            newSession ? SdfLayerHandle(newSession) : session)
                : nullptr;
        if (made) {
            made->SetEditTarget(target);
            opened = std::make_shared<_Private>(stage, made, standIns);
        }
    }
    // Whatever kept the private stage from opening is not the caller's.
    mark.Clear();
    return opened;
}

RigExecOneEdit::~RigExecOneEdit()
{
    if (_private) {
        _current = nullptr;
    }
}

void
RigExecOneEdit::Commit()
{
    if (!_private || _private->changes.paths.empty()) {
        return;
    }
    SdfChangeBlock block;
    _Transfer(_private->copy, _private->target, _private->changes.paths)
        .Spec(SdfPath::AbsoluteRootPath());
}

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
