// The stage's files -- see files.h.
#include "files.h"

#include "live.h"

#include "pxr/base/tf/errorMark.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/ar/resolver.h"
#include "pxr/usd/sdf/assetPath.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/fileFormat.h"
#include "pxr/usd/sdf/layerUtils.h"
#include "pxr/usd/sdf/listOp.h"
#include "pxr/usd/sdf/payload.h"
#include "pxr/usd/sdf/reference.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/sdf/types.h"

#include <algorithm>
#include <filesystem>
#include <functional>
#include <optional>

namespace ovrig {

namespace {

using Remap = std::function<std::string(const std::string &)>;

std::string
Normal(const std::string &path)
{
    return TfNormPath(TfAbsPath(path));
}

std::string
Errors(const TfErrorMark &mark, const std::string &fallback)
{
    std::string text;
    for (auto it = mark.GetBegin(); it != mark.GetEnd(); ++it) {
        if (!text.empty()) {
            text += "; ";
        }
        text += it->GetCommentary();
    }
    return text.empty() ? fallback : text;
}

bool
RemapAsset(SdfAssetPath *asset, const Remap &remap)
{
    const std::string &was = asset->GetAssetPath();
    const std::string now = remap(was);
    if (now == was) {
        return false;
    }
    *asset = SdfAssetPath(now);
    return true;
}

bool
RemapValue(VtValue *value, const Remap &remap)
{
    if (value->IsHolding<SdfAssetPath>()) {
        SdfAssetPath asset = value->UncheckedGet<SdfAssetPath>();
        if (!RemapAsset(&asset, remap)) {
            return false;
        }
        *value = asset;
        return true;
    }
    if (value->IsHolding<VtArray<SdfAssetPath>>()) {
        VtArray<SdfAssetPath> assets =
            value->UncheckedGet<VtArray<SdfAssetPath>>();
        bool changed = false;
        for (size_t i = 0; i < assets.size(); ++i) {
            SdfAssetPath asset = assets.AsConst()[i];
            if (RemapAsset(&asset, remap)) {
                assets[i] = asset;
                changed = true;
            }
        }
        if (changed) {
            *value = assets;
        }
        return changed;
    }
    if (value->IsHolding<SdfReferenceListOp>()) {
        SdfReferenceListOp op = value->UncheckedGet<SdfReferenceListOp>();
        bool changed = false;
        op.ModifyOperations(
            [&](const SdfReference &ref) -> std::optional<SdfReference> {
                const std::string now = remap(ref.GetAssetPath());
                if (now == ref.GetAssetPath()) {
                    return ref;
                }
                changed = true;
                SdfReference moved = ref;
                moved.SetAssetPath(now);
                return moved;
            });
        if (changed) {
            *value = op;
        }
        return changed;
    }
    if (value->IsHolding<SdfPayloadListOp>()) {
        SdfPayloadListOp op = value->UncheckedGet<SdfPayloadListOp>();
        bool changed = false;
        op.ModifyOperations(
            [&](const SdfPayload &payload) -> std::optional<SdfPayload> {
                const std::string now = remap(payload.GetAssetPath());
                if (now == payload.GetAssetPath()) {
                    return payload;
                }
                changed = true;
                SdfPayload moved = payload;
                moved.SetAssetPath(now);
                return moved;
            });
        if (changed) {
            *value = op;
        }
        return changed;
    }
    if (value->IsHolding<VtDictionary>()) {
        VtDictionary dictionary = value->UncheckedGet<VtDictionary>();
        bool changed = false;
        for (auto &entry : dictionary) {
            changed = RemapValue(&entry.second, remap) || changed;
        }
        if (changed) {
            *value = dictionary;
        }
        return changed;
    }
    if (value->IsHolding<SdfTimeSampleMap>()) {
        SdfTimeSampleMap samples = value->UncheckedGet<SdfTimeSampleMap>();
        bool changed = false;
        for (auto &sample : samples) {
            changed = RemapValue(&sample.second, remap) || changed;
        }
        if (changed) {
            *value = samples;
        }
        return changed;
    }
    return false;
}

// Passes every asset path the layer authors through `remap`, and with
// `write` stores what comes back. An attribute's values are read only when
// its type is asset, so a layer of animation is not walked sample by
// sample.
void
VisitAssets(const SdfLayerHandle &layer, const Remap &remap, bool write)
{
    std::vector<SdfPath> paths;
    layer->Traverse(SdfPath::AbsoluteRootPath(),
                    [&](const SdfPath &path) { paths.push_back(path); });
    for (const SdfPath &path : paths) {
        const bool property = path.IsPropertyPath();
        bool assetTyped = false;
        if (property) {
            const VtValue type = layer->GetField(path, SdfFieldKeys->TypeName);
            const std::string name =
                type.IsHolding<TfToken>()
                    ? type.UncheckedGet<TfToken>().GetString()
                    : std::string();
            assetTyped = name == "asset" || name == "asset[]";
        }
        for (const TfToken &field : layer->ListFields(path)) {
            const bool values = field == SdfFieldKeys->Default ||
                                field == SdfFieldKeys->TimeSamples;
            if (values && !assetTyped) {
                continue;
            }
            VtValue value = layer->GetField(path, field);
            bool changed = false;
            if (field == SdfFieldKeys->SubLayers &&
                value.IsHolding<std::vector<std::string>>()) {
                std::vector<std::string> subs =
                    value.UncheckedGet<std::vector<std::string>>();
                for (std::string &sub : subs) {
                    const std::string now = remap(sub);
                    changed = changed || now != sub;
                    sub = now;
                }
                if (changed) {
                    value = subs;
                }
            } else {
                changed = RemapValue(&value, remap);
            }
            if (changed && write) {
                layer->SetField(path, field, value);
            }
        }
    }
}

// Counts the asset paths anchored at `from` and, with a directory, spells
// each for a layer kept there.
struct Anchor {
    SdfLayerHandle from;
    std::optional<std::filesystem::path> to;
    RootAssets found;

    std::string operator()(const std::string &asset)
    {
        if (asset.empty()) {
            return asset;
        }
        ArResolver &resolver = ArGetResolver();
        const std::string anchored =
            TfIsRelativePath(asset)
                ? SdfComputeAssetPathRelativeToLayer(from, asset)
                : asset;
        if (resolver.Resolve(anchored).empty()) {
            ++found.unresolved;
        }
        if (anchored == asset) {
            return asset;
        }
        ++found.relative;
        if (!to) {
            return asset;
        }
        const std::filesystem::path relative =
            std::filesystem::u8path(anchored).lexically_relative(*to);
        if (relative.empty()) {
            // Another drive: only the whole path reaches it.
            return anchored;
        }
        const std::string text = relative.generic_u8string();
        return TfStringStartsWith(text, "../") ? text : "./" + text;
    }
};

std::filesystem::path
DirectoryOf(const std::string &file)
{
    return std::filesystem::u8path(Normal(file)).parent_path();
}

} // namespace

std::vector<FileLayer>
FileLayers(const UsdStageRefPtr &stage)
{
    const SdfLayerHandle root = stage->GetRootLayer();
    const SdfLayerHandle session = stage->GetSessionLayer();
    const SdfLayerHandleVector stack = stage->GetLayerStack(false);
    auto rank = [&](const SdfLayerHandle &layer) {
        return size_t(std::find(stack.begin(), stack.end(), layer) -
                      stack.begin());
    };
    SdfLayerHandleVector layers = stage->GetUsedLayers(false);
    layers.erase(std::remove_if(layers.begin(), layers.end(),
                                [&](const SdfLayerHandle &layer) {
                                    return !layer || layer == session ||
                                           layer->IsAnonymous() ||
                                           IsLiveAddress(
                                               layer->GetIdentifier()) ||
                                           layer->GetRealPath().empty();
                                }),
                 layers.end());
    std::sort(layers.begin(), layers.end(),
              [&](const SdfLayerHandle &a, const SdfLayerHandle &b) {
                  const size_t ra = rank(a), rb = rank(b);
                  return ra != rb ? ra < rb
                                  : a->GetRealPath() < b->GetRealPath();
              });
    std::vector<FileLayer> out;
    out.reserve(layers.size());
    for (const SdfLayerHandle &layer : layers) {
        FileLayer entry;
        entry.path = TfNormPath(layer->GetRealPath());
        entry.name = TfGetBaseName(entry.path);
        entry.dirty = layer->IsDirty();
        entry.root = layer == root;
        entry.writable = layer->PermissionToSave();
        out.push_back(std::move(entry));
    }
    return out;
}

bool
SaveLayers(const UsdStageRefPtr &stage, const std::vector<std::string> &paths,
           std::string *error)
{
    std::vector<std::string> wanted;
    for (const std::string &path : paths) {
        wanted.push_back(TfNormPath(path));
    }
    const SdfLayerHandle session = stage->GetSessionLayer();
    for (const SdfLayerHandle &layer : stage->GetUsedLayers(false)) {
        if (!layer || layer == session || layer->IsAnonymous() ||
            IsLiveAddress(layer->GetIdentifier())) {
            continue;
        }
        const std::string path = TfNormPath(layer->GetRealPath());
        const auto at = std::find(wanted.begin(), wanted.end(), path);
        if (at == wanted.end()) {
            continue;
        }
        wanted.erase(at);
        if (!layer->IsDirty()) {
            continue;
        }
        if (!layer->PermissionToSave()) {
            *error = TfGetBaseName(path) + " cannot be written";
            return false;
        }
        TfErrorMark mark;
        if (!layer->Save() || !mark.IsClean()) {
            *error = Errors(mark, TfGetBaseName(path) + " was not saved");
            mark.Clear();
            return false;
        }
    }
    if (!wanted.empty()) {
        *error = TfGetBaseName(wanted.front()) + " is not a layer of the stage";
        return false;
    }
    return true;
}

RootAssets
ReadRootAssets(const SdfLayerHandle &root)
{
    Anchor anchor{root, std::nullopt, {}};
    VisitAssets(root, std::ref(anchor), false);
    return anchor.found;
}

bool
ExportRoot(const SdfLayerHandle &root, const std::string &to,
           const std::string &anchor, std::string *error)
{
    if (TfStringToLower(TfGetExtension(to)) == "usdz") {
        *error = "a usdz package is not written from here";
        return false;
    }
    const SdfLayerRefPtr copy =
        SdfLayer::CreateAnonymous("export." + root->GetFileExtension());
    copy->TransferContent(root);
    Anchor moved{root, std::nullopt, {}};
    const bool beside = !anchor.empty() &&
                        DirectoryOf(anchor) == DirectoryOf(root->GetRealPath());
    if (!anchor.empty() && !beside) {
        moved.to = DirectoryOf(anchor);
    }
    VisitAssets(copy, std::ref(moved), true);
    if (anchor.empty() && moved.found.relative > 0) {
        *error = TfStringPrintf(
            "%u asset paths are relative to %s and would not resolve there",
            moved.found.relative, root->GetDisplayName().c_str());
        return false;
    }
    TfErrorMark mark;
    if (!copy->Export(to) || !mark.IsClean()) {
        *error = Errors(mark, "could not write " + to);
        mark.Clear();
        return false;
    }
    return true;
}

bool
AdoptRoot(const SdfLayerHandle &root, const std::string &path,
          std::string *error)
{
    const std::string file = Normal(path);
    if (SdfFileFormat::FindByExtension(TfGetExtension(file)) !=
        root->GetFileFormat()) {
        *error = "Save as keeps the file type: ." + root->GetFileExtension();
        return false;
    }
    if (const SdfLayerHandle open = SdfLayer::Find(file);
        open && open != root) {
        *error = TfGetBaseName(file) + " is open as a layer";
        return false;
    }
    TfErrorMark mark;
    const std::filesystem::path to = DirectoryOf(file);
    {
        // One round of changes, so the stage never composes the layer with
        // its new paths at its old place.
        SdfChangeBlock block;
        if (root->GetRealPath().empty() ||
            to != DirectoryOf(root->GetRealPath())) {
            Anchor moved{root, to, {}};
            VisitAssets(root, std::ref(moved), true);
        }
        if (TfNormPath(root->GetRealPath()) != file) {
            root->SetIdentifier(file);
        }
    }
    if (!mark.IsClean() || !root->Save(true) || !mark.IsClean()) {
        *error = Errors(mark, "could not save " + file);
        mark.Clear();
        return false;
    }
    return true;
}

} // namespace ovrig
