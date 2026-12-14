// The stage's files: which layers have unsaved edits, saving them, and
// moving the root layer to another file. An asset path written relative to
// the root layer (a sublayer, a reference, a payload, an asset value) names
// a file beside it, so a root layer saved elsewhere has those paths written
// again from its new place.
#ifndef OVRIG_SCENE_FILES_H
#define OVRIG_SCENE_FILES_H

#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/stage.h"

#include <cstdint>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

struct FileLayer {
    std::string path; // the file it saves to, with '/' separators
    std::string name;
    bool dirty = false;
    bool root = false;
    bool writable = false;
};

// Every layer the stage uses that is a file, the root layer first, then
// its layer stack, then the rest by path. The session layer and anonymous
// layers are left out.
std::vector<FileLayer> FileLayers(const UsdStageRefPtr &stage);

// Saves those of `paths` that have unsaved edits.
bool SaveLayers(const UsdStageRefPtr &stage,
                const std::vector<std::string> &paths, std::string *error);

struct RootAssets {
    uint32_t relative = 0;   // asset paths anchored at the root layer
    uint32_t unresolved = 0; // asset paths that name nothing
};

RootAssets ReadRootAssets(const SdfLayerHandle &root);

// Writes a copy of the root layer to `to`, with its relative asset paths
// written for a file at `anchor`. With no anchor the copy is for a place
// no local path reaches, and a layer with relative asset paths is refused.
bool ExportRoot(const SdfLayerHandle &root, const std::string &to,
                const std::string &anchor, std::string *error);

// Makes `path` the root layer's file and saves it there. The layer object
// and so the stage, the edit target and the undo steps stay.
bool AdoptRoot(const SdfLayerHandle &root, const std::string &path,
               std::string *error);

} // namespace ovrig

#endif
