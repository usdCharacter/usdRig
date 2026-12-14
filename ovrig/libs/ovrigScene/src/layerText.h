// A layer as text: the layers a stage can show, where each spec starts in
// a layer's usda text, parsing edited text, and the delta between the
// parsed text and the layer it came from. The layer is never replaced: an
// edit is the list of specs and fields that differ, which the scene applies
// as one undo step.
#ifndef OVRIG_SCENE_LAYER_TEXT_H
#define OVRIG_SCENE_LAYER_TEXT_H

#include "pxr/base/tf/token.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

struct TextLayer {
    SdfLayerHandle layer;
    std::string identifier;
    std::string name;
    bool writable = false;  // an edit can be made and, for a file, saved
    bool session = false;   // the session layer or one it sublayers
    bool anonymous = false; // no file
    bool local = false;     // in the root layer stack
    bool editTarget = false;
    bool dirty = false;
};

// Every layer the stage uses: the root layer stack, session layers first,
// in strength order, then the layers arcs reach, by name.
std::vector<TextLayer> TextLayers(const UsdStageRefPtr &stage);

// A place in a text: both count from 1, the column in bytes.
struct TextPlace {
    uint32_t line = 0;
    uint32_t column = 0;
};

// Where each spec starts in a layer's text as SdfLayer::ExportToString
// writes it: a prim at its specifier, a variant set at `variantSet`, a
// variant at its name, a property at the first statement that names it.
std::map<SdfPath, TextPlace> ScanSpecs(const std::string &text);

struct TextError {
    uint32_t line = 0; // 0: the parser gave no place
    uint32_t column = 0;
    std::string message;
};

// Parses usda text into an anonymous layer, or says where it is wrong.
SdfLayerRefPtr ParseText(const std::string &text, TextError *error);

// One difference between an edited text's layer and the live one.
struct TextOp {
    enum Kind {
        Field,   // set `field` of the spec at `path` to `value`; empty erases
        Replace, // make the prim or property spec at `path`, with all under
                 // it, what the edited layer holds there: nothing removes it
        Order    // put the prim children of `path` in `order`
    } kind = Field;
    SdfPath path;
    TfToken field;
    VtValue value;
    std::vector<TfToken> order;
};

// What turns `live` into `edited`, touching only the specs that differ.
// Property and variant order is not layer content. A change inside a
// variant replaces the prim that owns the variant set.
std::vector<TextOp> DiffLayers(const SdfLayerHandle &edited,
                               const SdfLayerHandle &live);

// Puts a prim spec's children, or the root prims, in `order`; children it
// does not name keep their order after those it does.
void SetChildOrder(const SdfLayerHandle &layer, const SdfPath &parent,
                   const std::vector<TfToken> &order);

} // namespace ovrig

#endif
