// Animation layers: the RigExecAnimLayer stack under a rig root, the mix
// its RigExecFloatMathMover prims make of an avar, and the edits that
// author both.
// A stack is a Scope named AnimLayers under the rig root; its children are
// the layers, top layer first, and RigExec runs the bottom one first. A
// layer animates an avar with one mover, whose weight follows the layer's
// influence. The avar's own value is what the stack blends over.
#ifndef OVRIG_SCENE_ANIM_LAYERS_H
#define OVRIG_SCENE_ANIM_LAYERS_H

#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"

#include <string>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

struct AnimLayerInfo {
    UsdPrim prim;
    bool replace = false;
    bool lock = false;
    bool audible = true; // not muted, and soloed if any layer is
};

struct AnimLayerStack {
    UsdPrim rig;
    UsdPrim scope;                     // invalid when the rig has none
    std::vector<AnimLayerInfo> layers; // bottom first
    int active = -1;                   // index in layers
};

// The stack of the rig root at or above `prim`. False when no rig root is.
bool ReadAnimLayerStack(const UsdPrim &prim, AnimLayerStack *out);

// Whether a layer can animate `attr`: a varying, unconnected, scalar
// float or double avar of a control under a rig root.
bool IsLayerable(const UsdAttribute &attr);

// The avar's value at `time` with the layers mixed over `base`, as RigExec
// computes it. False when no layer animates the avar.
bool LayeredValue(const UsdAttribute &avar, double time, double base,
                  double *out);

// The inputs:defaultWeight of every mover on the avar.
SdfPathVector LayerMoverWeights(const UsdAttribute &avar);

// The inputs:value of every mover on the avar: where its layers key it.
SdfPathVector LayerMoverValues(const UsdAttribute &avar);

// A layer's name as the stack shows it: its displayName, else its name.
std::string AnimLayerName(const UsdPrim &layer);

// A key on an avar, routed to a layer.
struct LayerKey {
    UsdPrim layer;
    UsdPrim mover;     // invalid when the layer has none for the avar yet
    SdfPath moverPath; // where it is, or goes
    TfToken operation; // a new mover's rigExec:operation
    bool enabled = true;
    // The layer's mover is there but turned off at the key's time: the key
    // turns it on, or it would not show.
    bool off = false;
    // (time, value) for the mover's inputs:value. A new replace mover also
    // takes in what the avar shows at each time it is keyed below.
    std::vector<std::pair<double, double>> keys;
};

enum class LayerKeyPlan { Unlayered, Blocked, Planned };

// Where keying `value` on `avar` at `time` goes. Unlayered when the avar's
// rig has no layers or the avar cannot be layered: the key is the avar's
// own. Blocked, with `why`, when no value on the layer the key belongs to
// can show `value`.
LayerKeyPlan PlanLayerKey(const UsdAttribute &avar, double time, double value,
                          LayerKey *out, std::string *why);

// Authors the plan's mover, without its keys, in the edit target.
bool CreateLayerMover(const UsdStagePtr &stage, const LayerKey &key,
                      const SdfPath &avar);

// Turns the plan's mover on in the edit target. False when it stays off at
// `time`, which a stronger layer or a keyed inputs:enabled can do.
bool EnableLayerMover(const LayerKey &key, double time);

// Where the rig's stack is, or would be made.
SdfPath AnimLayerScopePath(const UsdPrim &rig);

// The stack edits (ovrig_anim_layer_op_t). `target` is the rig root for an
// add and the layer otherwise. False with `why` when one cannot be done.
bool AddAnimLayer(const UsdPrim &rig, const std::string &name,
                  std::string *why);
bool RemoveAnimLayer(const UsdPrim &layer, std::string *why);
bool MoveAnimLayer(const UsdPrim &layer, bool up, std::string *why);
bool ActivateAnimLayer(const UsdPrim &layer, std::string *why);
bool SetAnimLayerBlend(const UsdPrim &layer, bool replace, std::string *why);
// Sets the layer's displayName. The prim keeps its name, and so its path.
bool RenameAnimLayer(const UsdPrim &layer, const std::string &name,
                     std::string *why);
// `color` is #rrggbb.
bool SetAnimLayerColor(const UsdPrim &layer, const std::string &color,
                       std::string *why);
// A copy directly above the layer, made active.
bool DuplicateAnimLayer(const UsdPrim &layer, std::string *why);
// Bakes the layer into the one below: at every time either is keyed, what
// the two show together becomes the lower layer's value, the lower layer
// becomes a full-influence replace layer and is made active, and this
// layer leaves the stack.
bool MergeAnimLayerDown(const UsdPrim &layer, std::string *why);

} // namespace ovrig

#endif
