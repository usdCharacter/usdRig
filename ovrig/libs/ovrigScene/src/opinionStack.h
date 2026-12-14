// Every opinion a prim's composition holds, key by key, strongest first,
// with the arc that brings each in and why a weaker one loses. Read from
// the prim index's nodes in strength order, the walk value resolution
// makes, so the order is the composition's and no guess from layer order.
#ifndef OVRIG_SCENE_OPINION_STACK_H
#define OVRIG_SCENE_OPINION_STACK_H

#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/prim.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// How a layer reaches the prim. The numbers are ovrig_stack_arc_t's.
enum class StackArc {
    Local = 0,
    Reference = 1,
    Payload = 2,
    Inherit = 3,
    Specialize = 4,
    Variant = 5,
    Relocate = 6,
    Fallback = 7
};

struct StackOpinion {
    int kind = 0; // ovrig_opinion_kind_t
    std::string key;
    SdfLayerHandle layer; // null for a schema fallback
    SdfPath spec;         // the spec in its layer
    StackArc arc = StackArc::Local;
    SdfPath introducedAt;     // the prim whose spec authors the arc
    std::string introducedIn; // the layer that spec is in, by name
    std::string value;
    uint32_t samples = 0;
    bool spline = false;
    bool blocks = false;    // a value block: nothing weaker is read
    bool winning = false;   // it is, or adds to, the resolved value
    bool additive = false;  // a list edit or a dictionary, which combines
    std::string reason;     // why it loses; empty when it wins
    bool session = false;   // a local opinion of a session layer
    bool rootLayer = false; // in the stage's root layer
};

// One line for a value, and whether it only edits the weaker opinions.
using DescribeValue = std::function<std::string(const VtValue &, bool *)>;

// A prim's opinions: its metadata by field name, then its properties by
// name, each key's opinions together and strongest first. An attribute
// with a schema fallback ends in it.
std::vector<StackOpinion> ReadOpinionStacks(const UsdPrim &prim,
                                            const DescribeValue &describe);

} // namespace ovrig

#endif
