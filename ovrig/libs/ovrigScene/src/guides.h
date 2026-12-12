// Control wires: the guide curves a RigExecControl draws as, in the
// control's own frame, for the viewport to place at the posed control and
// pick by. The shapes follow rigExecSchema's guide:* attributes (unit
// circle, box, cube, sphere, diamond, pyramid, or custom polylines; plane
// normal, per-axis scale, orient, offset), and a connected opacity follows
// its source the way the imaging bridge does.
#ifndef OVRIG_SCENE_GUIDES_H
#define OVRIG_SCENE_GUIDES_H

#include "pxr/base/gf/vec3f.h"
#include "pxr/base/gf/vec4f.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstdint>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

// One polyline of a control's wire.
struct GuideLine {
    SdfPath control;
    GfVec4f rgba{1.0f, 0.85f, 0.2f, 1.0f};
    uint32_t first = 0; // into the points
    uint32_t count = 0;
};

class GuideIndex {
public:
    // Reads every wire control's shape again.
    void Build(const std::vector<UsdPrim> &controls);

    // The lines of the controls visible at a time, coloured for it, and
    // the points they index (control-local).
    void Lines(UsdTimeCode time, std::vector<GuideLine> *lines) const;
    const std::vector<GfVec3f> &Points() const
    {
        return _points;
    }

private:
    struct Control {
        UsdPrim prim;
        uint32_t firstLine = 0;
        uint32_t lineCount = 0;
    };
    std::vector<Control> _controls;
    std::vector<GuideLine> _lines;
    std::vector<GfVec3f> _points;
};

} // namespace ovrig

#endif
