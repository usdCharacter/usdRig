// Control wires -- see guides.h.
#include "guides.h"

#include "pxr/base/gf/quatf.h"
#include "pxr/base/gf/vec3d.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/imageable.h"
#include "pxr/usd/usdGeom/tokens.h"

#include <algorithm>
#include <cmath>

namespace ovrig {
namespace {

struct Tokens {
    TfToken shape{"guide:shape"};
    TfToken points{"guide:points"};
    TfToken counts{"guide:curveVertexCounts"};
    TfToken planeNormal{"guide:planeNormal"};
    TfToken drawMode{"guide:drawMode"};
    TfToken scale[3] = {TfToken("guide:scaleX"), TfToken("guide:scaleY"),
                        TfToken("guide:scaleZ")};
    TfToken offset{"guide:offset"};
    TfToken orient{"guide:orient"};
    TfToken color{"guide:displayColor"};
    TfToken opacity{"guide:displayOpacity"};
    TfToken invert{"guide:displayOpacityInvert"};
    TfToken floor{"guide:displayOpacityMin"};
    TfToken circle{"circle"}, box{"box"}, cube{"cube"}, sphere{"sphere"},
        diamond{"diamond"}, pyramid{"pyramid"}, custom{"custom"},
        geometry{"geometry"}, x{"X"}, z{"Z"};
};

const Tokens &
T()
{
    static const Tokens *tokens = new Tokens;
    return *tokens;
}

using Polyline = std::vector<GfVec3f>;

template <typename V>
bool
Read(const UsdPrim &prim, const TfToken &name, V *out,
     UsdTimeCode time = UsdTimeCode::Default())
{
    const UsdAttribute attr = prim.GetAttribute(name);
    return attr && attr.Get(out, time);
}

Polyline
Ring(int a, int b, int n = 32)
{
    Polyline ring;
    for (int i = 0; i <= n; ++i) {
        const double t = 2.0 * M_PI * i / n;
        GfVec3f p(0.0f);
        p[a] = float(std::cos(t));
        p[b] = float(std::sin(t));
        ring.push_back(p);
    }
    return ring;
}

Polyline
Square(int a, int b, float level = 0.0f, int along = -1, bool tilted = false)
{
    Polyline square;
    for (int i = 0; i <= 4; ++i) {
        GfVec3f p(0.0f);
        if (along >= 0) {
            p[along] = level;
        }
        const int k = i % 4;
        if (tilted) {
            // Corners on the axes: a diamond's equator.
            const float s = (k < 2) ? 1.0f : -1.0f;
            p[(k % 2) ? b : a] = s;
        } else {
            p[a] = (k == 0 || k == 3) ? 1.0f : -1.0f;
            p[b] = (k < 2) ? 1.0f : -1.0f;
        }
        square.push_back(p);
    }
    return square;
}

// The unit shape, planar ones in XZ with their normal on +Y.
std::vector<Polyline>
UnitShape(const TfToken &shape)
{
    const Tokens &t = T();
    if (shape == t.circle) {
        return {Ring(0, 2)};
    }
    if (shape == t.box) {
        return {Square(0, 2)};
    }
    if (shape == t.sphere) {
        return {Ring(0, 2), Ring(0, 1), Ring(1, 2)};
    }
    if (shape == t.cube) {
        std::vector<Polyline> lines = {Square(0, 2, -1.0f, 1),
                                       Square(0, 2, 1.0f, 1)};
        for (float x : {-1.0f, 1.0f}) {
            for (float z : {-1.0f, 1.0f}) {
                lines.push_back({GfVec3f(x, -1, z), GfVec3f(x, 1, z)});
            }
        }
        return lines;
    }
    if (shape == t.diamond) {
        return {Square(0, 1, 0, -1, true), Square(1, 2, 0, -1, true),
                Square(0, 2, 0, -1, true)};
    }
    if (shape == t.pyramid) {
        std::vector<Polyline> lines = {Square(0, 2, -1.0f, 1)};
        for (float x : {-1.0f, 1.0f}) {
            for (float z : {-1.0f, 1.0f}) {
                lines.push_back({GfVec3f(x, -1, z), GfVec3f(0, 1, 0)});
            }
        }
        return lines;
    }
    return {};
}

// The first connection source's value, when the attribute has one.
template <typename V>
bool
Connected(const UsdAttribute &attr, UsdTimeCode time, V *out)
{
    SdfPathVector sources;
    if (!attr || !attr.GetConnections(&sources) || sources.empty()) {
        return false;
    }
    const UsdAttribute source =
        attr.GetStage()->GetAttributeAtPath(sources.front());
    if (!source) {
        return false;
    }
    VtValue held;
    if (!source.Get(&held, time)) {
        return false;
    }
    if (held.CanCast<V>()) {
        *out = held.Cast<V>().template UncheckedGet<V>();
        return true;
    }
    return false;
}

} // namespace

void
GuideIndex::Build(const std::vector<UsdPrim> &controls)
{
    const Tokens &t = T();
    _controls.clear();
    _lines.clear();
    _points.clear();
    for (const UsdPrim &prim : controls) {
        TfToken shape = t.circle, mode, normal;
        Read(prim, t.shape, &shape);
        Read(prim, t.drawMode, &mode);
        Read(prim, t.planeNormal, &normal);
        std::vector<Polyline> lines;
        if (shape == t.custom) {
            VtVec3fArray points;
            VtIntArray counts;
            Read(prim, t.points, &points);
            Read(prim, t.counts, &counts);
            size_t at = 0, total = 0;
            bool valid = mode != t.geometry && !counts.empty();
            for (int count : counts) {
                valid = valid && count >= 2;
                total += size_t(std::max(count, 0));
            }
            if (!valid || total != points.size()) {
                continue;
            }
            for (int count : counts) {
                lines.emplace_back(points.begin() + at,
                                   points.begin() + at + count);
                at += size_t(count);
            }
        } else {
            lines = UnitShape(shape);
            const bool planar = shape == t.circle || shape == t.box;
            if (planar && (normal == t.x || normal == t.z)) {
                const int to = normal == t.x ? 0 : 2;
                for (Polyline &line : lines) {
                    for (GfVec3f &p : line) {
                        std::swap(p[1], p[to]);
                    }
                }
            }
        }
        if (lines.empty()) {
            continue;
        }
        GfVec3f scale(1.0f);
        bool sized = true;
        for (int k = 0; k < 3; ++k) {
            double s = 1.0;
            Read(prim, t.scale[k], &s);
            sized = sized && std::isfinite(s) && s > 0.0;
            scale[k] = float(s);
        }
        if (!sized) {
            continue;
        }
        GfVec3d offset(0.0);
        GfQuatf orient(1.0f);
        Read(prim, t.offset, &offset);
        Read(prim, t.orient, &orient);
        orient.Normalize();
        Control control{prim, uint32_t(_lines.size()), uint32_t(lines.size())};
        for (const Polyline &line : lines) {
            GuideLine out;
            out.control = prim.GetPath();
            out.first = uint32_t(_points.size());
            out.count = uint32_t(line.size());
            for (const GfVec3f &p : line) {
                _points.push_back(orient.Transform(GfCompMult(p, scale)) +
                                  GfVec3f(offset));
            }
            _lines.push_back(out);
        }
        _controls.push_back(control);
    }
}

void
GuideIndex::Lines(UsdTimeCode time, std::vector<GuideLine> *lines) const
{
    const Tokens &t = T();
    lines->clear();
    for (const Control &control : _controls) {
        const UsdPrim &prim = control.prim;
        if (!prim || UsdGeomImageable(prim).ComputeVisibility(time) ==
                         UsdGeomTokens->invisible) {
            continue;
        }
        GfVec3f color(1.0f, 0.85f, 0.2f);
        const UsdAttribute colorAttr = prim.GetAttribute(t.color);
        if (!Connected(colorAttr, time, &color) && colorAttr) {
            colorAttr.Get(&color, time);
        }
        float opacity = 1.0f;
        const UsdAttribute opacityAttr = prim.GetAttribute(t.opacity);
        double source = 1.0;
        if (Connected(opacityAttr, time, &source)) {
            bool invert = false;
            float floor = 0.15f;
            Read(prim, t.invert, &invert);
            Read(prim, t.floor, &floor);
            const double v = invert ? 1.0 - source : source;
            opacity = std::max(float(std::clamp(v, 0.0, 1.0)), floor);
        } else if (opacityAttr) {
            opacityAttr.Get(&opacity, time);
        }
        for (uint32_t i = 0; i < control.lineCount; ++i) {
            GuideLine line = _lines[control.firstLine + i];
            line.rgba = GfVec4f(color[0], color[1], color[2],
                                std::clamp(opacity, 0.0f, 1.0f));
            lines->push_back(line);
        }
    }
}

} // namespace ovrig
