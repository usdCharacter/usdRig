// Touch regions -- see touch.h.
#include "touch.h"

#include "rigExecSchema/schemaTokens.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usdGeom/mesh.h"
#include "pxr/usd/usdGeom/xformCache.h"

#include <algorithm>
#include <map>
#include <utility>

namespace ovrig {

namespace {

const TfToken &
Token(const char *name)
{
    // Leaked on purpose: interned for the life of the process.
    static auto *cache = new std::map<std::string, TfToken>;
    auto it = cache->find(name);
    if (it == cache->end()) {
        it = cache->emplace(name, TfToken(name)).first;
    }
    return it->second;
}

SdfPath
FirstTarget(const UsdPrim &prim, const char *name)
{
    SdfPathVector targets;
    if (UsdRelationship rel = prim.GetRelationship(Token(name))) {
        rel.GetForwardedTargets(&targets);
    }
    return targets.empty() ? SdfPath() : targets.front().GetPrimPath();
}

template <typename T>
T
Uniform(const UsdPrim &prim, const char *name, const T &fallback)
{
    T value = fallback;
    if (UsdAttribute attr = prim.GetAttribute(Token(name))) {
        attr.Get(&value);
    }
    return value;
}

// The colour with its brightest channel at value: hue and saturation kept,
// black becomes grey.
GfVec3f
ScaledTo(const GfVec3f &color, float value)
{
    const float top = std::max({color[0], color[1], color[2]});
    if (top <= 0.0f) {
        return GfVec3f(value);
    }
    GfVec3f out = color * (value / top);
    for (int k = 0; k < 3; ++k) {
        out[k] = std::clamp(out[k], 0.0f, 1.0f);
    }
    return out;
}

} // namespace

void
TouchIndex::Build(const UsdStageRefPtr &stage)
{
    _regions.clear();
    _meshes.clear();
    std::map<SdfPath, size_t> meshOf;
    const auto add = [&](const SdfPath &meshPath, bool touched) {
        auto entry = std::make_unique<TouchMesh>();
        entry->path = meshPath;
        entry->touched = touched;
        const UsdGeomMesh geom(stage->GetPrimAtPath(meshPath));
        VtVec3fArray rest;
        if (geom) {
            geom.GetFaceVertexCountsAttr().Get(&entry->counts);
            geom.GetFaceVertexIndicesAttr().Get(&entry->indices);
            geom.GetPointsAttr().Get(&rest);
            entry->varying = geom.GetPointsAttr().ValueMightBeTimeVarying();
            entry->valid = entry->geometry.SetTopology(
                entry->counts, entry->indices, rest.size());
        }
        if (entry->valid) {
            int start = 0;
            entry->starts.reserve(entry->counts.size());
            for (int c : entry->counts) {
                entry->starts.push_back(start);
                start += std::max(c, 0);
            }
        }
        const size_t index = _meshes.size();
        meshOf.emplace(meshPath, index);
        _meshes.push_back(std::move(entry));
        return index;
    };
    for (const UsdPrim &scope : stage->Traverse()) {
        if (scope.GetTypeName() != rigExec::SchemaType::RigExecTouchRegions) {
            continue;
        }
        const SdfPath meshPath = FirstTarget(scope, "rigExec:touch:mesh");
        const float alpha = std::clamp(
            Uniform<float>(scope, "rigExec:touch:alpha", 0.5f), 0.0f, 1.0f);
        const VtVec3fArray palette =
            Uniform<VtVec3fArray>(scope, "rigExec:touch:palette", {});
        const GfVec3f lead =
            ScaledTo(Uniform<GfVec3f>(scope, "rigExec:touch:leadColor",
                                      GfVec3f(0.054f, 0.42f, 0.187f)),
                     0.95f);
        const GfVec3f selected =
            ScaledTo(Uniform<GfVec3f>(scope, "rigExec:touch:selectedColor",
                                      GfVec3f(0.277f)),
                     0.62f);
        size_t mesh = size_t(-1);
        if (!meshPath.IsEmpty()) {
            const auto found = meshOf.find(meshPath);
            mesh = found == meshOf.end() ? add(meshPath, true) : found->second;
        }
        size_t nth = 0;
        for (const UsdPrim &child : scope.GetChildren()) {
            if (child.GetTypeName() !=
                rigExec::SchemaType::RigExecTouchRegion) {
                continue;
            }
            const TfToken element = Uniform<TfToken>(
                child, "rigExec:touch:elementType", Token("face"));
            if (element != Token("face")) {
                continue;
            }
            TouchRegion region;
            region.region = child.GetPath();
            region.mesh = meshPath;
            region.control = FirstTarget(child, "rigExec:touch:control");
            region.meshIndex = mesh;
            GfVec3f rgb(0.5f);
            if (!palette.empty()) {
                rgb = palette[nth % palette.size()];
            }
            // The schema gives rigExec:touch:color a fallback, so only an
            // authored colour takes the palette's place.
            const UsdAttribute own =
                child.GetAttribute(Token("rigExec:touch:color"));
            if (own && own.HasAuthoredValue()) {
                own.Get(&rgb);
            }
            region.color = GfVec4f(rgb[0], rgb[1], rgb[2], alpha);
            GfVec3f hover(1.0f, 0.6f, 0.0f);
            if (!palette.empty()) {
                const int hilight =
                    Uniform<int>(child, "rigExec:touch:hilight", 0);
                hover = palette[size_t(std::max(hilight, 0)) % palette.size()];
            } else if (own) {
                own.Get(&hover);
            }
            region.hover = ScaledTo(hover, 1.0f);
            region.lead = lead;
            region.selected = selected;
            const VtIntArray faces =
                Uniform<VtIntArray>(child, "rigExec:touch:faces", {});
            if (mesh != size_t(-1) && _meshes[mesh]->valid) {
                const int count = int(_meshes[mesh]->counts.size());
                for (int face : faces) {
                    if (face >= 0 && face < count) {
                        region.faces.push_back(face);
                    }
                }
            }
            _regions.push_back(std::move(region));
            ++nth;
        }
    }
    // Every other mesh the stage draws hides what is behind it.
    for (const UsdPrim &prim : stage->Traverse()) {
        const UsdGeomMesh geom(prim);
        if (!geom || meshOf.count(prim.GetPath())) {
            continue;
        }
        const TfToken purpose = geom.ComputePurpose();
        if (purpose == UsdGeomTokens->guide ||
            purpose == UsdGeomTokens->proxy ||
            geom.ComputeVisibility() == UsdGeomTokens->invisible) {
            continue;
        }
        add(prim.GetPath(), false);
    }
    for (size_t m = 0; m < _meshes.size(); ++m) {
        TouchMesh &mesh = *_meshes[m];
        if (!mesh.valid) {
            continue;
        }
        std::vector<int32_t> regionOf(mesh.counts.size(), -1);
        for (size_t r = 0; r < _regions.size(); ++r) {
            if (_regions[r].meshIndex != m) {
                continue;
            }
            for (int face : _regions[r].faces) {
                if (regionOf[face] < 0) {
                    regionOf[face] = int32_t(r);
                }
            }
        }
        mesh.geometry.SetFaceRegions(regionOf.data(), regionOf.size());
    }
}

void
TouchIndex::Pose(const UsdStageRefPtr &stage, UsdTimeCode time,
                 const MovedPoints &moved)
{
    UsdGeomXformCache xforms(time);
    for (const std::unique_ptr<TouchMesh> &entry : _meshes) {
        TouchMesh &mesh = *entry;
        if (!mesh.valid) {
            continue;
        }
        const UsdPrim prim = stage->GetPrimAtPath(mesh.path);
        if (!prim) {
            continue;
        }
        if (const VtVec3fArray *points = moved ? moved(mesh.path) : nullptr) {
            mesh.geometry.SetPoints(*points);
            mesh.posed = false;
        } else if (!mesh.posed || mesh.varying) {
            VtVec3fArray stagePoints;
            UsdGeomMesh(prim).GetPointsAttr().Get(&stagePoints, time);
            mesh.geometry.SetPoints(stagePoints);
            mesh.posed = true;
        }
        mesh.geometry.SetTransform(xforms.GetLocalToWorldTransform(prim));
    }
}

int
TouchIndex::Find(const SdfPath &region) const
{
    for (size_t i = 0; i < _regions.size(); ++i) {
        if (_regions[i].region == region) {
            return int(i);
        }
    }
    return -1;
}

bool
TouchIndex::Cast(const GfVec3d &origin, const GfVec3d &direction, size_t *mesh,
                 int *region, double *distance, bool drawn, int *face) const
{
    const GfVec3d unit = direction.GetNormalized();
    bool hit = false;
    double best = 0.0;
    for (size_t m = 0; m < _meshes.size(); ++m) {
        const TouchMesh &entry = *_meshes[m];
        if (!entry.valid || !entry.geometry.HasPoints() ||
            !(entry.touched || drawn)) {
            continue;
        }
        double t = 0.0;
        const int met = entry.geometry.Cast(origin, unit, &t);
        if (met < 0 || (hit && t >= best)) {
            continue;
        }
        hit = true;
        best = t;
        *mesh = m;
        *region = entry.geometry.GetFaceRegion(met);
        if (face) {
            *face = met;
        }
    }
    if (hit) {
        *distance = best;
    }
    return hit;
}

int
TouchIndex::NearestPoint(size_t mesh, int face, const GfVec3d &world) const
{
    if (mesh >= _meshes.size()) {
        return -1;
    }
    const TouchMesh &entry = *_meshes[mesh];
    if (!entry.valid || !entry.geometry.HasPoints() || face < 0 ||
        size_t(face) >= entry.starts.size()) {
        return -1;
    }
    int nearest = -1;
    double least = 0.0;
    const int start = entry.starts[face];
    for (int k = 0; k < entry.counts[face]; ++k) {
        const int point = entry.indices[start + k];
        const double away = (_WorldPoint(entry, point) - world).GetLengthSq();
        if (nearest < 0 || away < least) {
            nearest = point;
            least = away;
        }
    }
    return nearest;
}

bool
TouchIndex::NearestEdge(size_t mesh, int face, const GfVec3d &world,
                        int edge[2]) const
{
    if (mesh >= _meshes.size()) {
        return false;
    }
    const TouchMesh &entry = *_meshes[mesh];
    if (!entry.valid || !entry.geometry.HasPoints() || face < 0 ||
        size_t(face) >= entry.starts.size()) {
        return false;
    }
    bool found = false;
    double least = 0.0;
    const int start = entry.starts[face];
    const int count = entry.counts[face];
    for (int k = 0; k < count; ++k) {
        const int a = entry.indices[start + k];
        const int b = entry.indices[start + (k + 1) % count];
        const GfVec3d pa = _WorldPoint(entry, a);
        const GfVec3d ab = _WorldPoint(entry, b) - pa;
        const double length = ab.GetLengthSq();
        const double t =
            length > 0.0
                ? std::min(std::max(GfDot(world - pa, ab) / length, 0.0), 1.0)
                : 0.0;
        const double away = (pa + ab * t - world).GetLengthSq();
        if (a != b && (!found || away < least)) {
            found = true;
            least = away;
            edge[0] = std::min(a, b);
            edge[1] = std::max(a, b);
        }
    }
    return found;
}

bool
TouchIndex::Reach(const SdfPath &mesh, int face, const GfVec3d &world,
                  double radius, SurfaceReach *out)
{
    for (const std::unique_ptr<TouchMesh> &entry : _meshes) {
        if (entry->path != mesh) {
            continue;
        }
        if (!entry->valid || !entry->geometry.HasPoints()) {
            return false;
        }
        if (!entry->surface) {
            entry->surface = std::make_unique<SurfaceGraph>(
                entry->counts, entry->indices, entry->starts,
                entry->geometry.GetPoints().size());
        }
        entry->surface->Reach(entry->geometry.GetPoints(),
                              entry->geometry.GetTransform(), face, world,
                              radius, out);
        return true;
    }
    return false;
}

bool
TouchIndex::ReachFrom(const SdfPath &mesh, const std::vector<uint32_t> &sources,
                      double radius, bool alongSurface, SurfaceReach *out)
{
    for (const std::unique_ptr<TouchMesh> &entry : _meshes) {
        if (entry->path != mesh) {
            continue;
        }
        if (!entry->valid || !entry->geometry.HasPoints()) {
            return false;
        }
        if (!alongSurface) {
            NearPoints(entry->geometry.GetPoints(),
                       entry->geometry.GetTransform(), sources, radius, out);
            return true;
        }
        if (!entry->surface) {
            entry->surface = std::make_unique<SurfaceGraph>(
                entry->counts, entry->indices, entry->starts,
                entry->geometry.GetPoints().size());
        }
        entry->surface->ReachFrom(entry->geometry.GetPoints(),
                                  entry->geometry.GetTransform(), sources,
                                  radius, out);
        return true;
    }
    return false;
}

const TouchMesh *
TouchIndex::Mesh(const SdfPath &mesh) const
{
    for (const std::unique_ptr<TouchMesh> &entry : _meshes) {
        if (entry->path == mesh) {
            return entry->valid && entry->geometry.HasPoints() ? entry.get()
                                                               : nullptr;
        }
    }
    return nullptr;
}

GfVec3d
TouchIndex::_WorldPoint(const TouchMesh &mesh, int point) const
{
    const GfVec3d local(mesh.geometry.GetPoints()[point]);
    return mesh.geometry.GetTransform().Transform(local);
}

void
TouchIndex::Faces(int region, std::vector<GfVec3f> *centers,
                  std::vector<GfVec3f> *normals) const
{
    centers->clear();
    normals->clear();
    if (region < 0 || size_t(region) >= _regions.size()) {
        return;
    }
    const TouchRegion &r = _regions[region];
    if (r.meshIndex >= _meshes.size()) {
        return;
    }
    const TouchMesh &mesh = *_meshes[r.meshIndex];
    if (!mesh.valid || !mesh.geometry.HasPoints()) {
        return;
    }
    for (int face : r.faces) {
        const int start = mesh.starts[face];
        const int count = std::max(mesh.counts[face], 0);
        if (count < 3) {
            continue;
        }
        // Newell's normal, which holds for a polygon that is not flat.
        GfVec3d sum(0.0), normal(0.0);
        GfVec3d prev = _WorldPoint(mesh, mesh.indices[start + count - 1]);
        for (int k = 0; k < count; ++k) {
            const GfVec3d p = _WorldPoint(mesh, mesh.indices[start + k]);
            sum += p;
            normal[0] += (prev[1] - p[1]) * (prev[2] + p[2]);
            normal[1] += (prev[2] - p[2]) * (prev[0] + p[0]);
            normal[2] += (prev[0] - p[0]) * (prev[1] + p[1]);
            prev = p;
        }
        const double length = normal.GetLength();
        centers->push_back(GfVec3f(sum / double(count)));
        normals->push_back(length > 0.0 ? GfVec3f(normal / length)
                                        : GfVec3f(0.0f));
    }
}

void
TouchIndex::Polygons(int region, std::vector<uint32_t> *counts,
                     std::vector<GfVec3f> *points) const
{
    counts->clear();
    points->clear();
    if (region < 0 || size_t(region) >= _regions.size()) {
        return;
    }
    const TouchRegion &r = _regions[region];
    if (r.meshIndex >= _meshes.size()) {
        return;
    }
    const TouchMesh &mesh = *_meshes[r.meshIndex];
    if (!mesh.valid || !mesh.geometry.HasPoints()) {
        return;
    }
    for (int face : r.faces) {
        const int start = mesh.starts[face];
        const int count = std::max(mesh.counts[face], 0);
        if (count < 3) {
            continue;
        }
        counts->push_back(uint32_t(count));
        for (int k = 0; k < count; ++k) {
            points->push_back(
                GfVec3f(_WorldPoint(mesh, mesh.indices[start + k])));
        }
    }
}

std::vector<GfVec3f>
TouchIndex::Outline(int region) const
{
    std::vector<GfVec3f> out;
    if (region < 0 || size_t(region) >= _regions.size()) {
        return out;
    }
    const TouchRegion &r = _regions[region];
    if (r.meshIndex >= _meshes.size()) {
        return out;
    }
    const TouchMesh &mesh = *_meshes[r.meshIndex];
    if (!mesh.valid || !mesh.geometry.HasPoints()) {
        return out;
    }
    // An edge one face of the region uses is on its border; one two faces
    // share is inside it. The order is the first use, so the answer is
    // stable from pose to pose.
    std::map<std::pair<int, int>, std::pair<size_t, int>> uses;
    std::vector<std::pair<int, int>> order;
    for (int face : r.faces) {
        const int start = mesh.starts[face];
        const int count = std::max(mesh.counts[face], 0);
        for (int k = 0; k < count; ++k) {
            int a = mesh.indices[start + k];
            int b = mesh.indices[start + (k + 1) % count];
            if (a > b) {
                std::swap(a, b);
            }
            auto it = uses.find({a, b});
            if (it == uses.end()) {
                uses.emplace(std::make_pair(a, b),
                             std::make_pair(order.size(), 1));
                order.emplace_back(a, b);
            } else {
                ++it->second.second;
            }
        }
    }
    for (const auto &edge : order) {
        if (uses[edge].second != 1) {
            continue;
        }
        out.push_back(GfVec3f(_WorldPoint(mesh, edge.first)));
        out.push_back(GfVec3f(_WorldPoint(mesh, edge.second)));
    }
    return out;
}

} // namespace ovrig
