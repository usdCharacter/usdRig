// Reads the renderable content of a USD stage into the Metal backend's CPU
// scene store (sceneData.h). Meshes and the implicit gprims as triangles
// grouped by material, BasisCurves as tubes, Points as spheres, a
// PointInstancer's prototypes at its instances, UsdPreviewSurface materials
// and their textures, UsdLux lights and every prim's local transform, so that
// a pose written to any prim moves what is under it.
#include "sceneData.h"

#include <opensubdiv/far/primvarRefiner.h>
#include <opensubdiv/far/topologyDescriptor.h>
#include <opensubdiv/far/topologyRefinerFactory.h>
#include <pxr/base/gf/matrix4d.h>
#include <pxr/imaging/geomUtil/capsuleMeshGenerator.h>
#include <pxr/imaging/geomUtil/coneMeshGenerator.h>
#include <pxr/imaging/geomUtil/cuboidMeshGenerator.h>
#include <pxr/imaging/geomUtil/cylinderMeshGenerator.h>
#include <pxr/imaging/geomUtil/planeMeshGenerator.h>
#include <pxr/imaging/geomUtil/sphereMeshGenerator.h>
#include <pxr/imaging/geomUtil/tokens.h>
#include <pxr/imaging/pxOsd/meshTopology.h>
#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>
#include <pxr/usd/sdf/assetPath.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/primRange.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/basisCurves.h>
#include <pxr/usd/usdGeom/boundable.h>
#include <pxr/usd/usdGeom/capsule.h>
#include <pxr/usd/usdGeom/cone.h>
#include <pxr/usd/usdGeom/cube.h>
#include <pxr/usd/usdGeom/cylinder.h>
#include <pxr/usd/usdGeom/gprim.h>
#include <pxr/usd/usdGeom/imageable.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/metrics.h>
#include <pxr/usd/usdGeom/plane.h>
#include <pxr/usd/usdGeom/primvarsAPI.h>
#include <pxr/usd/usdGeom/sphere.h>
#include <pxr/usd/usdGeom/subset.h>
#include <pxr/usd/usdGeom/tokens.h>
#include <pxr/usd/usdGeom/xformable.h>
#include <pxr/usd/usdLux/cylinderLight.h>
#include <pxr/usd/usdLux/diskLight.h>
#include <pxr/usd/usdLux/distantLight.h>
#include <pxr/usd/usdLux/domeLight.h>
#include <pxr/usd/usdLux/lightAPI.h>
#include <pxr/usd/usdLux/rectLight.h>
#include <pxr/usd/usdLux/sphereLight.h>
#include <pxr/usd/usdShade/material.h>
#include <pxr/usd/usdShade/materialBindingAPI.h>
#include <pxr/usd/usdShade/shader.h>
#include <pxr/usd/usdShade/tokens.h>
#include <pxr/usd/usdShade/utils.h>
#include <pxr/usd/usdLux/blackbody.h>
#include <pxr/usd/usdLux/meshLightAPI.h>
#include <pxr/usd/usdGeom/pointInstancer.h>
#include <pxr/usd/usdGeom/points.h>
#include <pxr/usd/usdLux/shapingAPI.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig::render::metal {
namespace {

constexpr double kPi = 3.14159265358979323846;

UsdStageRefPtr
StageOf(const SceneData &scene)
{
    return scene.stage ? *static_cast<UsdStageRefPtr *>(scene.stage.get())
                       : UsdStageRefPtr();
}

void
Hold(UsdStageRefPtr stage, SceneData *scene)
{
    scene->stage = std::shared_ptr<void>(
        new UsdStageRefPtr(std::move(stage)),
        [](void *p) { delete static_cast<UsdStageRefPtr *>(p); });
}

// The name a stage path has here: `root` in place of `sourceRoot`.
std::string
Rename(const SceneData &scene, const SdfPath &path)
{
    const std::string text = path.GetString();
    if (scene.sourceRoot == scene.root) {
        return text;
    }
    if (text == scene.sourceRoot) {
        return scene.root;
    }
    if (text.compare(0, scene.sourceRoot.size(), scene.sourceRoot) != 0 ||
        text.size() <= scene.sourceRoot.size() ||
        text[scene.sourceRoot.size()] != '/') {
        return std::string(); // outside what is read: the root's parent
    }
    return scene.root + text.substr(scene.sourceRoot.size());
}

// The stage path of a name here.
SdfPath
Unname(const SceneData &scene, const std::string &name)
{
    if (scene.sourceRoot == scene.root) {
        return SdfPath(name);
    }
    if (name.compare(0, scene.root.size(), scene.root) != 0) {
        return SdfPath();
    }
    return SdfPath(scene.sourceRoot + name.substr(scene.root.size()));
}

Interp
ToInterp(const TfToken &token)
{
    if (token == UsdGeomTokens->constant) {
        return Interp::Constant;
    }
    if (token == UsdGeomTokens->uniform) {
        return Interp::Uniform;
    }
    if (token == UsdGeomTokens->faceVarying) {
        return Interp::FaceVarying;
    }
    return Interp::Vertex; // vertex and varying
}

template <typename Value, uint32_t N>
bool
ReadPrimvar(const UsdGeomPrimvar &primvar, UsdTimeCode time, Primvar *out)
{
    VtArray<Value> values;
    if (!primvar || !primvar.HasValue() || !primvar.Get(&values, time) ||
        values.empty()) {
        return false;
    }
    out->interp = ToInterp(primvar.GetInterpolation());
    out->components = N;
    out->values.resize(values.size() * N);
    const float *data = reinterpret_cast<const float *>(values.cdata());
    std::copy(data, data + values.size() * N, out->values.begin());
    VtIntArray indices;
    out->indices.clear();
    if (primvar.GetIndices(&indices, time)) {
        out->indices.assign(indices.begin(), indices.end());
    }
    return true;
}

bool
ReadFloatPrimvar(const UsdGeomPrimvar &primvar, UsdTimeCode time, Primvar *out)
{
    VtFloatArray values;
    if (!primvar || !primvar.HasValue() || !primvar.Get(&values, time) ||
        values.empty()) {
        return false;
    }
    out->interp = ToInterp(primvar.GetInterpolation());
    out->components = 1;
    out->values.assign(values.begin(), values.end());
    VtIntArray indices;
    out->indices.clear();
    if (primvar.GetIndices(&indices, time)) {
        out->indices.assign(indices.begin(), indices.end());
    }
    return true;
}

void
ComputeBounds(Geom *geom)
{
    float lo[3] = {1e30f, 1e30f, 1e30f};
    float hi[3] = {-1e30f, -1e30f, -1e30f};
    for (size_t i = 0; i + 2 < geom->points.size(); i += 3) {
        for (int c = 0; c < 3; ++c) {
            lo[c] = std::min(lo[c], geom->points[i + c]);
            hi[c] = std::max(hi[c], geom->points[i + c]);
        }
    }
    if (geom->points.empty()) {
        std::fill(lo, lo + 3, 0.0f);
        std::fill(hi, hi + 3, 0.0f);
    }
    std::copy(lo, lo + 3, geom->bounds);
    std::copy(hi, hi + 3, geom->bounds + 3);
}

// Fans each polygon into triangles, grouped by `faceGroup` (a value a face,
// in order of first appearance), and records which face and face-vertex each
// triangle corner came from.
void
TriangulateGrouped(const std::vector<int32_t> &counts,
                   const std::vector<int32_t> &indices,
                   const std::vector<int32_t> &faceGroup,
                   const std::vector<int32_t> &groupMaterial, Geom *geom)
{
    geom->triPoints.clear();
    geom->triFace.clear();
    geom->triFaceVertex.clear();
    geom->parts.clear();
    geom->faceCount = uint32_t(counts.size());
    const uint32_t pointCount = uint32_t(geom->points.size() / 3);
    std::vector<uint32_t> faceStart(counts.size() + 1, 0);
    for (size_t f = 0; f < counts.size(); ++f) {
        faceStart[f + 1] = faceStart[f] + uint32_t(std::max(counts[f], 0));
    }
    const size_t groups = std::max<size_t>(groupMaterial.size(), 1);
    for (size_t g = 0; g < groups; ++g) {
        Part part;
        part.firstTriangle = uint32_t(geom->triFace.size());
        part.material = g < groupMaterial.size() ? groupMaterial[g] : -1;
        for (size_t f = 0; f < counts.size(); ++f) {
            const int32_t group = faceGroup.empty() ? 0 : faceGroup[f];
            if (size_t(group) != g) {
                continue;
            }
            const uint32_t start = faceStart[f];
            const int32_t n = counts[f];
            if (n < 3 || faceStart[f + 1] > indices.size()) {
                continue;
            }
            for (int32_t k = 1; k + 1 < n; ++k) {
                const uint32_t corners[3] = {start, start + uint32_t(k),
                                             start + uint32_t(k + 1)};
                bool valid = true;
                for (uint32_t c : corners) {
                    valid = valid && indices[c] >= 0 &&
                            uint32_t(indices[c]) < pointCount;
                }
                if (!valid) {
                    continue;
                }
                for (uint32_t c : corners) {
                    geom->triPoints.push_back(uint32_t(indices[c]));
                    geom->triFaceVertex.push_back(c);
                }
                geom->triFace.push_back(uint32_t(f));
            }
        }
        part.triangleCount =
            uint32_t(geom->triFace.size()) - part.firstTriangle;
        if (part.triangleCount > 0) {
            geom->parts.push_back(part);
        }
    }
}

// ---- Implicit gprims --------------------------------------------------------

struct Builder {
    std::vector<float> points;
    std::vector<int32_t> counts;
    std::vector<int32_t> indices;

    int32_t Point(double x, double y, double z)
    {
        points.push_back(float(x));
        points.push_back(float(y));
        points.push_back(float(z));
        return int32_t(points.size() / 3 - 1);
    }
    void Quad(int32_t a, int32_t b, int32_t c, int32_t d)
    {
        counts.push_back(4);
        indices.insert(indices.end(), {a, b, c, d});
    }
    void Tri(int32_t a, int32_t b, int32_t c)
    {
        counts.push_back(3);
        indices.insert(indices.end(), {a, b, c});
    }
};

// The implicit gprims as Hydra tessellates them (UsdImaging's adapters:
// ten segments around, ten along a sphere, four along a capsule's caps),
// with the generators' own normals.
constexpr size_t kNumRadial = 10;
constexpr size_t kNumAxial = 10;
constexpr size_t kNumCapAxial = 4;

// The frame that stands a generator's Z axis on `axis`.
GfMatrix4d
AxisFrame(const TfToken &axis)
{
    GfMatrix4d m(1.0);
    if (axis == UsdGeomTokens->x) {
        m.SetRow(0, GfVec4d(0, 1, 0, 0));
        m.SetRow(1, GfVec4d(0, 0, 1, 0));
        m.SetRow(2, GfVec4d(1, 0, 0, 0));
    } else if (axis == UsdGeomTokens->y) {
        m.SetRow(0, GfVec4d(0, 0, 1, 0));
        m.SetRow(1, GfVec4d(1, 0, 0, 0));
        m.SetRow(2, GfVec4d(0, 1, 0, 0));
    }
    return m;
}

struct Generated {
    std::vector<float> points;
    std::vector<int32_t> counts;
    std::vector<int32_t> indices;
    Primvar normals;
    bool leftHanded = false;
};

void
TakeTopology(const PxOsdMeshTopology &topology, Generated *out)
{
    const VtIntArray &c = topology.GetFaceVertexCounts();
    const VtIntArray &i = topology.GetFaceVertexIndices();
    out->counts.assign(c.begin(), c.end());
    out->indices.assign(i.begin(), i.end());
    out->leftHanded =
        topology.GetOrientation() == PxOsdOpenSubdivTokens->leftHanded;
}

void
TakeVectors(const std::vector<GfVec3f> &v, std::vector<float> *out)
{
    out->resize(v.size() * 3);
    for (size_t k = 0; k < v.size(); ++k) {
        (*out)[k * 3] = v[k][0];
        (*out)[k * 3 + 1] = v[k][1];
        (*out)[k * 3 + 2] = v[k][2];
    }
}

void
TakeNormals(const std::vector<GfVec3f> &n, const TfToken &interp,
            Generated *out)
{
    out->normals.interp =
        interp == GeomUtilInterpolationTokens->constant  ? Interp::Constant
        : interp == GeomUtilInterpolationTokens->uniform ? Interp::Uniform
                                                         : Interp::Vertex;
    out->normals.components = 3;
    TakeVectors(n, &out->normals.values);
}

bool
BuildImplicit(const UsdPrim &prim, UsdTimeCode time, Generated *g)
{
    std::vector<GfVec3f> points, normals;
    if (const UsdGeomCube cube{prim}) {
        double size = 2.0;
        cube.GetSizeAttr().Get(&size, time);
        points.resize(GeomUtilCuboidMeshGenerator::ComputeNumPoints());
        GeomUtilCuboidMeshGenerator::GeneratePoints(points.begin(), float(size),
                                                    float(size), float(size));
        normals.resize(GeomUtilCuboidMeshGenerator::ComputeNumNormals());
        GeomUtilCuboidMeshGenerator::GenerateNormals(normals.begin());
        TakeTopology(GeomUtilCuboidMeshGenerator::GenerateTopology(), g);
        TakeNormals(normals,
                    GeomUtilCuboidMeshGenerator::GetNormalsInterpolation(), g);
    } else if (const UsdGeomSphere sphere{prim}) {
        double radius = 1.0;
        sphere.GetRadiusAttr().Get(&radius, time);
        using G = GeomUtilSphereMeshGenerator;
        points.resize(G::ComputeNumPoints(kNumRadial, kNumAxial));
        G::GeneratePoints(points.begin(), kNumRadial, kNumAxial, float(radius));
        normals.resize(G::ComputeNumNormals(kNumRadial, kNumAxial));
        G::GenerateNormals(normals.begin(), kNumRadial, kNumAxial);
        TakeTopology(G::GenerateTopology(kNumRadial, kNumAxial), g);
        TakeNormals(normals, G::GetNormalsInterpolation(), g);
    } else if (const UsdGeomCylinder cylinder{prim}) {
        double radius = 1.0, height = 2.0;
        TfToken axis = UsdGeomTokens->z;
        cylinder.GetRadiusAttr().Get(&radius, time);
        cylinder.GetHeightAttr().Get(&height, time);
        cylinder.GetAxisAttr().Get(&axis, time);
        const GfMatrix4d frame = AxisFrame(axis);
        using G = GeomUtilCylinderMeshGenerator;
        points.resize(G::ComputeNumPoints(kNumRadial));
        G::GeneratePoints(points.begin(), kNumRadial, float(radius),
                          float(height), &frame);
        normals.resize(G::ComputeNumNormals(kNumRadial));
        G::GenerateNormals(normals.begin(), kNumRadial, float(radius),
                           float(height), &frame);
        TakeTopology(G::GenerateTopology(kNumRadial), g);
        TakeNormals(normals, G::GetNormalsInterpolation(), g);
    } else if (const UsdGeomCone cone{prim}) {
        double radius = 1.0, height = 2.0;
        TfToken axis = UsdGeomTokens->z;
        cone.GetRadiusAttr().Get(&radius, time);
        cone.GetHeightAttr().Get(&height, time);
        cone.GetAxisAttr().Get(&axis, time);
        const GfMatrix4d frame = AxisFrame(axis);
        using G = GeomUtilConeMeshGenerator;
        points.resize(G::ComputeNumPoints(kNumRadial));
        G::GeneratePoints(points.begin(), kNumRadial, float(radius),
                          float(height), &frame);
        normals.resize(G::ComputeNumNormals(kNumRadial));
        G::GenerateNormals(normals.begin(), kNumRadial, float(radius),
                           float(height), &frame);
        TakeTopology(G::GenerateTopology(kNumRadial), g);
        TakeNormals(normals, G::GetNormalsInterpolation(), g);
    } else if (const UsdGeomCapsule capsule{prim}) {
        double radius = 0.5, height = 1.0;
        TfToken axis = UsdGeomTokens->z;
        capsule.GetRadiusAttr().Get(&radius, time);
        capsule.GetHeightAttr().Get(&height, time);
        capsule.GetAxisAttr().Get(&axis, time);
        const GfMatrix4d frame = AxisFrame(axis);
        using G = GeomUtilCapsuleMeshGenerator;
        points.resize(G::ComputeNumPoints(kNumRadial, kNumCapAxial));
        G::GeneratePoints(points.begin(), kNumRadial, kNumCapAxial,
                          float(radius), float(height), &frame);
        normals.resize(G::ComputeNumNormals(kNumRadial, kNumCapAxial));
        G::GenerateNormals(normals.begin(), kNumRadial, kNumCapAxial,
                           float(radius), float(height), &frame);
        TakeTopology(G::GenerateTopology(kNumRadial, kNumCapAxial), g);
        TakeNormals(normals, G::GetNormalsInterpolation(), g);
    } else if (const UsdGeomPlane plane{prim}) {
        double width = 2.0, length = 2.0;
        TfToken axis = UsdGeomTokens->z;
        plane.GetWidthAttr().Get(&width, time);
        plane.GetLengthAttr().Get(&length, time);
        plane.GetAxisAttr().Get(&axis, time);
        const GfMatrix4d frame = AxisFrame(axis);
        using G = GeomUtilPlaneMeshGenerator;
        points.resize(G::ComputeNumPoints());
        G::GeneratePoints(points.begin(), float(width), float(length), &frame);
        normals.resize(G::ComputeNumNormals());
        G::GenerateNormals(normals.begin(), &frame);
        TakeTopology(G::GenerateTopology(), g);
        TakeNormals(normals, G::GetNormalsInterpolation(), g);
    } else {
        return false;
    }
    TakeVectors(points, &g->points);
    return true;
}

// ---- Subdivision ------------------------------------------------------------

namespace osd = OpenSubdiv::OPENSUBDIV_VERSION;

// A subdivision mesh draws as its cage with smooth normals, unrefined by
// default, so a Catmull-Clark cube keeps the cube's silhouette.
// OVRIG_METAL_SUBDIV_LEVEL refines uniformly to the level given, for a
// closer look.
int
RefineLevel()
{
    static const int level = [] {
        const char *text = std::getenv("OVRIG_METAL_SUBDIV_LEVEL");
        return text ? std::clamp(std::atoi(text), 0, 4) : 0;
    }();
    return level;
}

struct Refinement {
    std::unique_ptr<osd::Far::TopologyRefiner> refiner;
    int level = 0;
    size_t coarsePoints = 0;
    std::vector<int32_t> counts; // the finest faces
    std::vector<int32_t> indices;
    std::vector<int32_t> faceParent; // a finest face's cage face
};

template <int N> struct Value {
    float v[N];
    void Clear(void * = nullptr)
    {
        std::fill(v, v + N, 0.0f);
    }
    void AddWithWeight(const Value &s, float w)
    {
        for (int k = 0; k < N; ++k) {
            v[k] += s.v[k] * w;
        }
    }
};

template <int N>
std::vector<float>
RefineVertex(const Refinement &r, const std::vector<float> &coarse)
{
    std::vector<Value<N>> src(coarse.size() / N);
    std::memcpy(src.data(), coarse.data(), src.size() * sizeof(Value<N>));
    osd::Far::PrimvarRefiner refine(*r.refiner);
    for (int level = 1; level <= r.level; ++level) {
        std::vector<Value<N>> dst(
            size_t(r.refiner->GetLevel(level).GetNumVertices()));
        Value<N> *from = src.data();
        Value<N> *to = dst.data();
        refine.Interpolate(level, from, to);
        src.swap(dst);
    }
    std::vector<float> out(src.size() * N);
    std::memcpy(out.data(), src.data(), out.size() * sizeof(float));
    return out;
}

template <int N>
std::vector<float>
RefineFaceVarying(const Refinement &r, const std::vector<float> &coarse,
                  int channel)
{
    std::vector<Value<N>> src(coarse.size() / N);
    std::memcpy(src.data(), coarse.data(), src.size() * sizeof(Value<N>));
    osd::Far::PrimvarRefiner refine(*r.refiner);
    for (int level = 1; level <= r.level; ++level) {
        std::vector<Value<N>> dst(
            size_t(r.refiner->GetLevel(level).GetNumFVarValues(channel)));
        Value<N> *from = src.data();
        Value<N> *to = dst.data();
        refine.InterpolateFaceVarying(level, from, to, channel);
        src.swap(dst);
    }
    std::vector<float> out(src.size() * N);
    std::memcpy(out.data(), src.data(), out.size() * sizeof(float));
    return out;
}

std::vector<float>
RefineAny(const Refinement &r, const std::vector<float> &coarse,
          uint32_t components, int channel)
{
    switch (components) {
    case 1:
        return channel < 0 ? RefineVertex<1>(r, coarse)
                           : RefineFaceVarying<1>(r, coarse, channel);
    case 2:
        return channel < 0 ? RefineVertex<2>(r, coarse)
                           : RefineFaceVarying<2>(r, coarse, channel);
    default:
        return channel < 0 ? RefineVertex<3>(r, coarse)
                           : RefineFaceVarying<3>(r, coarse, channel);
    }
}

// A face-varying primvar's values in face-vertex order, flat.
std::vector<int32_t>
FaceVaryingIndices(const Primvar &pv, size_t faceVertices)
{
    std::vector<int32_t> out(faceVertices);
    for (size_t k = 0; k < faceVertices; ++k) {
        out[k] = pv.indices.empty() ? int32_t(k) : pv.indices[k];
    }
    return out;
}

// Refines a catmullClark or loop mesh's cage: its topology (creases,
// corners and holes included), its face-varying primvars through channels
// of their own, and a face's cage face.
std::shared_ptr<Refinement>
Refine(const UsdGeomMesh &mesh, UsdTimeCode time, const TfToken &scheme,
       const std::vector<int32_t> &counts, const std::vector<int32_t> &indices,
       size_t pointCount, bool leftHanded, std::vector<Primvar *> faceVarying)
{
    using namespace osd;
    Sdc::Options options;
    TfToken boundary = UsdGeomTokens->edgeAndCorner;
    mesh.GetInterpolateBoundaryAttr().Get(&boundary, time);
    options.SetVtxBoundaryInterpolation(
        boundary == UsdGeomTokens->none ? Sdc::Options::VTX_BOUNDARY_NONE
        : boundary == UsdGeomTokens->edgeOnly
            ? Sdc::Options::VTX_BOUNDARY_EDGE_ONLY
            : Sdc::Options::VTX_BOUNDARY_EDGE_AND_CORNER);
    TfToken fvar = UsdGeomTokens->cornersPlus1;
    mesh.GetFaceVaryingLinearInterpolationAttr().Get(&fvar, time);
    options.SetFVarLinearInterpolation(
        fvar == UsdGeomTokens->none ? Sdc::Options::FVAR_LINEAR_NONE
        : fvar == UsdGeomTokens->cornersOnly
            ? Sdc::Options::FVAR_LINEAR_CORNERS_ONLY
        : fvar == UsdGeomTokens->cornersPlus2
            ? Sdc::Options::FVAR_LINEAR_CORNERS_PLUS2
        : fvar == UsdGeomTokens->boundaries
            ? Sdc::Options::FVAR_LINEAR_BOUNDARIES
        : fvar == UsdGeomTokens->all ? Sdc::Options::FVAR_LINEAR_ALL
                                     : Sdc::Options::FVAR_LINEAR_CORNERS_PLUS1);
    TfToken triangles = UsdGeomTokens->catmullClark;
    mesh.GetTriangleSubdivisionRuleAttr().Get(&triangles, time);
    if (triangles == UsdGeomTokens->smooth) {
        options.SetTriangleSubdivision(Sdc::Options::TRI_SUB_SMOOTH);
    }

    VtIntArray creaseIndices, creaseLengths, cornerIndices, holes;
    VtFloatArray creaseSharpness, cornerSharpness;
    mesh.GetCreaseIndicesAttr().Get(&creaseIndices, time);
    mesh.GetCreaseLengthsAttr().Get(&creaseLengths, time);
    mesh.GetCreaseSharpnessesAttr().Get(&creaseSharpness, time);
    mesh.GetCornerIndicesAttr().Get(&cornerIndices, time);
    mesh.GetCornerSharpnessesAttr().Get(&cornerSharpness, time);
    mesh.GetHoleIndicesAttr().Get(&holes, time);
    std::vector<int> creasePairs;
    std::vector<float> creaseWeights;
    size_t edges = 0;
    for (int length : creaseLengths) {
        edges += size_t(std::max(length - 1, 0));
    }
    const bool perEdge =
        creaseSharpness.size() == edges && edges != creaseLengths.size();
    size_t at = 0, edge = 0;
    for (size_t c = 0; c < creaseLengths.size(); ++c) {
        const int length = creaseLengths[c];
        for (int k = 0;
             k + 1 < length && at + size_t(k) + 1 < creaseIndices.size(); ++k) {
            creasePairs.push_back(creaseIndices[at + size_t(k)]);
            creasePairs.push_back(creaseIndices[at + size_t(k) + 1]);
            const size_t w = perEdge ? edge : c;
            creaseWeights.push_back(
                w < creaseSharpness.size() ? creaseSharpness[w] : 0.0f);
            ++edge;
        }
        at += size_t(std::max(length, 0));
    }
    std::vector<float> cornerWeights(cornerIndices.size());
    for (size_t k = 0; k < cornerIndices.size(); ++k) {
        cornerWeights[k] = cornerSharpness.size() == cornerIndices.size()
                               ? cornerSharpness[k]
                           : cornerSharpness.empty() ? 0.0f
                                                     : cornerSharpness[0];
    }

    std::vector<std::vector<int32_t>> channelIndices;
    std::vector<Far::TopologyDescriptor::FVarChannel> channels;
    for (Primvar *pv : faceVarying) {
        channelIndices.push_back(FaceVaryingIndices(*pv, indices.size()));
    }
    for (size_t c = 0; c < faceVarying.size(); ++c) {
        Far::TopologyDescriptor::FVarChannel channel;
        channel.numValues =
            int(faceVarying[c]->values.size() / faceVarying[c]->components);
        channel.valueIndices = channelIndices[c].data();
        channels.push_back(channel);
    }

    Far::TopologyDescriptor desc;
    desc.numVertices = int(pointCount);
    desc.numFaces = int(counts.size());
    desc.numVertsPerFace = counts.data();
    desc.vertIndicesPerFace = indices.data();
    desc.numCreases = int(creaseWeights.size());
    desc.creaseVertexIndexPairs = creasePairs.data();
    desc.creaseWeights = creaseWeights.data();
    desc.numCorners = int(cornerIndices.size());
    desc.cornerVertexIndices = cornerIndices.cdata();
    desc.cornerWeights = cornerWeights.data();
    desc.numHoles = int(holes.size());
    desc.holeIndices = holes.cdata();
    desc.isLeftHanded = leftHanded;
    desc.numFVarChannels = int(channels.size());
    desc.fvarChannels = channels.data();

    auto r = std::make_shared<Refinement>();
    const Sdc::SchemeType type =
        scheme == UsdGeomTokens->loop ? Sdc::SCHEME_LOOP : Sdc::SCHEME_CATMARK;
    r->refiner.reset(
        Far::TopologyRefinerFactory<Far::TopologyDescriptor>::Create(
            desc, Far::TopologyRefinerFactory<Far::TopologyDescriptor>::Options(
                      type, options)));
    if (!r->refiner) {
        return nullptr;
    }
    r->level = RefineLevel();
    r->coarsePoints = pointCount;
    Far::TopologyRefiner::UniformOptions uniform(r->level);
    uniform.fullTopologyInLastLevel = true;
    r->refiner->RefineUniform(uniform);
    // A finest face's cage face, level by level.
    std::vector<int32_t> parent(counts.size());
    for (size_t f = 0; f < parent.size(); ++f) {
        parent[f] = int32_t(f);
    }
    Far::PrimvarRefiner refine(*r->refiner);
    for (int level = 1; level <= r->level; ++level) {
        std::vector<int32_t> child(
            size_t(r->refiner->GetLevel(level).GetNumFaces()));
        int32_t *from = parent.data();
        int32_t *to = child.data();
        refine.InterpolateFaceUniform(level, from, to);
        parent.swap(child);
    }
    const Far::TopologyLevel &finest = r->refiner->GetLevel(r->level);
    for (int f = 0; f < finest.GetNumFaces(); ++f) {
        if (finest.IsFaceHole(f)) {
            continue;
        }
        const Far::ConstIndexArray v = finest.GetFaceVertices(f);
        r->counts.push_back(v.size());
        for (int k = 0; k < v.size(); ++k) {
            r->indices.push_back(v[k]);
        }
        r->faceParent.push_back(parent[size_t(f)]);
    }
    // The face-varying primvars, refined, indexed by the finest face-vertices.
    for (size_t c = 0; c < faceVarying.size(); ++c) {
        Primvar *pv = faceVarying[c];
        std::vector<float> flat;
        if (pv->indices.empty()) {
            flat = pv->values;
        } else {
            flat = pv->values; // the channel's values are the primvar's own
        }
        pv->values = RefineAny(*r, flat, pv->components, int(c));
        pv->indices.clear();
        for (int f = 0; f < finest.GetNumFaces(); ++f) {
            if (finest.IsFaceHole(f)) {
                continue;
            }
            const Far::ConstIndexArray fv = finest.GetFaceFVarValues(f, int(c));
            for (int k = 0; k < fv.size(); ++k) {
                pv->indices.push_back(fv[k]);
            }
        }
    }
    return r;
}

// ---- Curves -------------------------------------------------------------

// A point on a cubic span with the basis' matrix, at t in [0, 1].
void
CubicPoint(const std::string &basis, const float *p0, const float *p1,
           const float *p2, const float *p3, float t, float *out)
{
    float w[4];
    const float t2 = t * t, t3 = t2 * t, s = 1.0f - t;
    if (basis == "bspline") {
        w[0] = s * s * s / 6.0f;
        w[1] = (3 * t3 - 6 * t2 + 4) / 6.0f;
        w[2] = (-3 * t3 + 3 * t2 + 3 * t + 1) / 6.0f;
        w[3] = t3 / 6.0f;
    } else if (basis == "catmullRom") {
        w[0] = 0.5f * (-t3 + 2 * t2 - t);
        w[1] = 0.5f * (3 * t3 - 5 * t2 + 2);
        w[2] = 0.5f * (-3 * t3 + 4 * t2 + t);
        w[3] = 0.5f * (t3 - t2);
    } else { // bezier
        w[0] = s * s * s;
        w[1] = 3 * s * s * t;
        w[2] = 3 * s * t * t;
        w[3] = t3;
    }
    for (int c = 0; c < 3; ++c) {
        out[c] = w[0] * p0[c] + w[1] * p1[c] + w[2] * p2[c] + w[3] * p3[c];
    }
}

void
BuildTubes(Geom *geom)
{
    constexpr int kSides = 6;
    constexpr int kSteps = 8;
    Builder b;
    const std::vector<float> &cp = geom->sourcePoints;
    const size_t pointCount = cp.size() / 3;
    size_t offset = 0;
    size_t widthAt = 0;
    for (int32_t n : geom->curveCounts) {
        if (n <= 0 || offset + size_t(n) > pointCount) {
            break;
        }
        std::vector<float> line; // sampled xyz
        std::vector<float> radii;
        auto widthOf = [&](size_t i) {
            if (geom->curveWidths.empty()) {
                return 0.01f;
            }
            if (geom->curveWidths.size() == 1) {
                return geom->curveWidths[0];
            }
            return geom->curveWidths[std::min(i, geom->curveWidths.size() - 1)];
        };
        const float *base = cp.data() + offset * 3;
        if (geom->curveCubic && n >= 4) {
            const bool bezier = geom->curveBasis == "bezier";
            const int stride = bezier ? 3 : 1;
            const int spans = geom->curvePeriodic
                                  ? (bezier ? n / 3 : n)
                                  : (bezier ? (n - 4) / 3 + 1 : n - 3);
            for (int s = 0; s < spans; ++s) {
                const int i0 = s * stride;
                const float *q[4];
                for (int k = 0; k < 4; ++k) {
                    q[k] = base + 3 * ((i0 + k) % n);
                }
                for (int step = (s == 0 ? 0 : 1); step <= kSteps; ++step) {
                    float p[3];
                    CubicPoint(geom->curveBasis, q[0], q[1], q[2], q[3],
                               float(step) / kSteps, p);
                    line.insert(line.end(), p, p + 3);
                    const float u = float(s) + float(step) / kSteps;
                    radii.push_back(
                        0.5f * widthOf(widthAt + size_t(u * (n - 1) /
                                                        std::max(spans, 1))));
                }
            }
        } else {
            for (int i = 0; i < n; ++i) {
                line.insert(line.end(), base + 3 * i, base + 3 * i + 3);
                radii.push_back(0.5f * widthOf(widthAt + size_t(i)));
            }
        }
        offset += size_t(n);
        widthAt += size_t(n);
        const size_t samples = line.size() / 3;
        if (samples < 2) {
            continue;
        }
        // Rings around the line, carried along with a reference vector so
        // the tube does not twist.
        float ref[3] = {0, 1, 0};
        int32_t firstRing = int32_t(b.points.size() / 3);
        for (size_t i = 0; i < samples; ++i) {
            const size_t a = i == 0 ? 0 : i - 1;
            const size_t c = i + 1 < samples ? i + 1 : i;
            float t[3] = {line[c * 3] - line[a * 3],
                          line[c * 3 + 1] - line[a * 3 + 1],
                          line[c * 3 + 2] - line[a * 3 + 2]};
            float len = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
            if (len < 1e-12f) {
                t[0] = 0;
                t[1] = 0;
                t[2] = 1;
                len = 1;
            }
            for (float &v : t) {
                v /= len;
            }
            if (std::fabs(t[0] * ref[0] + t[1] * ref[1] + t[2] * ref[2]) >
                0.99f) {
                ref[0] = 1;
                ref[1] = 0;
                ref[2] = 0;
            }
            float u[3] = {t[1] * ref[2] - t[2] * ref[1],
                          t[2] * ref[0] - t[0] * ref[2],
                          t[0] * ref[1] - t[1] * ref[0]};
            float ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
            for (float &v : u) {
                v /= std::max(ul, 1e-12f);
            }
            const float v[3] = {t[1] * u[2] - t[2] * u[1],
                                t[2] * u[0] - t[0] * u[2],
                                t[0] * u[1] - t[1] * u[0]};
            std::copy(v, v + 3, ref);
            for (int k = 0; k < kSides; ++k) {
                const float ang = float(2.0 * kPi * k / kSides);
                const float cs = std::cos(ang) * radii[i];
                const float sn = std::sin(ang) * radii[i];
                b.Point(line[i * 3] + u[0] * cs + v[0] * sn,
                        line[i * 3 + 1] + u[1] * cs + v[1] * sn,
                        line[i * 3 + 2] + u[2] * cs + v[2] * sn);
            }
        }
        for (size_t i = 0; i + 1 < samples; ++i) {
            for (int k = 0; k < kSides; ++k) {
                const int32_t a = firstRing + int32_t(i * kSides + k);
                const int32_t c =
                    firstRing + int32_t(i * kSides + (k + 1) % kSides);
                b.Quad(a, c, c + kSides, a + kSides);
            }
        }
    }
    geom->points = std::move(b.points);
    std::vector<int32_t> groups;
    std::vector<int32_t> materials;
    const int32_t material =
        geom->parts.empty() ? -1 : geom->parts.front().material;
    materials.push_back(material);
    TriangulateGrouped(b.counts, b.indices, groups, materials, geom);
}

// ---- Points ---------------------------------------------------------------

// A sphere a point: its diameter the point's
// width (1 where none is authored). Every sphere is one face of the drawn
// surface, so a primvar a point reads as one a face.
void
BuildSpheres(Geom *geom)
{
    constexpr int kAround = 12;
    constexpr int kBands = 8;
    Builder b;
    const std::vector<float> &cp = geom->sourcePoints;
    const size_t count = cp.size() / 3;
    for (size_t i = 0; i < count; ++i) {
        float width = 1.0f;
        if (geom->curveWidths.size() == 1) {
            width = geom->curveWidths[0];
        } else if (i < geom->curveWidths.size()) {
            width = geom->curveWidths[i];
        }
        const float r = 0.5f * width;
        const float *c = &cp[i * 3];
        const int32_t top = b.Point(c[0], c[1] + r, c[2]);
        int32_t first = 0;
        for (int band = 1; band < kBands; ++band) {
            const double theta = kPi * band / kBands;
            for (int k = 0; k < kAround; ++k) {
                const double phi = 2.0 * kPi * k / kAround;
                const int32_t at =
                    b.Point(c[0] + r * std::sin(theta) * std::cos(phi),
                            c[1] + r * std::cos(theta),
                            c[2] + r * std::sin(theta) * std::sin(phi));
                if (band == 1 && k == 0) {
                    first = at;
                }
            }
        }
        const int32_t bottom = b.Point(c[0], c[1] - r, c[2]);
        auto ring = [&](int band, int k) {
            return first + int32_t((band - 1) * kAround + (k % kAround));
        };
        // Wound to face out.
        for (int k = 0; k < kAround; ++k) {
            b.Tri(top, ring(1, k + 1), ring(1, k));
        }
        for (int band = 1; band + 1 < kBands; ++band) {
            for (int k = 0; k < kAround; ++k) {
                b.Quad(ring(band, k), ring(band, k + 1), ring(band + 1, k + 1),
                       ring(band + 1, k));
            }
        }
        for (int k = 0; k < kAround; ++k) {
            b.Tri(bottom, ring(kBands - 1, k), ring(kBands - 1, k + 1));
        }
    }
    const int32_t facesPerSphere = kAround * kBands;
    geom->points = std::move(b.points);
    std::vector<int32_t> groups;
    std::vector<int32_t> materials{
        geom->parts.empty() ? -1 : geom->parts.front().material};
    TriangulateGrouped(b.counts, b.indices, groups, materials, geom);
    for (uint32_t &f : geom->triFace) {
        f /= uint32_t(facesPerSphere);
    }
    for (uint32_t &v : geom->triFaceVertex) {
        v = 0; // no face-varying primvars on points
    }
    geom->faceCount = uint32_t(count);
}

// ---- Materials ------------------------------------------------------------

// The attribute that gives an input its value: an authored value, or the
// output of the shader it is connected to.
UsdAttribute
Producer(const UsdShadeInput &input)
{
    if (!input) {
        return UsdAttribute();
    }
    const UsdShadeAttributeVector producers =
        input.GetValueProducingAttributes(/*shaderOutputsOnly=*/false);
    return producers.empty() ? input.GetAttr() : producers.front();
}

bool
IsOutput(const UsdAttribute &attr)
{
    return attr && UsdShadeUtils::GetBaseNameAndType(attr.GetName()).second ==
                       UsdShadeAttributeType::Output;
}

template <typename T>
bool
InputValue(const UsdShadeShader &shader, const char *name, T *value)
{
    const UsdAttribute attr = Producer(shader.GetInput(TfToken(name)));
    return attr && !IsOutput(attr) && attr.Get(value);
}

// The primvar a UsdPrimvarReader_float2 reads.
void
ReadPrimvarReader(const UsdShadeShader &reader, Material *material)
{
    std::string varname;
    TfToken token;
    if (InputValue(reader, "varname", &varname) && !varname.empty()) {
        material->stPrimvar = varname;
    } else if (InputValue(reader, "varname", &token) && !token.IsEmpty()) {
        material->stPrimvar = token.GetString();
    }
}

Wrap
ReadWrap(const UsdShadeShader &texture, const char *name)
{
    TfToken wrap;
    if (!InputValue(texture, name, &wrap)) {
        return Wrap::Repeat; // useMetadata, with no metadata to use
    }
    if (wrap == TfToken("clamp")) {
        return Wrap::Clamp;
    }
    if (wrap == TfToken("mirror")) {
        return Wrap::Mirror;
    }
    if (wrap == TfToken("black")) {
        return Wrap::Black;
    }
    return Wrap::Repeat;
}

// A UsdUVTexture read through `output` into `slot`: its file, colour space,
// wrap modes, scale and bias, the channel the input takes, and the
// UsdTransform2d and primvar behind its st.
void
ReadTexture(const UsdShadeShader &texture, const UsdAttribute &output,
            TexSlot slot, Material *material)
{
    TextureRef &ref = material->textures[slot];
    SdfAssetPath file;
    if (InputValue(texture, "file", &file)) {
        ref.file = file.GetResolvedPath().empty() ? file.GetAssetPath()
                                                  : file.GetResolvedPath();
    }
    // sRGB and raw as authored. auto decodes an 8-bit image as sRGB on
    // every input, data ones too.
    TfToken space;
    ref.srgb = !(InputValue(texture, "sourceColorSpace", &space) &&
                 space == TfToken("raw"));
    const std::string out =
        UsdShadeUtils::GetBaseNameAndType(output.GetName()).first.GetString();
    ref.channel = out == "r"   ? 0
                  : out == "g" ? 1
                  : out == "b" ? 2
                  : out == "a" ? 3
                               : 4;
    ref.wrapS = ReadWrap(texture, "wrapS");
    ref.wrapT = ReadWrap(texture, "wrapT");
    GfVec4f scale(1.0f), bias(0.0f);
    if (InputValue(texture, "scale", &scale)) {
        std::copy(scale.data(), scale.data() + 4, ref.scale);
    }
    if (InputValue(texture, "bias", &bias)) {
        std::copy(bias.data(), bias.data() + 4, ref.bias);
    }
    UsdAttribute st = Producer(texture.GetInput(TfToken("st")));
    if (!IsOutput(st)) {
        return;
    }
    UsdShadeShader reader(st.GetPrim());
    TfToken id;
    reader.GetShaderId(&id);
    if (id == TfToken("UsdTransform2d")) {
        GfVec2f v;
        float rotation = 0.0f;
        if (InputValue(reader, "scale", &v)) {
            ref.stScale[0] = v[0];
            ref.stScale[1] = v[1];
        }
        if (InputValue(reader, "rotation", &rotation)) {
            ref.stRotation = rotation;
        }
        if (InputValue(reader, "translation", &v)) {
            ref.stTranslation[0] = v[0];
            ref.stTranslation[1] = v[1];
        }
        st = Producer(reader.GetInput(TfToken("in")));
        if (!IsOutput(st)) {
            return;
        }
        reader = UsdShadeShader(st.GetPrim());
    }
    ReadPrimvarReader(reader, material);
}

void
ReadSurface(const UsdShadeShader &surface, Material *material)
{
    // An input's value, or the texture behind it. A texture's fallback
    // stands in where its image cannot be read.
    auto input = [&](const char *name, TexSlot slot, float *out, int n) {
        const UsdAttribute attr = Producer(surface.GetInput(TfToken(name)));
        if (!attr) {
            return;
        }
        if (IsOutput(attr)) {
            const UsdShadeShader source(attr.GetPrim());
            TfToken id;
            source.GetShaderId(&id);
            if (id != TfToken("UsdUVTexture") || slot == kTexSlots) {
                return;
            }
            ReadTexture(source, attr, slot, material);
            GfVec4f fallback;
            if (InputValue(source, "fallback", &fallback)) {
                const int channel = material->textures[slot].channel;
                for (int i = 0; i < n; ++i) {
                    out[i] = fallback[channel < 4 ? channel : i];
                }
            } else if (slot == kTexDiffuse) {
                std::fill(out, out + n, 1.0f);
            }
            return;
        }
        if (n == 3) {
            GfVec3f value;
            if (attr.Get(&value)) {
                std::copy(value.data(), value.data() + 3, out);
            }
        } else {
            float value = 0.0f;
            if (attr.Get(&value)) {
                *out = value;
            }
        }
    };
    float unused[3] = {0, 0, 1};
    input("diffuseColor", kTexDiffuse, material->diffuse, 3);
    input("emissiveColor", kTexEmissive, material->emissive, 3);
    input("specularColor", kTexSpecular, material->specular, 3);
    input("opacity", kTexOpacity, &material->opacity, 1);
    input("opacityThreshold", kTexSlots, &material->opacityThreshold, 1);
    input("roughness", kTexRoughness, &material->roughness, 1);
    input("metallic", kTexMetallic, &material->metallic, 1);
    input("ior", kTexSlots, &material->ior, 1);
    input("clearcoat", kTexClearcoat, &material->clearcoat, 1);
    input("clearcoatRoughness", kTexClearcoatRoughness,
          &material->clearcoatRoughness, 1);
    input("occlusion", kTexOcclusion, &material->occlusion, 1);
    input("normal", kTexNormal, unused, 3);
    int workflow = 0;
    if (InputValue(surface, "useSpecularWorkflow", &workflow)) {
        material->specularWorkflow = workflow != 0;
    }
}

int32_t
MaterialIndex(const UsdShadeMaterial &bound, SceneData *scene,
              std::map<std::string, int32_t> *cache)
{
    if (!bound) {
        return -1;
    }
    const std::string path = Rename(*scene, bound.GetPath());
    const auto it = cache->find(path);
    if (it != cache->end()) {
        return it->second;
    }
    Material material;
    material.path = path;
    const UsdShadeShader surface =
        bound.ComputeSurfaceSource({UsdShadeTokens->universalRenderContext});
    TfToken id;
    if (surface && surface.GetShaderId(&id) &&
        id == TfToken("UsdPreviewSurface")) {
        ReadSurface(surface, &material);
    } else if (surface) {
        // Not a preview surface (a glslfx or MDL material): its diffuse
        // colour if it names one, else the default grey.
        GfVec3f diffuse;
        if (InputValue(surface, "diffuseColor", &diffuse)) {
            std::copy(diffuse.data(), diffuse.data() + 3, material.diffuse);
        }
    }
    const int32_t index = int32_t(scene->materials.size());
    scene->materials.push_back(std::move(material));
    (*cache)[path] = index;
    return index;
}

// ---- Prims ----------------------------------------------------------------

bool
Drawn(const UsdGeomImageable &imageable, UsdTimeCode time)
{
    const TfToken purpose = imageable.ComputePurpose();
    if (purpose == UsdGeomTokens->guide || purpose == UsdGeomTokens->proxy) {
        return false;
    }
    return imageable.ComputeVisibility(time) != UsdGeomTokens->invisible;
}

void
ReadNode(const UsdPrim &prim, UsdTimeCode time, Node *node)
{
    const UsdGeomXformable xformable(prim);
    GfMatrix4d local(1.0);
    bool resets = false;
    if (xformable) {
        xformable.GetLocalTransformation(&local, &resets, time);
        node->timeVarying = xformable.TransformMightBeTimeVarying();
    }
    node->resetsXformStack = resets;
    const double *m = local.data();
    std::copy(m, m + 16, node->local);
}

// A gprim with MeshLightAPI emits: a material of its own, its bound one's
// (or its display colour on a grey default) with the light's radiance as
// its emission, intensity * 2^exposure * colour (per unit area when the
// light normalizes: ReadGeom divides once the surface is built). Returns
// `bound` for a gprim that is no light.
int32_t
MeshLightMaterial(const UsdPrim &prim, UsdTimeCode time, int32_t bound,
                  const Geom &geom, SceneData *scene)
{
    if (!prim.HasAPI<UsdLuxMeshLightAPI>()) {
        return bound;
    }
    const UsdLuxLightAPI api(prim);
    float intensity = 1.0f, exposure = 0.0f;
    GfVec3f color(1.0f);
    api.GetIntensityAttr().Get(&intensity, time);
    api.GetExposureAttr().Get(&exposure, time);
    api.GetColorAttr().Get(&color, time);
    bool useTemperature = false;
    float temperature = 6500.0f;
    if (api.GetEnableColorTemperatureAttr().Get(&useTemperature, time) &&
        useTemperature &&
        api.GetColorTemperatureAttr().Get(&temperature, time)) {
        color = GfCompMult(color, UsdLuxBlackbodyTemperatureAsRgb(temperature));
    }
    const float radiance = intensity * std::exp2(exposure);
    Material light;
    if (bound >= 0) {
        light = scene->materials[size_t(bound)];
    } else if (geom.displayColor.values.size() >= 3) {
        std::copy(geom.displayColor.values.begin(),
                  geom.displayColor.values.begin() + 3, light.diffuse);
    }
    light.path = geom.path + ".meshLight";
    for (int c = 0; c < 3; ++c) {
        light.emissive[c] = color[c] * radiance;
    }
    light.textures[kTexEmissive] = TextureRef();
    light.emissiveIsRadiance = true;
    scene->materials.push_back(std::move(light));
    return int32_t(scene->materials.size() - 1);
}

bool
ReadSurfaceGeom(const UsdPrim &prim, UsdTimeCode time, SceneData *scene,
                std::map<std::string, int32_t> *materials, Geom *geom)
{
    const UsdGeomImageable imageable(prim);
    geom->visible = Drawn(imageable, time);
    const UsdGeomGprim gprim(prim);
    bool doubleSided = false;
    gprim.GetDoubleSidedAttr().Get(&doubleSided, time);
    geom->doubleSided = doubleSided;
    TfToken orientation = UsdGeomTokens->rightHanded;
    gprim.GetOrientationAttr().Get(&orientation, time);
    geom->leftHanded = orientation == UsdGeomTokens->leftHanded;

    const UsdGeomPrimvarsAPI primvars(prim);
    geom->displayColor = Primvar();
    geom->displayOpacity = Primvar();
    geom->normals = Primvar();
    geom->st = Primvar();
    ReadPrimvar<GfVec3f, 3>(primvars.GetPrimvar(TfToken("displayColor")), time,
                            &geom->displayColor);
    ReadFloatPrimvar(primvars.GetPrimvar(TfToken("displayOpacity")), time,
                     &geom->displayOpacity);
    bool noShadows = false;
    const UsdGeomPrimvar shadows =
        primvars.GetPrimvar(TfToken("doNotCastShadows"));
    if (shadows && shadows.Get(&noShadows, time)) {
        geom->castsShadow = !noShadows;
    } else {
        geom->castsShadow = true;
    }

    UsdShadeMaterialBindingAPI binding(prim);
    const int32_t bound =
        MaterialIndex(binding.ComputeBoundMaterial(), scene, materials);
    const int32_t own = MeshLightMaterial(prim, time, bound, *geom, scene);

    std::vector<int32_t> counts;
    std::vector<int32_t> indices;
    std::vector<int32_t> faceGroup;
    std::vector<int32_t> groupMaterial{own};
    TfToken scheme = UsdGeomTokens->none;
    geom->flatShaded = false;
    geom->subdivision.reset();

    if (const UsdGeomMesh mesh{prim}) {
        geom->kind = GeomKind::Mesh;
        VtIntArray c, i;
        VtVec3fArray p;
        mesh.GetFaceVertexCountsAttr().Get(&c, time);
        mesh.GetFaceVertexIndicesAttr().Get(&i, time);
        mesh.GetPointsAttr().Get(&p, time);
        counts.assign(c.begin(), c.end());
        indices.assign(i.begin(), i.end());
        geom->sourcePoints.resize(p.size() * 3);
        const float *data = reinterpret_cast<const float *>(p.cdata());
        std::copy(data, data + p.size() * 3, geom->sourcePoints.begin());
        mesh.GetSubdivisionSchemeAttr().Get(&scheme, time);
        // Normals: primvars:normals wins over the attribute.
        const UsdGeomPrimvar normals = primvars.GetPrimvar(TfToken("normals"));
        if (!ReadPrimvar<GfVec3f, 3>(normals, time, &geom->normals)) {
            VtVec3fArray n;
            if (mesh.GetNormalsAttr().Get(&n, time) && !n.empty()) {
                geom->normals.interp = ToInterp(mesh.GetNormalsInterpolation());
                geom->normals.components = 3;
                const float *nd = reinterpret_cast<const float *>(n.cdata());
                geom->normals.values.assign(nd, nd + n.size() * 3);
            }
        }
        // Faces of a subset bound to a material of its own draw with it.
        const std::vector<UsdGeomSubset> subsets =
            binding.GetMaterialBindSubsets();
        if (!subsets.empty()) {
            faceGroup.assign(counts.size(), 0);
            for (const UsdGeomSubset &subset : subsets) {
                TfToken elementType;
                subset.GetElementTypeAttr().Get(&elementType);
                if (elementType != UsdGeomTokens->face) {
                    continue;
                }
                const int32_t material =
                    MaterialIndex(UsdShadeMaterialBindingAPI(subset.GetPrim())
                                      .ComputeBoundMaterial(),
                                  scene, materials);
                VtIntArray faces;
                subset.GetIndicesAttr().Get(&faces, time);
                const int32_t group = int32_t(groupMaterial.size());
                groupMaterial.push_back(material < 0 ? own : material);
                for (int f : faces) {
                    if (f >= 0 && size_t(f) < faceGroup.size()) {
                        faceGroup[size_t(f)] = group;
                    }
                }
            }
        }
    } else if (const UsdGeomBasisCurves curves{prim}) {
        geom->kind = GeomKind::Curves;
        VtIntArray c;
        VtVec3fArray p;
        VtFloatArray w;
        curves.GetCurveVertexCountsAttr().Get(&c, time);
        curves.GetPointsAttr().Get(&p, time);
        curves.GetWidthsAttr().Get(&w, time);
        TfToken type, basis, wrap;
        curves.GetTypeAttr().Get(&type, time);
        curves.GetBasisAttr().Get(&basis, time);
        curves.GetWrapAttr().Get(&wrap, time);
        geom->curveCounts.assign(c.begin(), c.end());
        geom->curveWidths.assign(w.begin(), w.end());
        geom->curveCubic = type == UsdGeomTokens->cubic;
        geom->curveBasis = basis.GetString();
        geom->curvePeriodic = wrap == UsdGeomTokens->periodic;
        geom->sourcePoints.resize(p.size() * 3);
        const float *data = reinterpret_cast<const float *>(p.cdata());
        std::copy(data, data + p.size() * 3, geom->sourcePoints.begin());
        // Primvars of curves are per curve point, not per tube point: the
        // tube takes the first colour.
        if (geom->displayColor.interp != Interp::None) {
            geom->displayColor.values.resize(3);
            geom->displayColor.indices.clear();
            geom->displayColor.interp = Interp::Constant;
        }
        if (geom->displayOpacity.interp != Interp::None) {
            geom->displayOpacity.values.resize(1);
            geom->displayOpacity.indices.clear();
            geom->displayOpacity.interp = Interp::Constant;
        }
        geom->parts.assign(1, Part{0, 0, own});
        BuildTubes(geom);
        ComputeBounds(geom);
        return true;
    } else if (const UsdGeomPoints points{prim}) {
        geom->kind = GeomKind::Points;
        VtVec3fArray p;
        VtFloatArray w;
        points.GetPointsAttr().Get(&p, time);
        points.GetWidthsAttr().Get(&w, time);
        geom->curveWidths.assign(w.begin(), w.end());
        geom->sourcePoints.resize(p.size() * 3);
        const float *data = reinterpret_cast<const float *>(p.cdata());
        std::copy(data, data + p.size() * 3, geom->sourcePoints.begin());
        // A value a point is a value a sphere: one a face of the spheres.
        for (Primvar *pv : {&geom->displayColor, &geom->displayOpacity}) {
            if (pv->interp == Interp::Vertex) {
                pv->interp = Interp::Uniform;
            } else if (pv->interp == Interp::FaceVarying) {
                *pv = Primvar();
            }
        }
        geom->normals = Primvar();
        geom->parts.assign(
            1, Part{0, 0, MeshLightMaterial(prim, time, own, *geom, scene)});
        BuildSpheres(geom);
        ComputeBounds(geom);
        return true;
    } else {
        Generated generated;
        if (!BuildImplicit(prim, time, &generated)) {
            return false;
        }
        geom->kind = GeomKind::Implicit;
        geom->sourcePoints = generated.points;
        counts = std::move(generated.counts);
        indices = std::move(generated.indices);
        geom->normals = std::move(generated.normals);
        geom->leftHanded = generated.leftHanded;
    }
    // Texture coordinates, by the name the first textured material reads.
    for (int32_t material : groupMaterial) {
        if (material >= 0 && scene->materials[size_t(material)].Textured()) {
            ReadPrimvar<GfVec2f, 2>(
                primvars.GetPrimvar(
                    TfToken(scene->materials[size_t(material)].stPrimvar)),
                time, &geom->st);
            break;
        }
    }
    const bool subdivides = geom->kind == GeomKind::Mesh &&
                            (scheme == UsdGeomTokens->catmullClark ||
                             scheme == UsdGeomTokens->loop) &&
                            RefineLevel() > 0;
    if (subdivides) {
        // USD leaves a subdivision surface's normals to the surface.
        geom->normals = Primvar();
        std::vector<Primvar *> faceVarying;
        std::vector<Primvar *> vertex;
        for (Primvar *pv :
             {&geom->displayColor, &geom->displayOpacity, &geom->st}) {
            if (pv->interp == Interp::FaceVarying) {
                faceVarying.push_back(pv);
            } else if (pv->interp == Interp::Vertex) {
                vertex.push_back(pv);
            }
        }
        auto refined = Refine(UsdGeomMesh(prim), time, scheme, counts, indices,
                              geom->sourcePoints.size() / 3, geom->leftHanded,
                              faceVarying);
        if (refined) {
            for (Primvar *pv : vertex) {
                std::vector<float> flat(pv->values);
                if (!pv->indices.empty()) {
                    flat.clear();
                    for (int32_t k : pv->indices) {
                        flat.insert(
                            flat.end(), pv->values.begin() + k * pv->components,
                            pv->values.begin() + (k + 1) * pv->components);
                    }
                    pv->indices.clear();
                }
                if (flat.size() ==
                    geom->sourcePoints.size() / 3 * pv->components) {
                    pv->values = RefineAny(*refined, flat, pv->components, -1);
                } else {
                    *pv = Primvar(); // values that do not match the points
                }
            }
            std::vector<int32_t> groups;
            if (!faceGroup.empty()) {
                for (int32_t f : refined->faceParent) {
                    groups.push_back(faceGroup[size_t(f)]);
                }
            }
            geom->subdivision = refined;
            geom->points = RefineVertex<3>(*refined, geom->sourcePoints);
            TriangulateGrouped(refined->counts, refined->indices, groups,
                               groupMaterial, geom);
            // Uniform primvars and subsets name the cage's faces.
            for (uint32_t &f : geom->triFace) {
                f = uint32_t(refined->faceParent[f]);
            }
            geom->faceCount = uint32_t(counts.size());
            ComputeBounds(geom);
            return true;
        }
    }
    // Without normals, a mesh that does not subdivide is shaded flat and a
    // subdivision cage smooth.
    geom->flatShaded =
        geom->kind == GeomKind::Mesh && geom->normals.interp == Interp::None &&
        (scheme == UsdGeomTokens->none || scheme == UsdGeomTokens->bilinear);
    geom->points = geom->sourcePoints;
    TriangulateGrouped(counts, indices, faceGroup, groupMaterial, geom);
    ComputeBounds(geom);
    return true;
}

// A drawable prim read into `geom`; false when it draws nothing.
bool
ReadGeom(const UsdPrim &prim, UsdTimeCode time, SceneData *scene,
         std::map<std::string, int32_t> *materials, Geom *geom)
{
    if (!ReadSurfaceGeom(prim, time, scene, materials, geom)) {
        return false;
    }
    bool normalize = false;
    if (prim.HasAPI<UsdLuxMeshLightAPI>() &&
        UsdLuxLightAPI(prim).GetNormalizeAttr().Get(&normalize, time) &&
        normalize) {
        // A normalized mesh light emits its power over its whole surface.
        double area = 0.0;
        const std::vector<float> &p = geom->points;
        for (size_t t = 0; t + 2 < geom->triPoints.size(); t += 3) {
            const float *a = &p[size_t(geom->triPoints[t]) * 3];
            const float *b = &p[size_t(geom->triPoints[t + 1]) * 3];
            const float *c = &p[size_t(geom->triPoints[t + 2]) * 3];
            const GfVec3d e1(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            const GfVec3d e2(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
            area += 0.5 * GfCross(e1, e2).GetLength();
        }
        std::set<int32_t> lit;
        for (const Part &part : geom->parts) {
            if (part.material >= 0 && area > 1e-12 &&
                lit.insert(part.material).second) {
                Material &m = scene->materials[size_t(part.material)];
                if (m.emissiveIsRadiance &&
                    m.path == geom->path + ".meshLight") {
                    for (float &e : m.emissive) {
                        e /= float(area);
                    }
                }
            }
        }
    }
    return true;
}

bool
ReadLight(const UsdPrim &prim, UsdTimeCode time, Light *light)
{
    const UsdLuxLightAPI api(prim);
    if (!prim.HasAPI<UsdLuxLightAPI>()) {
        return false;
    }
    if (prim.IsA<UsdLuxDistantLight>()) {
        light->kind = LightKind::Distant;
        UsdLuxDistantLight(prim).GetAngleAttr().Get(&light->angle, time);
    } else if (prim.IsA<UsdLuxDomeLight>()) {
        light->kind = LightKind::Dome;
        SdfAssetPath file;
        if (UsdLuxDomeLight(prim).GetTextureFileAttr().Get(&file, time)) {
            light->texture = file.GetResolvedPath();
        }
    } else if (prim.IsA<UsdLuxSphereLight>()) {
        light->kind = LightKind::Sphere;
        UsdLuxSphereLight(prim).GetRadiusAttr().Get(&light->radius, time);
    } else if (prim.IsA<UsdLuxRectLight>()) {
        light->kind = LightKind::Rect;
        UsdLuxRectLight(prim).GetWidthAttr().Get(&light->width, time);
        UsdLuxRectLight(prim).GetHeightAttr().Get(&light->height, time);
    } else if (prim.IsA<UsdLuxDiskLight>()) {
        light->kind = LightKind::Disk;
        UsdLuxDiskLight(prim).GetRadiusAttr().Get(&light->radius, time);
    } else if (prim.IsA<UsdLuxCylinderLight>()) {
        light->kind = LightKind::Cylinder;
        UsdLuxCylinderLight(prim).GetRadiusAttr().Get(&light->radius, time);
        UsdLuxCylinderLight(prim).GetLengthAttr().Get(&light->length, time);
    } else {
        // A mesh or volume light, a portal or a plugin light: not drawn.
        return false;
    }
    float intensity = 1.0f, exposure = 0.0f;
    GfVec3f color(1.0f);
    api.GetIntensityAttr().Get(&intensity, time);
    api.GetExposureAttr().Get(&exposure, time);
    api.GetColorAttr().Get(&color, time);
    api.GetNormalizeAttr().Get(&light->normalize, time);
    bool useTemperature = false;
    float temperature = 6500.0f;
    if (api.GetEnableColorTemperatureAttr().Get(&useTemperature, time) &&
        useTemperature &&
        api.GetColorTemperatureAttr().Get(&temperature, time)) {
        // A blackbody's colour, of luminance one, tints the light's own.
        const GfVec3f tint = UsdLuxBlackbodyTemperatureAsRgb(temperature);
        color = GfCompMult(color, tint);
    }
    light->intensity = intensity * std::exp2(exposure);
    std::copy(color.data(), color.data() + 3, light->color);
    api.GetDiffuseAttr().Get(&light->diffuse, time);
    api.GetSpecularAttr().Get(&light->specular, time);
    const UsdLuxShapingAPI shaping(prim);
    for (const UsdAttribute &attr :
         {shaping.GetShapingConeAngleAttr(),
          shaping.GetShapingConeSoftnessAttr(), shaping.GetShapingFocusAttr(),
          shaping.GetShapingFocusTintAttr()}) {
        light->shaped = light->shaped || (attr && attr.HasAuthoredValue());
    }
    if (light->shaped) {
        shaping.GetShapingConeAngleAttr().Get(&light->coneAngle, time);
        shaping.GetShapingConeSoftnessAttr().Get(&light->coneSoftness, time);
        shaping.GetShapingFocusAttr().Get(&light->focus, time);
        GfVec3f tint(0.0f);
        shaping.GetShapingFocusTintAttr().Get(&tint, time);
        std::copy(tint.data(), tint.data() + 3, light->focusTint);
    }

    light->visible = Drawn(UsdGeomImageable(prim), time);
    return true;
}

bool
StartsWith(const std::string &text, const std::string &prefix)
{
    return text.size() >= prefix.size() &&
           text.compare(0, prefix.size(), prefix) == 0 &&
           (text.size() == prefix.size() || prefix == "/" ||
            text[prefix.size()] == '/' || text[prefix.size()] == '.');
}

// A PointInstancer's prototypes and the transforms of their instances. The
// prototype roots' own transforms are left out of them: they are on the
// prototypes' nodes, under the instancer's.
Instancer
ReadInstancer(const UsdGeomPointInstancer &pi, UsdTimeCode time,
              const SceneData &scene, int32_t node)
{
    Instancer out;
    out.node = node;
    out.path = scene.nodes[size_t(node)].path;
    SdfPathVector prototypes;
    pi.GetPrototypesRel().GetTargets(&prototypes);
    for (const SdfPath &p : prototypes) {
        out.prototypes.push_back(Rename(scene, p));
    }
    out.instances.resize(prototypes.size());
    VtMatrix4dArray xforms;
    VtIntArray protoIndices;
    pi.GetProtoIndicesAttr().Get(&protoIndices, time);
    if (!pi.ComputeInstanceTransformsAtTime(
            &xforms, time, time, UsdGeomPointInstancer::ExcludeProtoXform,
            UsdGeomPointInstancer::IgnoreMask)) {
        return out;
    }
    // invisibleIds and inactiveIds hide instances.
    const std::vector<bool> mask = pi.ComputeMaskAtTime(time);
    for (size_t i = 0; i < xforms.size() && i < protoIndices.size(); ++i) {
        const int proto = protoIndices[i];
        if (proto < 0 || size_t(proto) >= out.instances.size() ||
            (!mask.empty() && i < mask.size() && !mask[i])) {
            continue;
        }
        const double *m = xforms[i].GetArray();
        out.instances[size_t(proto)].insert(out.instances[size_t(proto)].end(),
                                            m, m + 16);
    }
    return out;
}

// Marks every geom under an instancer's prototype as drawn through it.
void
BindPrototypes(SceneData *scene)
{
    for (size_t i = 0; i < scene->instancers.size(); ++i) {
        const Instancer &inst = scene->instancers[i];
        for (size_t p = 0; p < inst.prototypes.size(); ++p) {
            const std::string &root = inst.prototypes[p];
            for (Geom &g : scene->geoms) {
                if (g.instancer < 0 && StartsWith(g.path, root)) {
                    g.instancer = int32_t(i);
                    g.prototype = int32_t(p);
                }
            }
        }
    }
}

// Walks the stage under `sourceRoot` and fills `scene`.
bool
Walk(const UsdStageRefPtr &stage, SceneData *scene, std::string *error)
{
    const UsdTimeCode time(scene->time);
    scene->nodes.clear();
    scene->geoms.clear();
    scene->materials.clear();
    scene->lights.clear();
    scene->instancers.clear();
    scene->nodeByPath.clear();
    scene->geomByPath.clear();
    const UsdPrim start = stage->GetPrimAtPath(SdfPath(scene->sourceRoot));
    if (!start) {
        *error = "metal backend: no prim at " + scene->sourceRoot;
        return false;
    }
    std::map<std::string, int32_t> materials;
    UsdPrimRange range(start,
                       UsdTraverseInstanceProxies(UsdPrimDefaultPredicate));
    for (auto it = range.begin(); it != range.end(); ++it) {
        const UsdPrim &prim = *it;
        if (prim.IsPseudoRoot()) {
            continue;
        }
        if (prim.IsA<UsdShadeMaterial>() || prim.IsA<UsdShadeShader>()) {
            it.PruneChildren();
            continue;
        }
        Node node;
        node.path = Rename(*scene, prim.GetPath());
        const auto parent = scene->nodeByPath.find(
            Rename(*scene, prim.GetPath().GetParentPath()));
        node.parent = parent == scene->nodeByPath.end() ? -1 : parent->second;
        ReadNode(prim, time, &node);
        const int32_t index = int32_t(scene->nodes.size());
        scene->nodeByPath[node.path] = index;
        scene->nodes.push_back(std::move(node));

        if (prim.IsA<UsdGeomGprim>()) {
            Geom geom;
            geom.path = scene->nodes.back().path;
            geom.node = index;
            if (ReadGeom(prim, time, scene, &materials, &geom)) {
                scene->geomByPath[geom.path] = int32_t(scene->geoms.size());
                scene->geoms.push_back(std::move(geom));
            }
        } else if (prim.HasAPI<UsdLuxLightAPI>()) {
            Light light;
            light.path = scene->nodes.back().path;
            light.node = index;
            if (ReadLight(prim, time, &light)) {
                scene->lights.push_back(std::move(light));
            }
        } else if (const UsdGeomPointInstancer instancer{prim}) {
            if (Drawn(UsdGeomImageable(prim), time)) {
                scene->instancers.push_back(
                    ReadInstancer(instancer, time, *scene, index));
            }
        }
    }
    BindPrototypes(scene);
    return true;
}

} // namespace

void
RegenerateGeometry(Geom *geom)
{
    if (geom->kind == GeomKind::Curves) {
        BuildTubes(geom);
    } else if (geom->kind == GeomKind::Points) {
        BuildSpheres(geom);
    } else if (geom->subdivision) {
        const auto &r =
            *static_cast<const Refinement *>(geom->subdivision.get());
        geom->points = RefineVertex<3>(r, geom->sourcePoints);
    } else {
        geom->points = geom->sourcePoints;
    }
    ComputeBounds(geom);
}

void
RefinePrimvar(const Geom &geom, Primvar *pv)
{
    if (!geom.subdivision || pv->interp != Interp::Vertex) {
        return;
    }
    const auto &r = *static_cast<const Refinement *>(geom.subdivision.get());
    if (pv->values.size() == r.coarsePoints * pv->components &&
        pv->indices.empty()) {
        pv->values = RefineAny(r, pv->values, pv->components, -1);
    }
}

bool
LoadRootLayer(const std::string &rootLayer, double time, SceneData *out,
              std::string *error)
{
    UsdStageRefPtr stage;
    if (rootLayer.empty()) {
        stage = UsdStage::CreateInMemory();
    } else {
        const SdfLayerRefPtr layer = SdfLayer::FindOrOpen(rootLayer);
        if (!layer) {
            *error = "metal backend: could not open " + rootLayer;
            return false;
        }
        stage = UsdStage::Open(layer, UsdStage::LoadAll);
    }
    if (!stage) {
        *error = "metal backend: could not compose " + rootLayer;
        return false;
    }
    out->sourceRoot = "/";
    out->root = "/";
    out->time = time;
    Hold(stage, out);
    return Walk(stage, out, error);
}

bool
Reload(SceneData *scene, std::string *error)
{
    const UsdStageRefPtr stage = StageOf(*scene);
    if (!stage) {
        *error = "metal backend: no stage to read again";
        return false;
    }
    return Walk(stage, scene, error);
}

bool
RefreshPrims(const std::vector<std::string> &paths, SceneData *scene,
             Refreshed *refreshed, std::string *error)
{
    (void)error;
    const UsdStageRefPtr stage = StageOf(*scene);
    if (!stage) {
        return false;
    }
    const UsdTimeCode time(scene->time);
    std::set<std::string> prims;
    for (const std::string &text : paths) {
        if (!SdfPath::IsValidPathString(text)) {
            return false;
        }
        SdfPath path = SdfPath(text).GetPrimPath();
        UsdPrim prim = stage->GetPrimAtPath(path);
        // A subset is read with its mesh.
        if (prim && prim.IsA<UsdGeomSubset>()) {
            path = path.GetParentPath();
            prim = prim.GetParent();
        }
        if (!prim) {
            return false; // removed: the caller reads everything again
        }
        const std::string name = Rename(*scene, path);
        if (prim.IsA<UsdShadeMaterial>() || prim.IsA<UsdShadeShader>()) {
            refreshed->materials = true;
            continue;
        }
        if (!scene->nodeByPath.count(name)) {
            return false; // a prim the store does not have yet
        }
        // An instancer or a prototype of one is read again with the stage.
        for (const Instancer &inst : scene->instancers) {
            if (StartsWith(name, inst.path)) {
                return false;
            }
            for (const std::string &proto : inst.prototypes) {
                if (StartsWith(name, proto)) {
                    return false;
                }
            }
        }
        prims.insert(name);
    }
    if (refreshed->materials) {
        // Values of a material reach every mesh bound to it; read them all.
        std::map<std::string, int32_t> cache;
        std::vector<Material> previous = scene->materials;
        for (size_t i = 0; i < previous.size(); ++i) {
            const UsdShadeMaterial material(
                stage->GetPrimAtPath(Unname(*scene, previous[i].path)));
            if (!material) {
                continue;
            }
            Material fresh;
            fresh.path = previous[i].path;
            const UsdShadeShader surface = material.ComputeSurfaceSource(
                {UsdShadeTokens->universalRenderContext});
            TfToken id;
            if (surface && surface.GetShaderId(&id) &&
                id == TfToken("UsdPreviewSurface")) {
                ReadSurface(surface, &fresh);
            }
            scene->materials[i] = std::move(fresh);
        }
    }
    if (prims.empty()) {
        return true;
    }
    std::map<std::string, int32_t> materials;
    for (size_t i = 0; i < scene->materials.size(); ++i) {
        materials[scene->materials[i].path] = int32_t(i);
    }
    const size_t materialCount = scene->materials.size();
    for (size_t n = 0; n < scene->nodes.size(); ++n) {
        Node &node = scene->nodes[n];
        const bool under =
            std::any_of(prims.begin(), prims.end(), [&](const std::string &p) {
                return StartsWith(node.path, p);
            });
        if (!under) {
            continue;
        }
        const UsdPrim prim = stage->GetPrimAtPath(Unname(*scene, node.path));
        if (!prim) {
            return false;
        }
        double before[16];
        std::copy(node.local, node.local + 16, before);
        ReadNode(prim, time, &node);
        refreshed->nodes =
            refreshed->nodes || !std::equal(before, before + 16, node.local);
        const auto geom = scene->geomByPath.find(node.path);
        if (geom != scene->geomByPath.end()) {
            Geom &g = scene->geoms[size_t(geom->second)];
            Geom fresh;
            fresh.path = g.path;
            fresh.node = g.node;
            if (!ReadGeom(prim, time, scene, &materials, &fresh)) {
                return false;
            }
            g = std::move(fresh);
            refreshed->geoms.push_back(geom->second);
        }
        for (Light &light : scene->lights) {
            if (light.path == node.path) {
                ReadLight(prim, time, &light);
                refreshed->lights = true;
            }
        }
    }
    refreshed->materials =
        refreshed->materials || scene->materials.size() != materialCount;
    return true;
}

bool
LoadLayerText(const std::string &usda, const std::string &root, SceneData *out,
              std::string *error)
{
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    if (!layer || !layer->ImportFromString(usda)) {
        *error = "metal backend: the layer for " + root + " does not parse";
        return false;
    }
    const UsdStageRefPtr stage = UsdStage::Open(layer, UsdStage::LoadAll);
    if (!stage || !stage->GetDefaultPrim()) {
        *error =
            "metal backend: the layer for " + root + " has no default prim";
        return false;
    }
    out->sourceRoot = stage->GetDefaultPrim().GetPath().GetString();
    out->root = root;
    out->time = UsdTimeCode::Default().GetValue();
    Hold(stage, out);
    return Walk(stage, out, error);
}

} // namespace ovrig::render::metal
