// The Metal backend's scene store, on the CPU: what it reads from a USD stage
// (its own copy of the composed stage, or a layer added beside it) as plain
// arrays, before any of it goes to the GPU. Private to ovrigRender's Metal
// backend; no OpenUSD or Metal type appears here, so the backend's
// Objective-C++ never includes OpenUSD.
#ifndef OVRIG_RENDER_METAL_SCENE_DATA_H
#define OVRIG_RENDER_METAL_SCENE_DATA_H

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovrig::render::metal {

// How a primvar's values map onto a mesh (UsdGeom interpolation).
enum class Interp : uint8_t {
    None = 0,     // no values: the fallback
    Constant = 1, // one value
    Uniform = 2,  // a value a face
    Vertex = 3,   // a value a point (also varying)
    FaceVarying = 4
};

// The UsdPreviewSurface inputs a UsdUVTexture can drive, in the order the
// GPU's material table keeps them.
enum TexSlot : uint8_t {
    kTexDiffuse = 0,
    kTexEmissive,
    kTexSpecular,
    kTexRoughness,
    kTexMetallic,
    kTexOpacity,
    kTexNormal,
    kTexClearcoat,
    kTexClearcoatRoughness,
    kTexOcclusion,
    kTexSlots
};

// UsdUVTexture's wrapS and wrapT.
enum class Wrap : uint8_t { Repeat = 0, Clamp = 1, Mirror = 2, Black = 3 };

// A UsdUVTexture behind one input: its file, which of its outputs the input
// reads, and the UsdTransform2d between its st and the primvar.
struct TextureRef {
    std::string file; // resolved; empty: the input is not textured
    bool srgb = true; // the image's values are sRGB-encoded (sourceColorSpace)
    uint8_t channel = 4; // 0 to 3: r, g, b, a; 4: rgb
    Wrap wrapS = Wrap::Repeat;
    Wrap wrapT = Wrap::Repeat;
    float scale[4] = {1, 1, 1, 1};
    float bias[4] = {0, 0, 0, 0};
    float stScale[2] = {1, 1};
    float stRotation = 0.0f; // degrees
    float stTranslation[2] = {0, 0};
};

// A UsdPreviewSurface, or what stands in for one.
struct Material {
    std::string path;
    float diffuse[3] = {0.18f, 0.18f, 0.18f};
    float emissive[3] = {0.0f, 0.0f, 0.0f};
    float specular[3] = {1.0f, 1.0f, 1.0f};
    float opacity = 1.0f;
    float opacityThreshold = 0.0f;
    float roughness = 0.5f;
    float metallic = 0.0f;
    float ior = 1.5f;
    float clearcoat = 0.0f;
    float clearcoatRoughness = 0.01f;
    float occlusion = 1.0f;
    bool specularWorkflow = false;
    // A mesh light's: `emissive` is the radiance it emits, not an
    // emissiveColor the renderer scales.
    bool emissiveIsRadiance = false;
    TextureRef textures[kTexSlots];
    // The primvar the textures' st read (UsdPrimvarReader_float2).
    std::string stPrimvar = "st";

    bool Textured() const
    {
        for (const TextureRef &t : textures) {
            if (!t.file.empty()) {
                return true;
            }
        }
        return false;
    }
};

// A run of a mesh's triangles drawn with one material (a GeomSubset with a
// material of its own, or the mesh's own binding).
struct Part {
    uint32_t firstTriangle = 0;
    uint32_t triangleCount = 0;
    int32_t material = -1; // into SceneData::materials; -1: displayColor
};

// A primvar's values, as floats, `components` wide.
struct Primvar {
    Interp interp = Interp::None;
    uint32_t components = 0;
    std::vector<float> values;
    std::vector<int32_t> indices; // indexed primvars; empty when flat
};

enum class GeomKind : uint8_t {
    Mesh = 0,
    Curves = 1,   // BasisCurves, drawn as tubes built from its points
    Implicit = 2, // Cube, Sphere, ... tessellated once
    Points = 3    // UsdGeomPoints, a sphere a point as wide as its width
};

// A drawable prim: a mesh, or curves or an implicit surface made into one.
struct Geom {
    std::string path;
    int32_t node = -1; // its transform, in SceneData::nodes
    GeomKind kind = GeomKind::Mesh;
    // The prim's own points, local space: what writes replace. For curves
    // these are the curve points; `points` below is then the tube.
    std::vector<float> sourcePoints;
    // Topology of the drawn surface, triangles grouped by part.
    std::vector<float> points;           // xyz, local
    std::vector<uint32_t> triPoints;     // 3 a triangle: point indices
    std::vector<uint32_t> triFace;       // a triangle: its face
    std::vector<uint32_t> triFaceVertex; // 3 a triangle: face-vertex index
    std::vector<Part> parts;
    uint32_t faceCount = 0;
    // Curves: what turns curve points into the tube. Points: their widths.
    std::vector<int32_t> curveCounts;
    std::vector<float> curveWidths;
    std::string curveBasis; // "linear", "bezier", "bspline", "catmullRom"
    bool curveCubic = false;
    bool curvePeriodic = false;
    // Primvars the renderer draws with.
    Primvar displayColor;
    Primvar displayOpacity;
    Primvar normals; // authored normals; used until the points move
    Primvar st;
    // A mesh with no normals and no subdivision draws a normal a face.
    bool flatShaded = false;
    // A subdivision mesh's refinement (OpenSubdiv), type-erased: the drawn
    // surface is its refined points and faces; `sourcePoints` stay the cage
    // a pose writes.
    std::shared_ptr<void> subdivision;
    bool doubleSided = false;
    bool leftHanded = false;
    bool castsShadow = true;
    bool visible = true;
    float bounds[6] = {0, 0, 0, 0, 0, 0}; // local min, max
    // A prototype of a PointInstancer is drawn once an instance of it, and
    // not by itself: the instancer (into SceneData::instancers) and which of
    // its prototypes this is under.
    int32_t instancer = -1;
    int32_t prototype = -1;
};

// A PointInstancer: its node, and a list of instance transforms (16 each,
// row-vector, relative to the instancer, the prototype root's own transform
// left out) for each of its prototypes.
struct Instancer {
    std::string path;
    int32_t node = -1;
    std::vector<std::string> prototypes;
    std::vector<std::vector<double>> instances;
};

enum class LightKind : uint8_t { Distant, Dome, Sphere, Rect, Disk, Cylinder };

struct Light {
    std::string path;
    LightKind kind = LightKind::Distant;
    int32_t node = -1;
    float color[3] = {1, 1, 1};
    float intensity = 1.0f; // intensity * 2^exposure
    float angle = 0.53f;    // distant: degrees
    float radius = 0.5f;    // sphere, disk, cylinder
    float width = 1.0f;     // rect
    float height = 1.0f;    // rect
    float length = 1.0f;    // cylinder
    bool normalize = false;
    std::string texture; // dome: a lat-long image, resolved
    bool visible = true;
    // inputs:diffuse and inputs:specular, the light's share of each lobe.
    float diffuse = 1.0f;
    float specular = 1.0f;
    // ShapingAPI, when any of it is authored: a cone about the light's -Z
    // and a focus toward it, its falloff tinted.
    bool shaped = false;
    float coneAngle = 90.0f; // degrees
    float coneSoftness = 0.0f;
    float focus = 0.0f;
    float focusTint[3] = {0, 0, 0};
};

// A transform in the prim hierarchy. Every prim the loader walks gets one,
// so a pose written to any of them reaches what is under it.
struct Node {
    std::string path;
    int32_t parent = -1;
    double local[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    bool resetsXformStack = false;
    bool timeVarying = false;
};

struct SceneData {
    std::vector<Node> nodes;
    std::vector<Geom> geoms;
    std::vector<Material> materials;
    std::vector<Light> lights;
    std::vector<Instancer> instancers;
    std::unordered_map<std::string, int32_t> nodeByPath;
    std::unordered_map<std::string, int32_t> geomByPath;
    // The stage these were read from (a UsdStageRefPtr, type-erased so this
    // header names no OpenUSD type), the prim read as `root` and the name it
    // is given here.
    std::shared_ptr<void> stage;
    std::string sourceRoot = "/";
    std::string root = "/";
    double time = 0.0;
};

// What RefreshPrims changed.
struct Refreshed {
    std::vector<int32_t> geoms; // read again: upload their buffers
    bool nodes = false;         // a local transform changed
    bool materials = false;     // a material's values changed
    bool lights = false;
};

// Reads the stage whose root layer is `rootLayer` (empty: an empty stage)
// at `time`. Layers already open in this process are shared, so the stage
// shows the edits the scene library has made to them and not yet saved.
bool LoadRootLayer(const std::string &rootLayer, double time, SceneData *out,
                   std::string *error);

// Reads the stage `scene` came from again, keeping its stage open.
bool Reload(SceneData *scene, std::string *error);

// Re-reads the prims at and under `paths` (prim or property paths) into
// `scene`; false when the edit changed what exists, and the caller reloads.
bool RefreshPrims(const std::vector<std::string> &paths, SceneData *scene,
                  Refreshed *refreshed, std::string *error);

// Reads a layer given as usda text whose default prim is put at `root`
// (/OvRig/Ghosts, /OvRig/Heat): its prims are named under `root`.
bool LoadLayerText(const std::string &usda, const std::string &root,
                   SceneData *out, std::string *error);

// Rebuilds the drawn surface from `geom.sourcePoints`: a mesh's points are
// its source points, refined when it subdivides; curves are made into tubes
// again.
void RegenerateGeometry(Geom *geom);

// Takes a vertex primvar given on a subdivision mesh's cage (colours written
// a point) to its refined points. Other primvars are left as they are.
void RefinePrimvar(const Geom &geom, Primvar *primvar);

} // namespace ovrig::render::metal

#endif // OVRIG_RENDER_METAL_SCENE_DATA_H
