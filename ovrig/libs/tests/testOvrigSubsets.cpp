// The subsets ovrigScene authors are the ones OpenUSD reads, and the other
// way about: an edge is two points, the lower first, both ways. This is
// the one test of the scene library that also talks to OpenUSD itself.
#include "ovrig/scene.h"

#include "pxr/base/tf/token.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/mesh.h"
#include "pxr/usd/usdGeom/subset.h"
#include "pxr/usd/usdGeom/tokens.h"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

int gFailures = 0;

void
Check(bool ok, const char *what)
{
    if (!ok) {
        ++gFailures;
        std::fprintf(stderr, "FAILED: %s\n", what);
    }
}

ovrig_str_t
Str(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

// A strip of three quads: points 0 to 3 below, 4 to 7 above.
const char *const kStrip =
    "#usda 1.0\n(\n    defaultPrim = \"Strip\"\n)\n\n"
    "def Mesh \"Strip\"\n{\n"
    "    int[] faceVertexCounts = [4, 4, 4]\n"
    "    int[] faceVertexIndices = [0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6]\n"
    "    point3f[] points = [(0,0,0), (1,0,0), (2,0,0), (3,0,0), (0,1,0), "
    "(1,1,0), (2,1,0), (3,1,0)]\n"
    "    uniform token subdivisionScheme = \"none\"\n}\n";

ovrig_scene_t *
Open(const std::string &file)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(file);
    ovrig_scene_t *scene = nullptr;
    return ovrig_scene_open(&desc, &scene) == OVRIG_OK ? scene : nullptr;
}

ovrig_path_id_t
Id(ovrig_scene_t *scene, const std::string &path)
{
    ovrig_path_id_t id = OVRIG_INVALID_PATH_ID;
    ovrig_scene_path_id(scene, Str(path), &id);
    return id;
}

ovrig_status_t
Edit(ovrig_scene_t *scene, ovrig_path_id_t mesh, const std::string &name,
     ovrig_subset_op_t op, const std::string &text,
     const std::vector<int32_t> &indices = {})
{
    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Subsets"), &edit);
    ovrig_edit_subset(edit, mesh, Str(name), op, Str(text), indices.data(),
                      uint32_t(indices.size()));
    return ovrig_edit_commit(edit);
}

} // namespace

int
main(int argc, char **argv)
{
    namespace fs = std::filesystem;
    if (argc < 2) {
        std::fprintf(stderr, "usage: testOvrigSubsets <scratch directory>\n");
        return 2;
    }
    const fs::path scratch = fs::u8path(argv[1]);
    fs::create_directories(scratch);
    const std::string file = (scratch / "strip.usda").generic_u8string();
    std::ofstream(fs::u8path(file), std::ios::binary) << kStrip;

    // What the scene library authors, OpenUSD reads.
    {
        ovrig_scene_t *scene = Open(file);
        if (!scene) {
            Check(false, "the strip opens");
            return 1;
        }
        const ovrig_path_id_t mesh = Id(scene, "/Strip");
        // The two cross edges, one given the higher point first.
        Check(Edit(scene, mesh, "rungs", OVRIG_SUBSET_CREATE, "edge",
                   {5, 1, 2, 6}) == OVRIG_OK &&
                  Edit(scene, mesh, "rungs", OVRIG_SUBSET_SET_FAMILY,
                       "creases") == OVRIG_OK &&
                  Edit(scene, mesh, "creases", OVRIG_SUBSET_SET_FAMILY_TYPE,
                       "nonOverlapping") == OVRIG_OK &&
                  Edit(scene, mesh, "ends", OVRIG_SUBSET_CREATE, "face",
                       {2, 0}) == OVRIG_OK &&
                  Edit(scene, mesh, "corners", OVRIG_SUBSET_CREATE, "point",
                       {7, 0}) == OVRIG_OK,
              "subsets of edges, faces and points are authored");
        uint32_t layers = 0;
        ovrig_file_layer_t root{};
        ovrig_scene_file_layers(scene, &root, 1, &layers);
        const std::string path(root.path.data, root.path.size);
        const ovrig_str_t view = Str(path);
        Check(ovrig_scene_save_layers(scene, &view, 1) == OVRIG_OK,
              "and saved");
        ovrig_scene_close(scene);
    }
    {
        const UsdStageRefPtr stage = UsdStage::Open(file);
        const UsdGeomMesh mesh(stage ? stage->GetPrimAtPath(SdfPath("/Strip"))
                                     : UsdPrim());
        if (!mesh) {
            Check(false, "OpenUSD opens what was saved");
            return 1;
        }
        const UsdGeomImageable geom(mesh.GetPrim());
        const TfToken creases("creases");
        Check(UsdGeomSubset::GetAllGeomSubsets(geom).size() == 3,
              "OpenUSD finds three subsets on the mesh");
        const std::vector<UsdGeomSubset> edges =
            UsdGeomSubset::GetGeomSubsets(geom, UsdGeomTokens->edge, creases);
        VtIntArray indices;
        TfToken type;
        Check(edges.size() == 1 &&
                  edges[0].GetPrim().GetName() == TfToken("rungs") &&
                  edges[0].GetElementTypeAttr().Get(&type) &&
                  type == UsdGeomTokens->edge &&
                  edges[0].GetIndicesAttr().Get(&indices) &&
                  indices == VtIntArray({1, 5, 2, 6}),
              "the edge subset is of element type edge, each edge a pair of "
              "points with the lower first");
        std::string reason;
        Check(UsdGeomSubset::GetFamilyType(geom, creases) ==
                      UsdGeomTokens->nonOverlapping &&
                  UsdGeomSubset::ValidateFamily(geom, UsdGeomTokens->edge,
                                                creases, &reason),
              "OpenUSD finds the family valid");
        // The strip has ten edges; the family names two of them.
        const VtIntArray unassigned = UsdGeomSubset::GetUnassignedIndices(
            geom, UsdGeomTokens->edge, creases);
        bool named = false;
        for (size_t i = 0; i + 1 < unassigned.size(); i += 2) {
            named = named || (unassigned[i] == 1 && unassigned[i + 1] == 5) ||
                    (unassigned[i] == 2 && unassigned[i + 1] == 6);
        }
        Check(unassigned.size() == 16 && !named,
              "and counts the mesh's other eight edges as unassigned, so it "
              "reads the pairs as the edges they are");
        const std::vector<UsdGeomSubset> faces =
            UsdGeomSubset::GetGeomSubsets(geom, UsdGeomTokens->face);
        const std::vector<UsdGeomSubset> points =
            UsdGeomSubset::GetGeomSubsets(geom, UsdGeomTokens->point);
        VtIntArray faceIndices, pointIndices;
        Check(faces.size() == 1 &&
                  faces[0].GetIndicesAttr().Get(&faceIndices) &&
                  faceIndices == VtIntArray({0, 2}) && points.size() == 1 &&
                  points[0].GetIndicesAttr().Get(&pointIndices) &&
                  pointIndices == VtIntArray({0, 7}),
              "the face and point subsets read as authored");

        // What OpenUSD authors, the scene library reads.
        UsdGeomSubset::CreateGeomSubset(geom, TfToken("rails"),
                                        UsdGeomTokens->edge,
                                        VtIntArray({0, 1, 6, 7}), creases);
        stage->GetRootLayer()->Save();
    }
    {
        ovrig_scene_t *scene = Open(file);
        if (!scene) {
            Check(false, "the strip opens again");
            return 1;
        }
        const ovrig_path_id_t mesh = Id(scene, "/Strip");
        uint32_t n = 0;
        ovrig_subset_t subsets[8];
        ovrig_scene_subsets(scene, mesh, subsets, 8, &n);
        bool found = false;
        ovrig_path_id_t rails = OVRIG_INVALID_PATH_ID;
        for (uint32_t i = 0; i < n && i < 8; ++i) {
            const std::string name(subsets[i].name.data, subsets[i].name.size);
            if (name == "rails") {
                found = subsets[i].element == OVRIG_SUBSET_EDGE &&
                        subsets[i].index_count == 4 &&
                        std::string(subsets[i].family.data,
                                    subsets[i].family.size) == "creases" &&
                        subsets[i].problem.size == 0;
                rails = subsets[i].prim;
            }
        }
        int32_t indices[4] = {-1, -1, -1, -1};
        uint32_t count = 0;
        Check(n == 4 && found &&
                  ovrig_scene_subset_indices(scene, rails, indices, 4,
                                             &count) == OVRIG_OK &&
                  count == 4 && indices[0] == 0 && indices[1] == 1 &&
                  indices[2] == 6 && indices[3] == 7,
              "an edge subset OpenUSD authored is listed as edges, valid in "
              "its family");
        ovrig_scene_close(scene);
    }
    if (gFailures) {
        std::fprintf(stderr, "%d failure(s)\n", gFailures);
        return 1;
    }
    std::printf("testOvrigSubsets: ok\n");
    return 0;
}
