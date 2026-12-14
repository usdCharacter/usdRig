// A mesh's UsdGeomSubsets -- see subsets.h.
#include "subsets.h"

#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/tf/token.h"
#include "pxr/usd/sdf/copyUtils.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/imageable.h"
#include "pxr/usd/usdGeom/mesh.h"
#include "pxr/usd/usdGeom/subset.h"
#include "pxr/usd/usdGeom/tokens.h"

#include <algorithm>
#include <map>
#include <set>
#include <utility>

namespace ovrig {
namespace {

SubsetElement
ElementOf(const TfToken &type)
{
    if (type == UsdGeomTokens->face) {
        return SubsetFace;
    }
    if (type == UsdGeomTokens->point) {
        return SubsetPoint;
    }
    if (type == UsdGeomTokens->edge) {
        return SubsetEdge;
    }
    return SubsetOther;
}

bool
ElementToken(const std::string &text, TfToken *out)
{
    for (const TfToken &known :
         {UsdGeomTokens->face, UsdGeomTokens->point, UsdGeomTokens->edge}) {
        if (known == text) {
            *out = known;
            return true;
        }
    }
    return false;
}

const char *
Noun(SubsetElement element, size_t count)
{
    switch (element) {
    case SubsetFace:
        return count == 1 ? "face" : "faces";
    case SubsetPoint:
        return count == 1 ? "point" : "points";
    case SubsetEdge:
        return count == 1 ? "edge" : "edges";
    default:
        return count == 1 ? "element" : "elements";
    }
}

using Edge = std::pair<int, int>;

// What a mesh has to be counted in subsets.
struct Elements {
    size_t faces = 0;
    size_t points = 0;
    std::set<Edge> edges;
};

Elements
ElementsOf(const UsdPrim &mesh, UsdTimeCode time, bool edges)
{
    Elements out;
    const UsdGeomMesh geom(mesh);
    VtIntArray counts, indices;
    VtVec3fArray points;
    geom.GetFaceVertexCountsAttr().Get(&counts, time);
    geom.GetFaceVertexIndicesAttr().Get(&indices, time);
    geom.GetPointsAttr().Get(&points, time);
    out.faces = counts.size();
    out.points = points.size();
    if (edges) {
        size_t start = 0;
        for (const int n : counts) {
            if (n < 0 || start + size_t(n) > indices.size()) {
                break;
            }
            for (int k = 0; k < n; ++k) {
                const int a = indices[start + size_t(k)];
                const int b = indices[start + size_t((k + 1) % n)];
                if (a != b) {
                    out.edges.emplace(std::min(a, b), std::max(a, b));
                }
            }
            start += size_t(n);
        }
    }
    return out;
}

// Sorted, none twice; an edge's two points the lower first.
VtIntArray
Tidy(SubsetElement element, const VtIntArray &indices)
{
    VtIntArray out;
    if (element == SubsetEdge) {
        std::set<Edge> edges;
        for (size_t i = 0; i + 1 < indices.size(); i += 2) {
            edges.emplace(std::min(indices[i], indices[i + 1]),
                          std::max(indices[i], indices[i + 1]));
        }
        out.reserve(edges.size() * 2);
        for (const Edge &edge : edges) {
            out.push_back(edge.first);
            out.push_back(edge.second);
        }
        return out;
    }
    const std::set<int> sorted(indices.begin(), indices.end());
    out.assign(sorted.begin(), sorted.end());
    return out;
}

std::string
Count(size_t count, SubsetElement element)
{
    return TfStringPrintf("%zu %s", count, Noun(element, count));
}

// Why the subsets of one family and element type are not valid, or the
// one subset with no family; empty when they are.
std::string
Problem(const UsdPrim &mesh, const std::vector<const SubsetInfo *> &members,
        const Elements &all)
{
    const SubsetInfo &first = *members.front();
    const SubsetElement element = first.element;
    if (element == SubsetOther) {
        return std::string();
    }
    const bool exclusive = !first.family.empty() &&
                           (first.familyType == UsdGeomTokens->partition ||
                            first.familyType == UsdGeomTokens->nonOverlapping);
    size_t stray = 0;
    std::map<Edge, int> uses;
    const size_t limit = element == SubsetFace ? all.faces : all.points;
    for (const SubsetInfo *member : members) {
        const VtIntArray &indices = member->indices;
        if (element == SubsetEdge) {
            stray += indices.size() % 2;
            for (size_t i = 0; i + 1 < indices.size(); i += 2) {
                const Edge edge(std::min(indices[i], indices[i + 1]),
                                std::max(indices[i], indices[i + 1]));
                if (all.edges.count(edge)) {
                    ++uses[edge];
                } else {
                    ++stray;
                }
            }
        } else {
            for (const int index : indices) {
                if (index < 0 || size_t(index) >= limit) {
                    ++stray;
                } else {
                    ++uses[Edge(index, 0)];
                }
            }
        }
    }
    std::vector<std::string> said;
    if (stray) {
        said.push_back(TfStringPrintf(
            "%zu %s no %s of the mesh", stray,
            stray == 1 ? "index names" : "indices name", Noun(element, 1)));
    }
    if (exclusive) {
        size_t shared = 0;
        for (const auto &use : uses) {
            shared += use.second > 1;
        }
        if (shared) {
            said.push_back(Count(shared, element) +
                           (shared == 1 ? " is" : " are") +
                           " in more than one subset of " + first.family);
        }
        const size_t total = element == SubsetEdge ? all.edges.size() : limit;
        if (first.familyType == UsdGeomTokens->partition &&
            uses.size() < total) {
            const size_t left = total - uses.size();
            said.push_back(Count(left, element) + (left == 1 ? " is" : " are") +
                           " in no subset of " + first.family);
        }
    }
    if (!first.family.empty()) {
        const TfToken type = element == SubsetFace    ? UsdGeomTokens->face
                             : element == SubsetPoint ? UsdGeomTokens->point
                                                      : UsdGeomTokens->edge;
        std::string reason;
        if (!UsdGeomSubset::ValidateFamily(UsdGeomImageable(mesh), type,
                                           TfToken(first.family), &reason) &&
            said.empty()) {
            said.push_back(reason);
        }
    }
    return TfStringJoin(said, "; ");
}

UsdGeomSubset
Find(const UsdPrim &mesh, const std::string &name, std::string *why)
{
    const UsdGeomSubset subset(SdfPath::IsValidIdentifier(name)
                                   ? mesh.GetChild(TfToken(name))
                                   : UsdPrim());
    if (!subset) {
        *why = mesh.GetName().GetString() + " has no subset " + name;
    }
    return subset;
}

bool
NameFree(const UsdPrim &mesh, const std::string &name, std::string *why)
{
    if (!SdfPath::IsValidIdentifier(name)) {
        *why = "'" + name +
               "' is not a name: use letters, digits and _, not a digit first";
        return false;
    }
    if (mesh.GetStage()->GetPrimAtPath(
            mesh.GetPath().AppendChild(TfToken(name)))) {
        *why =
            mesh.GetName().GetString() + " already has a child named " + name;
        return false;
    }
    return true;
}

// Whether the edit target's layer holds the prim's only opinions.
bool
OnlyIn(const UsdPrim &prim, const SdfLayerHandle &layer)
{
    const SdfPrimSpecHandleVector stack = prim.GetPrimStack();
    return stack.size() == 1 && stack.front()->GetLayer() == layer;
}

} // namespace

std::vector<SubsetInfo>
ReadSubsets(const UsdPrim &mesh, UsdTimeCode time)
{
    std::vector<SubsetInfo> out;
    const UsdGeomImageable geom(mesh);
    if (!geom) {
        return out;
    }
    bool edges = false;
    for (const UsdGeomSubset &subset : UsdGeomSubset::GetAllGeomSubsets(geom)) {
        SubsetInfo info;
        info.prim = subset.GetPrim();
        info.name = info.prim.GetName().GetString();
        TfToken type, family;
        subset.GetElementTypeAttr().Get(&type, time);
        subset.GetFamilyNameAttr().Get(&family, time);
        info.element = ElementOf(type);
        info.family = family.GetString();
        info.familyType =
            family.IsEmpty()
                ? UsdGeomTokens->unrestricted.GetString()
                : UsdGeomSubset::GetFamilyType(geom, family).GetString();
        subset.GetIndicesAttr().Get(&info.indices, time);
        edges = edges || info.element == SubsetEdge;
        out.push_back(std::move(info));
    }
    if (out.empty()) {
        return out;
    }
    const Elements all = ElementsOf(mesh, time, edges);
    std::map<std::pair<std::string, int>, std::string> problems;
    for (SubsetInfo &info : out) {
        std::vector<const SubsetInfo *> members;
        if (info.family.empty()) {
            members.push_back(&info);
            info.problem = Problem(mesh, members, all);
            continue;
        }
        const auto key = std::make_pair(info.family, int(info.element));
        auto known = problems.find(key);
        if (known == problems.end()) {
            for (const SubsetInfo &other : out) {
                if (other.family == info.family &&
                    other.element == info.element) {
                    members.push_back(&other);
                }
            }
            known = problems.emplace(key, Problem(mesh, members, all)).first;
        }
        info.problem = known->second;
    }
    return out;
}

SdfPath
SubsetEditPath(const UsdPrim &mesh, const SubsetEdit &edit)
{
    if (edit.op == SubsetSetFamilyType) {
        return mesh.GetPath().AppendProperty(
            TfToken("subsetFamily:" + edit.name + ":familyType"));
    }
    const std::string &name = edit.op == SubsetCopy ? edit.text : edit.name;
    return SdfPath::IsValidIdentifier(name)
               ? mesh.GetPath().AppendChild(TfToken(name))
               : mesh.GetPath();
}

bool
ApplySubsetEdit(const UsdPrim &mesh, const SdfLayerHandle &layer,
                const SubsetEdit &edit, std::string *why)
{
    const UsdGeomImageable geom(mesh);
    if (!mesh.IsA<UsdGeomMesh>()) {
        *why = mesh.GetPath().GetString() + " is not a mesh";
        return false;
    }
    switch (edit.op) {
    case SubsetCreate: {
        TfToken type;
        if (!ElementToken(edit.text, &type)) {
            *why = "a subset is of faces, points or edges, not '" + edit.text +
                   "'";
            return false;
        }
        if (!NameFree(mesh, edit.name, why)) {
            return false;
        }
        if (!UsdGeomSubset::CreateGeomSubset(
                geom, TfToken(edit.name), type,
                Tidy(ElementOf(type), edit.indices))) {
            *why = "could not make the subset " + edit.name;
            return false;
        }
        return true;
    }
    case SubsetSetIndices: {
        const UsdGeomSubset subset = Find(mesh, edit.name, why);
        if (!subset) {
            return false;
        }
        TfToken type;
        subset.GetElementTypeAttr().Get(&type);
        const SubsetElement element = ElementOf(type);
        if (element == SubsetOther) {
            *why = edit.name + " is of " + type.GetString() +
                   "s, which are not edited here";
            return false;
        }
        if (element == SubsetEdge && edit.indices.size() % 2) {
            *why = "an edge is two points";
            return false;
        }
        return subset.GetIndicesAttr().Set(Tidy(element, edit.indices));
    }
    case SubsetSetFamily: {
        const UsdGeomSubset subset = Find(mesh, edit.name, why);
        if (!subset) {
            return false;
        }
        if (!edit.text.empty() && !SdfPath::IsValidIdentifier(edit.text)) {
            *why = "'" + edit.text +
                   "' is not a family name: use letters, "
                   "digits and _, not a digit first";
            return false;
        }
        return subset.GetFamilyNameAttr().Set(TfToken(edit.text));
    }
    case SubsetSetFamilyType: {
        if (!SdfPath::IsValidIdentifier(edit.name)) {
            *why = "'" + edit.name + "' is not a family name";
            return false;
        }
        TfToken type;
        for (const TfToken &known :
             {UsdGeomTokens->partition, UsdGeomTokens->nonOverlapping,
              UsdGeomTokens->unrestricted}) {
            if (known == edit.text) {
                type = known;
            }
        }
        if (type.IsEmpty()) {
            *why = "a family is partition, nonOverlapping or unrestricted";
            return false;
        }
        return UsdGeomSubset::SetFamilyType(geom, TfToken(edit.name), type);
    }
    case SubsetCopy: {
        const UsdGeomSubset subset = Find(mesh, edit.name, why);
        if (!subset || !NameFree(mesh, edit.text, why)) {
            return false;
        }
        if (!OnlyIn(subset.GetPrim(), layer)) {
            *why = edit.name + " is defined in another layer; make that the "
                               "edit target to rename it";
            return false;
        }
        const SdfPath from =
            mesh.GetStage()->GetEditTarget().MapToSpecPath(subset.GetPath());
        return SdfCopySpec(layer, from, layer,
                           from.ReplaceName(TfToken(edit.text)));
    }
    case SubsetDelete: {
        const UsdGeomSubset subset = Find(mesh, edit.name, why);
        if (!subset) {
            return false;
        }
        if (!OnlyIn(subset.GetPrim(), layer)) {
            return subset.GetPrim().SetActive(false);
        }
        const SdfPrimSpecHandle spec = layer->GetPrimAtPath(
            mesh.GetStage()->GetEditTarget().MapToSpecPath(subset.GetPath()));
        const SdfPrimSpecHandle parent =
            spec ? spec->GetNameParent() : SdfPrimSpecHandle();
        return parent && parent->RemoveNameChild(spec);
    }
    default:
        *why = "unknown subset edit";
        return false;
    }
}

} // namespace ovrig
