// ovrig/graph.h over the noodles core: GraphModel holds nodes and links,
// layoutGraph places them, and a Quadtree answers hit tests.
#include "ovrig/graph.h"

#include "core/GraphLayout.h"
#include "core/NodeData.h"
#include "spatial/SpatialIndex.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

struct ovrig_graph {
    noodles::GraphModel model;
    // Rebuilt lazily after any change that moves or adds a node.
    bool spatialDirty = true;
    noodles::Quadtree spatial;
    std::vector<std::string> hitIds;
};

namespace {

std::string
ToString(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

std::vector<std::string>
ToStrings(const ovrig_str_t *texts, uint32_t count)
{
    std::vector<std::string> out;
    out.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        out.push_back(ToString(texts[i]));
    }
    return out;
}

void
RebuildSpatial(ovrig_graph &graph)
{
    if (!graph.spatialDirty) {
        return;
    }
    std::vector<noodles::SpatialItem> items;
    items.reserve(graph.model.nodes.size());
    noodles::Range2d all;
    for (const auto &entry : graph.model.nodes) {
        const noodles::NodeData &node = entry.second;
        const noodles::Vec2d lo(node.position[0], node.position[1]);
        const noodles::Vec2d hi(node.position[0] + node.size[0],
                                node.position[1] + node.size[1]);
        const noodles::Range2d bounds(lo, hi);
        items.emplace_back(noodles::SpatialItemType::Node, entry.first, bounds);
        all = noodles::Range2d::GetUnion(all, bounds);
    }
    graph.spatial = noodles::Quadtree(all);
    graph.spatial.Rebuild(items);
    graph.spatialDirty = false;
}

} // namespace

extern "C" {

ovrig_status_t
ovrig_graph_create(uint32_t abi_version, ovrig_graph_t **out_graph)
{
    if (!out_graph) {
        return OVRIG_INVALID_ARGUMENT;
    }
    *out_graph = nullptr;
    if (abi_version != OVRIG_ABI_VERSION) {
        return OVRIG_ABI_MISMATCH;
    }
    auto graph = std::make_unique<ovrig_graph>();
    // Ownership passes to the caller until ovrig_graph_destroy.
    *out_graph = graph.release();
    return OVRIG_OK;
}

void
ovrig_graph_destroy(ovrig_graph_t *graph)
{
    std::unique_ptr<ovrig_graph> owned(graph);
}

void
ovrig_graph_clear(ovrig_graph_t *graph)
{
    if (graph) {
        graph->model.clear();
        graph->spatialDirty = true;
    }
}

ovrig_status_t
ovrig_graph_set_node(ovrig_graph_t *graph, ovrig_str_t id,
                     ovrig_str_t type_name, const ovrig_str_t *input_pins,
                     uint32_t input_count, const ovrig_str_t *output_pins,
                     uint32_t output_count, float width, float height)
{
    if (!graph || !id.data || id.size == 0 || (input_count && !input_pins) ||
        (output_count && !output_pins) || width <= 0.0f || height <= 0.0f) {
        return OVRIG_INVALID_ARGUMENT;
    }
    const std::string key = ToString(id);
    noodles::NodeData &node = graph->model.nodes[key];
    node.id = key;
    node.name = key;
    node.type = ToString(type_name);
    node.inputPins = ToStrings(input_pins, input_count);
    node.outputPins = ToStrings(output_pins, output_count);
    node.originalInputPins = node.inputPins;
    node.originalOutputPins = node.outputPins;
    node.size = noodles::Vec2d(width, height);
    graph->model.markLinksChanged();
    graph->spatialDirty = true;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_graph_remove_node(ovrig_graph_t *graph, ovrig_str_t id)
{
    if (!graph) {
        return OVRIG_INVALID_ARGUMENT;
    }
    const std::string key = ToString(id);
    if (graph->model.nodes.erase(key) == 0) {
        return OVRIG_NOT_FOUND;
    }
    auto &links = graph->model.links;
    links.erase(std::remove_if(links.begin(), links.end(),
                               [&](const noodles::LinkData &link) {
                                   return link.sourceNodeId == key ||
                                          link.targetNodeId == key;
                               }),
                links.end());
    graph->model.markLinksChanged();
    graph->spatialDirty = true;
    return OVRIG_OK;
}

uint32_t
ovrig_graph_node_count(const ovrig_graph_t *graph)
{
    return graph ? static_cast<uint32_t>(graph->model.nodes.size()) : 0u;
}

ovrig_status_t
ovrig_graph_add_link(ovrig_graph_t *graph, ovrig_str_t source_node,
                     ovrig_str_t source_pin, ovrig_str_t target_node,
                     ovrig_str_t target_pin, bool relationship)
{
    if (!graph) {
        return OVRIG_INVALID_ARGUMENT;
    }
    noodles::LinkData link;
    link.sourceNodeId = ToString(source_node);
    link.sourcePort = ToString(source_pin);
    link.targetNodeId = ToString(target_node);
    link.targetPort = ToString(target_pin);
    link.isRelationship = relationship;
    if (!graph->model.nodes.count(link.sourceNodeId) ||
        !graph->model.nodes.count(link.targetNodeId)) {
        return OVRIG_NOT_FOUND;
    }
    graph->model.links.push_back(std::move(link));
    graph->model.markLinksChanged();
    return OVRIG_OK;
}

uint32_t
ovrig_graph_link_count(const ovrig_graph_t *graph)
{
    return graph ? static_cast<uint32_t>(graph->model.links.size()) : 0u;
}

ovrig_status_t
ovrig_graph_layout(ovrig_graph_t *graph)
{
    if (!graph) {
        return OVRIG_INVALID_ARGUMENT;
    }
    graph->model.buildConnectionCache();
    noodles::layoutGraph(graph->model);
    graph->spatialDirty = true;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_graph_set_position(ovrig_graph_t *graph, ovrig_str_t id, double x,
                         double y)
{
    if (!graph) {
        return OVRIG_INVALID_ARGUMENT;
    }
    const auto it = graph->model.nodes.find(ToString(id));
    if (it == graph->model.nodes.end()) {
        return OVRIG_NOT_FOUND;
    }
    it->second.position = noodles::Vec2d(x, y);
    graph->spatialDirty = true;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_graph_position(const ovrig_graph_t *graph, ovrig_str_t id, double *out_x,
                     double *out_y)
{
    if (!graph || !out_x || !out_y) {
        return OVRIG_INVALID_ARGUMENT;
    }
    const auto it = graph->model.nodes.find(ToString(id));
    if (it == graph->model.nodes.end()) {
        return OVRIG_NOT_FOUND;
    }
    *out_x = it->second.position[0];
    *out_y = it->second.position[1];
    return OVRIG_OK;
}

ovrig_status_t
ovrig_graph_hit_test(ovrig_graph_t *graph, double x, double y,
                     ovrig_str_t *out_ids, uint32_t capacity,
                     uint32_t *out_count)
{
    if (!graph || !out_count || (capacity && !out_ids)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    RebuildSpatial(*graph);
    graph->hitIds.clear();
    for (const noodles::SpatialItem &item :
         graph->spatial.QueryPoint(noodles::Vec2d(x, y))) {
        if (item.itemType == noodles::SpatialItemType::Node) {
            graph->hitIds.push_back(item.itemId);
        }
    }
    // Topmost first: higher zOrder draws later.
    std::stable_sort(graph->hitIds.begin(), graph->hitIds.end(),
                     [&](const std::string &a, const std::string &b) {
                         return graph->model.nodes.at(a).zOrder >
                                graph->model.nodes.at(b).zOrder;
                     });
    *out_count = static_cast<uint32_t>(graph->hitIds.size());
    for (uint32_t i = 0; i < capacity && i < *out_count; ++i) {
        out_ids[i] =
            ovrig_str_t{graph->hitIds[i].data(), graph->hitIds[i].size()};
    }
    return OVRIG_OK;
}

} // extern "C"
