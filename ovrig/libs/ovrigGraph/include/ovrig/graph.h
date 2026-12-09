/* ovrig/graph.h -- the node-graph model behind graph authoring.
 *
 * Built on the GL-free core of the noodles fork (thirdparty/noodles): the
 * node and link model, automatic layered layout and a quadtree for hit tests.
 * It knows nothing about USD; the Graph workspace fills it from the scene
 * (prims as nodes, properties as pins, connections and relationships as
 * links) and draws it through the overlay system.
 */
#ifndef OVRIG_GRAPH_H
#define OVRIG_GRAPH_H

#include "ovrig/abi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ovrig_graph ovrig_graph_t;

OVRIG_API ovrig_status_t ovrig_graph_create(uint32_t abi_version, ovrig_graph_t **out_graph);
OVRIG_API void ovrig_graph_destroy(ovrig_graph_t *graph);
OVRIG_API void ovrig_graph_clear(ovrig_graph_t *graph);

/* Adds or replaces a node. Pins are listed in authored order. */
OVRIG_API ovrig_status_t ovrig_graph_set_node(ovrig_graph_t *graph,
                                              ovrig_str_t id,
                                              ovrig_str_t type_name,
                                              const ovrig_str_t *input_pins,
                                              uint32_t input_count,
                                              const ovrig_str_t *output_pins,
                                              uint32_t output_count,
                                              float width, float height);
OVRIG_API ovrig_status_t ovrig_graph_remove_node(ovrig_graph_t *graph, ovrig_str_t id);
OVRIG_API uint32_t ovrig_graph_node_count(const ovrig_graph_t *graph);

OVRIG_API ovrig_status_t ovrig_graph_add_link(ovrig_graph_t *graph,
                                              ovrig_str_t source_node, ovrig_str_t source_pin,
                                              ovrig_str_t target_node, ovrig_str_t target_pin,
                                              bool relationship);
OVRIG_API uint32_t ovrig_graph_link_count(const ovrig_graph_t *graph);

/* Places every node with the layered layout (sources left, sinks right). */
OVRIG_API ovrig_status_t ovrig_graph_layout(ovrig_graph_t *graph);

OVRIG_API ovrig_status_t ovrig_graph_set_position(ovrig_graph_t *graph, ovrig_str_t id,
                                                  double x, double y);
OVRIG_API ovrig_status_t ovrig_graph_position(const ovrig_graph_t *graph, ovrig_str_t id,
                                              double *out_x, double *out_y);

/* Nodes under a point in graph space, topmost first. Ids stay valid until
 * the graph changes. Returns the total hit count in *out_count even when it
 * exceeds capacity. */
OVRIG_API ovrig_status_t ovrig_graph_hit_test(ovrig_graph_t *graph, double x, double y,
                                              ovrig_str_t *out_ids, uint32_t capacity,
                                              uint32_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_GRAPH_H */
