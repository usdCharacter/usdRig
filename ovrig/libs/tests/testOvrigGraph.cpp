// The graph library through its C ABI only: nodes, links, layout, picking.
#include "ovrig/graph.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace {

int gFailures = 0;

void
Check(bool ok, const char *what)
{
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++gFailures;
    }
}

ovrig_str_t
Str(const char *text)
{
    return ovrig_str_t{text, std::strlen(text)};
}

} // namespace

int
main()
{
    ovrig_graph_t *graph = nullptr;
    Check(ovrig_graph_create(OVRIG_ABI_VERSION + 1, &graph) ==
              OVRIG_ABI_MISMATCH,
          "create rejects a wrong ABI version");
    Check(ovrig_graph_create(OVRIG_ABI_VERSION, &graph) == OVRIG_OK && graph,
          "create succeeds");

    const ovrig_str_t in[] = {Str("in")};
    const ovrig_str_t out[] = {Str("out")};
    Check(ovrig_graph_set_node(graph, Str("/Rig/A"), Str("Joint"), nullptr, 0,
                               out, 1, 120, 40) == OVRIG_OK,
          "set node A");
    Check(ovrig_graph_set_node(graph, Str("/Rig/B"), Str("Constraint"), in, 1,
                               out, 1, 120, 40) == OVRIG_OK,
          "set node B");
    Check(ovrig_graph_set_node(graph, Str("/Rig/C"), Str("Mover"), in, 1,
                               nullptr, 0, 120, 40) == OVRIG_OK,
          "set node C");

    Check(ovrig_graph_node_count(graph) == 3, "three nodes");

    Check(ovrig_graph_add_link(graph, Str("/Rig/A"), Str("out"), Str("/Rig/B"),
                               Str("in"), false) == OVRIG_OK,
          "link A to B");
    Check(ovrig_graph_add_link(graph, Str("/Rig/B"), Str("out"), Str("/Rig/C"),
                               Str("in"), false) == OVRIG_OK,
          "link B to C");
    Check(ovrig_graph_add_link(graph, Str("/Rig/A"), Str("out"),
                               Str("/Rig/Missing"), Str("in"),
                               false) == OVRIG_NOT_FOUND,
          "link to a missing node is refused");
    Check(ovrig_graph_link_count(graph) == 2, "two links");

    Check(ovrig_graph_layout(graph) == OVRIG_OK, "layout");
    double ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    Check(ovrig_graph_position(graph, Str("/Rig/A"), &ax, &ay) == OVRIG_OK,
          "position A");
    Check(ovrig_graph_position(graph, Str("/Rig/B"), &bx, &by) == OVRIG_OK,
          "position B");
    Check(ovrig_graph_position(graph, Str("/Rig/C"), &cx, &cy) == OVRIG_OK,
          "position C");
    Check(!(ax == bx && ay == by) && !(bx == cx && by == cy),
          "layout separates the chain");

    Check(ovrig_graph_set_position(graph, Str("/Rig/A"), 1000.0, 1000.0) ==
              OVRIG_OK,
          "move A");
    ovrig_str_t hits[4];
    uint32_t hitCount = 0;
    Check(ovrig_graph_hit_test(graph, 1010.0, 1010.0, hits, 4, &hitCount) ==
              OVRIG_OK,
          "hit test");
    Check(hitCount == 1 && std::string(hits[0].data, hits[0].size) == "/Rig/A",
          "hit test finds A where it was moved");

    Check(ovrig_graph_remove_node(graph, Str("/Rig/B")) == OVRIG_OK,
          "remove B");
    Check(ovrig_graph_link_count(graph) == 0, "removing B drops its links");

    ovrig_graph_clear(graph);
    Check(ovrig_graph_node_count(graph) == 0, "clear");
    ovrig_graph_destroy(graph);

    if (gFailures == 0) {
        std::printf("testOvrigGraph: ok\n");
    }
    return gFailures == 0 ? 0 : 1;
}
