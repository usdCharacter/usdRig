#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The node graph as the live native render passes see it.

The graph exists twice: the Python ``NodeGraph`` (the nodes and links the
editor works on) and the one native ``GraphModel`` the frame ``Renderer``
owns, its mirror. The live passes -- node quads, port highlights, node text,
icons and the port hit-test -- hand a ``LiveGraph`` to the bindings. Its
``nodes`` and ``links`` are the Python graph's; its ``native`` is the
renderer's mirror, which the bindings read through the native handle
protocol (``native/nativeHandles.h``). ``syncNodesFromModels`` copies the
laid-out nodes into that mirror in place.

Until a renderer exists (before the first ``initializeGL``) the adapter
holds an empty native graph of its own, so a hit-test finds nothing instead
of failing.
"""

from pxr import Gf

try:
    from UsdNoodles.render import GraphModel
except ImportError:  # the native renderer is not built; nothing draws then
    GraphModel = None


class LiveGraph:
    """The view's graph with the renderer's mirror as its native graph."""

    def __init__(self, view):
        self._view = view
        self._standby = None

    def _graph(self):
        return getattr(self._view.session, "nodeGraph", None)

    def _renderer(self):
        resources = getattr(self._view, "_render_resources", None)
        return getattr(resources, "frame_renderer", None)

    @property
    def nodes(self):
        """The Python graph's nodes (a dict of NodeModel by id)."""
        graph = self._graph()
        return graph.nodes if graph is not None else {}

    @property
    def links(self):
        """The Python graph's links."""
        graph = self._graph()
        return graph.links if graph is not None else []

    @property
    def native(self):
        """The native ``GraphModel`` the bindings read.

        The renderer's current mirror; before the renderer has one, an
        empty graph this adapter keeps (so the returned object is always
        one its owner keeps alive, as the protocol requires).
        """
        renderer = self._renderer()
        mirror = getattr(renderer, "mirror", None)
        if mirror is not None:
            return mirror
        if self._standby is None:
            self._standby = GraphModel()
        return self._standby

    def layout_node(self, node, calc_width, atlas):
        """Lay *node* out with the Python graph's single layout producer
        (``NodeGraph._calculateNodeSize``): the paint path's pre-pass
        calls this for each live node on a content change."""
        self._graph()._calculateNodeSize(node, calc_width, atlas)

    def syncNodesFromModels(self, nodes):
        """Copy *nodes* (laid out) into the native graph, in place."""
        renderer = self._renderer()
        if renderer is not None and renderer.mirror is not None:
            renderer.sync_layout(nodes, source=self)
            return
        self.native.syncNodesFromModels(nodes)

    def syncLinksFromModels(self, links):
        """Copy *links* into the native graph, in place."""
        self.native.syncLinksFromModels(links)


def live_graph_for(view):
    """The view's ``LiveGraph``, created on first use."""
    graph = getattr(view, "liveGraph", None)
    if graph is None:
        graph = LiveGraph(view)
        try:
            view.liveGraph = graph
        except Exception:
            pass
    return graph


def populate_link(copy, record):
    """Populate every mirrored native field of the native link *copy* from
    the frame link *record*.

    The renderer's mirror build and the temporary link the link pass draws
    both copy records this way; it lives here, below both, so neither
    render module imports the other.
    """
    link_id = record.link_id
    copy.sourceNodeId = str(link_id.source_id)
    copy.sourcePort = str(link_id.source_pin)
    copy.targetNodeId = str(link_id.target_id)
    copy.targetPort = str(link_id.target_pin)
    copy.start = Gf.Vec2d(record.start[0], record.start[1])
    copy.end = Gf.Vec2d(record.end[0], record.end[1])
    copy.selected = bool(record.selected)
    copy.hovered = bool(record.hovered)
    copy.highlighted = bool(record.highlighted)
    copy.targetPropertyName = record.target_property
    copy.isDangling = bool(record.is_dangling)
    copy.danglingDirection = str(record.dangling_direction)
    copy.is_relationship_link = bool(record.is_relationship)
