#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

from UsdNoodles.core import LinkData
from pxr import Tf

from .models import NodeModel
from .nodeGraph import createNodeRenderer, NodeGraph
from .pinUtils import collect_links_for_prim
from .schemaGraphHints import declared_graph_prims


def _append_collected_links(node, prim):
    for link_data in collect_links_for_prim(prim):
        link = LinkData()
        link.sourceNodeId = link_data["sourceNodeId"]
        link.sourcePort = link_data["sourcePinName"]
        link.targetNodeId = link_data["targetNodeId"]
        link.targetPort = link_data["targetPinName"]
        link.is_input_link = bool(link_data["is_input_link"])
        link.propertyOwnerNodeId = str(link_data.get("propertyOwnerNodeId", ""))
        link.propertyName = str(link_data.get("propertyName", ""))
        link.is_relationship_link = bool(link_data.get("is_relationship_link", False))
        link.sourcePropertyName = str(link_data.get("sourcePropertyName", ""))
        link.targetPropertyName = str(link_data.get("targetPropertyName", ""))
        if link.is_input_link:
            node.inputLinks.append(link)
        else:
            node.outputLinks.append(link)


class NodeGraphStage(NodeGraph):
    """Loads all supported node prims from the root of a USD stage.

    It traverses the stage's root children and creates a node for each prim
    a node library handles, then adds the prims whose schema declares them
    graph nodes at any depth, with the prims they target (see
    ``_addDeclaredPrims``).
    """

    def load(
        self,
        stage,
        calculateTextWidth,
        fontMetrics,
        nodeFactory=None,
    ):
        self.clear()
        self._stage = stage
        self.syncSelectionToPrimTree = True

        pseudoRoot = stage.GetPseudoRoot()
        validTypes = {"Shader"}

        for child in pseudoRoot.GetChildren():
            if not child.IsActive():
                continue
            self._addStagePrim(
                child, stage, calculateTextWidth, fontMetrics, nodeFactory, validTypes
            )

        declaredNodeCount = self._addDeclaredPrims(
            stage, calculateTextWidth, fontMetrics, nodeFactory, validTypes
        )

        # Load Backdrop prims as group stickers
        for child in pseudoRoot.GetChildren():
            if child.GetTypeName() == "Backdrop":
                from .widgets.groupSticker import GroupSticker

                sticker = GroupSticker.from_prim(child)
                self.stickers.append(sticker)

        self.linksChanged = True

        Tf.Status(
            f"Loaded {len(self.nodes)} nodes and "
            f"{len(self.stickers)} backdrops from stage root"
            + (
                f" ({declaredNodeCount} of them schema-declared)"
                if declaredNodeCount
                else ""
            )
        )

    def _addStagePrim(
        self, prim, stage, calculateTextWidth, fontMetrics, nodeFactory, validTypes
    ):
        """Build one node for *prim* and register it. True when it was added."""
        if str(prim.GetPath()) in self.nodes:
            return False

        if nodeFactory:
            # Let the node factory (which queries all registered
            # libraries) decide whether this prim is supported.
            # Fall through to the hardcoded type check only when
            # no factory is available.
            node = nodeFactory.create_node_from_prim(prim, stage)
            if not node:
                # Not handled by any library — skip silently
                return False
        elif prim.GetTypeName() in validTypes:
            node = NodeModel(
                stage=stage, primPath=prim.GetPath(), renderer=createNodeRenderer()
            )
        else:
            return False

        _ = node.name
        _ = node.type
        _ = node.schemaTypeName
        _ = node.position
        _ = node.inputPins
        _ = node.outputPins
        _ = node.inputPinTypes
        _ = node.outputPinTypes

        _append_collected_links(node, prim)

        self._calculateNodeSize(node, calculateTextWidth, fontMetrics)
        self.nodes[node.id] = node
        return True

    def _addDeclaredPrims(
        self, stage, calculateTextWidth, fontMetrics, nodeFactory, validTypes
    ):
        """Add every prim whose schema says it is a graph node, at any depth.

        The root-children scan above cannot reach nested prims. A schema
        that wants its prims in the graph wherever they sit says so with
        ``nodeGraphNode`` in its plugInfo; their relationship targets come
        in too, one hop, so the links those nodes draw land on nodes.
        """
        added = 0
        for prim in declared_graph_prims(stage):
            if self._addStagePrim(
                prim,
                stage,
                calculateTextWidth,
                fontMetrics,
                nodeFactory,
                validTypes,
            ):
                added += 1
        return added
