#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

from pxr import Tf

from UsdNoodles.model import append_collected_links, populate_stage

from .models import NodeModel
from .nodeGraph import createNodeRenderer, NodeGraph

# The link collector moved to the model (UsdNoodles.model); kept under its
# old name for the tests that call it from here.
_append_collected_links = append_collected_links


class NodeGraphStage(NodeGraph):
    """Loads all supported node prims from the root of a USD stage.

    It traverses the stage's root children and creates a node for each prim
    a node library handles, then adds the prims whose schema declares them
    graph nodes at any depth, with the prims they target. The scan is the
    model's ``populate_stage``, which returns the inserts as graph deltas;
    ``load`` applies them and adds the backdrops.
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

        validTypes = {"Shader"}

        def makeNode(prim, stage):
            if nodeFactory:
                # Let the node factory (which queries all registered
                # libraries) decide whether this prim is supported. Fall
                # through to the hardcoded type check only when no factory
                # is available; a prim no library handles is skipped
                # silently.
                return nodeFactory.create_node_from_prim(prim, stage)
            if prim.GetTypeName() in validTypes:
                return NodeModel(
                    stage=stage,
                    primPath=prim.GetPath(),
                    renderer=createNodeRenderer(),
                )
            return None

        def sizeNode(node):
            self._calculateNodeSize(node, calculateTextWidth, fontMetrics)

        # Population reads the stage and returns the inserts; the graph
        # applies them: the root children, then the schema-declared prims.
        rootChildren, declared = populate_stage(
            stage, makeNode, sizeNode, shown=self.nodes.keys()
        )
        for delta in (rootChildren, declared):
            for op in delta.ops:
                self.nodes[op.node_id] = op.node
        declaredNodeCount = len(declared.ops)

        # Load Backdrop prims as group stickers
        pseudoRoot = stage.GetPseudoRoot()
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
