#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The graph handlers and the table that binds them to a session.

Each handler module holds functions that, for the most part, take the
editor session as their first argument (the layer checker's R17 counts
them and the private session names they reach, and both counts may only
fall; a helper that needs no session, such as a pure geometry or
row-layout function, takes only what it reads and is bound as a
``staticmethod``): ``stage`` (stage lifecycle, population and reconcile),
``editing`` (undo, save, delete, create, rename, connections, values),
``selection`` (node and link selection, the prim-tree mirror), ``graph``
(links, placement, value-row layout), ``link_records`` (serialised
connection records, authoring-layer lookup) and ``interaction`` (picking,
gestures, navigation, animation).

``SessionHandlers`` binds them under the names the session has always
spelled them by; the api layer's ``EditorSession`` derives from it. The
underscored factory members (``_makeEditor``, ``_makeStageSync``, ...)
are what the session's constructor and host hooks call, so the api layer
never reaches into this package.
"""

from UsdNoodles.model import intents as _intents

from ....pinUtils import is_relationship_pin

from . import editing as _editing
from . import graph as _graph
from . import interaction as _interaction
from . import link_records as _link_records
from . import selection as _selection
from . import stage as _stage

__all__ = [
    "SessionHandlers",
    "api_schema_hotbox_items",
    "close_stage_lifecycle",
    "delete_selection",
    "gesture_begin_marquee",
    "gesture_begin_node_drag",
    "gesture_finish_marquee",
    "gesture_finish_node_drag",
    "gesture_pan",
    "gesture_update_marquee",
    "gesture_update_node_drag",
    "gesture_zoom",
    "is_relationship_pin",
    "persist_title_fold",
]


def _makeCommandRegistry(session):
    registry = _intents.CommandRegistry()
    for intent_type, method in (
        (_intents.SelectAll, "selectAll"),
        (_intents.ClearSelection, "_clearSelectionAndSync"),
        (_intents.FinishNodeDrag, "_finalizeNodeDrag"),
        (_intents.AutoLayout, "_autoLayoutNodes"),
        (_intents.SaveStage, "_saveStage"),
        (_intents.Undo, "_performUndo"),
        (_intents.Redo, "_performRedo"),
        (_intents.DeleteSelection, "_deleteAllSelected"),
    ):
        registry.register(intent_type, lambda _, method=method: getattr(session, method)())
    registry.register(
        _intents.Navigate,
        lambda request: getattr(session, {
            "backward": "navigateBackward",
            "forward": "navigateForward",
        }[request.direction])(),
    )
    registry.register(
        _intents.BeginNodeDrag,
        lambda request: _interaction.begin_node_drag(
            session, request.node_id, request.toggle
        ),
    )
    registry.register(
        _intents.UpdateNodeDrag,
        lambda request: _interaction.move_dragged_nodes(
            session, request.dx, request.dy
        ),
    )
    registry.register(
        _intents.BeginMarquee,
        lambda request: _interaction.begin_marquee(
            session, request.origin, request.mode
        ),
    )
    registry.register(
        _intents.UpdateMarquee,
        lambda request: _interaction.update_marquee(session, request.current),
    )
    registry.register(
        _intents.FinishMarquee,
        lambda request: _interaction.finish_marquee(session),
    )
    registry.register(
        _intents.Pan,
        lambda request: _interaction.pan_viewport(session, request.dx, request.dy),
    )
    registry.register(
        _intents.Zoom,
        lambda request: _interaction.zoom_viewport(
            session, request.focus, request.zoom
        ),
    )

    return registry


class SessionHandlers:
    """The graph handlers, bound under the session's method names."""

    _makeCommandRegistry = _makeCommandRegistry

    # Factories and lookups the session's constructor and host hooks use.
    def _makeEditor(self, registry):
        return _editing.editor_for_view(self, registry)

    def _makePrimTreeAdapter(self):
        return _selection.make_prim_tree_adapter(self)

    def _makeStageSync(self):
        return _stage._makeStageSync(self)

    def _emptySelection(self):
        return _selection.empty_selection(self)

    def _selectionSinkPort(self):
        return _selection.selection_sink(self)

    def _selectNodeId(self, node_id):
        return _selection.select_node(self, node_id)

    _frameOf = staticmethod(_stage._frameOf)

    # Selection, read through the view model (GraphEditorViewModel).
    @property
    def _selectedNodes(self):
        return self.viewModel.selected_node_ids()

    @property
    def _selectedLinks(self):
        return self.viewModel.selected_link_indices(self.links)

    _syncingSelection = property(_selection.syncing_selection)

    # Stage lifecycle, population and reconcile (stage.py).
    _onStageReplaced = _stage._onStageReplaced
    _prepareGraphSwitch = _stage.prepareGraphSwitch
    _resetUnboundGraph = _stage.resetUnboundGraph
    _graphScopeParentPath = staticmethod(_stage.graphScopeParentPath)
    _validateNodesAgainstStage = _stage.validateNodesAgainstStage
    _adoptPrimsNewToScope = _stage.adoptPrimsNewToScope
    _adoptRenamedPrim = _stage.adoptRenamedPrim
    _remapMovedNodes = _stage.remapMovedNodes
    _handleUsdChanges = _stage.handleUsdChanges
    loadStage = _stage.loadStage
    _populateStage = _stage.populateStage
    _valueRowOnlyChange = staticmethod(_stage._valueRowOnlyChange)
    _isPinPropertyChange = staticmethod(_stage._isPinPropertyChange)
    _reloadLinksFromUSD = _stage._reloadLinksFromUSD
    _reloadCurrentGraph = _stage._reloadCurrentGraph

    # Editing: undo, save, delete, create, rename, connections, values
    # (handlers/editing.py).
    _initUndoTracking = _editing._initUndoTracking
    _performUndo = _editing._performUndo
    _performRedo = _editing._performRedo
    _persistNodePositions = _editing._persistNodePositions
    _saveLayerAsSpelled = staticmethod(_editing._saveLayerAsSpelled)
    _saveStage = _editing._saveStage
    _deleteAllSelected = _editing._deleteAllSelected
    deleteSelectedNodes = _editing.deleteSelectedNodes
    _createNodeFromHotbox = _editing._createNodeFromHotbox
    _resolveParentPath = _editing._resolveParentPath
    _beginRename = _editing._beginRename
    _cancelRename = _editing._cancelRename
    _commitRename = _editing._commitRename
    _autoLayoutNodes = _editing.auto_layout_nodes
    _finishConnectionReplacement = _editing._finishConnectionReplacement
    _createConnection = _editing._createConnection
    _deleteConnection = _editing._deleteConnection
    _applyApiSchemaFromHotbox = _editing._applyApiSchemaFromHotbox
    _showApiSchemaResult = _editing._showApiSchemaResult
    _writeValueComponents = _editing._writeValueComponents
    _updateMung = _editing._updateMung
    _finishMung = _editing._finishMung
    _cancelMung = _editing._cancelMung
    _toggleBoolValue = _editing._toggleBoolValue
    _beginValueEdit = _editing._beginValueEdit
    _cancelValueEdit = _editing._cancelValueEdit
    _commitValueEdit = _editing._commitValueEdit
    _advanceValueEdit = _editing._advanceValueEdit
    _commitTokenPopup = _editing._commitTokenPopup

    # Selection, link selection and the prim-tree mirror
    # (handlers/selection.py).
    linkSelectionMode = property(
        _selection.get_link_selection_mode, _selection.set_link_selection_mode
    )
    _updateLinkSelectionFromNodes = _selection._updateLinkSelectionFromNodes
    _selectLink = _selection._selectLink
    _toggleLinkSelection = _selection._toggleLinkSelection
    _syncLinkSelectionToPrimtree = _selection._syncLinkSelectionToPrimtree
    clearLinkSelection = _selection.clearLinkSelection
    _getFirstSelectedLink = _selection._getFirstSelectedLink
    _selectFirstLinkInDirection = _selection._selectFirstLinkInDirection
    _getFirstSelectedNode = _selection._getFirstSelectedNode
    selectLinkByPinIndex = _selection.selectLinkByPinIndex
    _onPropSelectionChanged = _selection._onPropSelectionChanged
    _onPrimSelectionChanged = _selection._onPrimSelectionChanged
    _syncSelectionToPrimtree = _selection._syncSelectionToPrimtree
    _frameInPrimTree = _selection._frameInPrimTree
    _setLinkSelectionMode = _selection._setLinkSelectionMode
    _toggleFrameInPrimTree = _selection._toggleFrameInPrimTree
    _clearSelectionAndSync = _selection._clearSelectionAndSync
    _selectNodesInMarquee = _selection._selectNodesInMarquee
    _selectLinksInMarquee = _selection._selectLinksInMarquee
    _updateMarqueeSelection = _selection._updateMarqueeSelection
    selectAll = _selection.selectAll
    clearSelection = _selection.clearSelection
    addNodesFromPrimTreeSelection = _selection.addNodesFromPrimTreeSelection
    removeSelectedNodes = _selection.removeSelectedNodes
    _resolveSelectedPrims = _selection._resolveSelectedPrims
    _resolveSelectedParentPrim = _selection._resolveSelectedParentPrim

    # Graph, links, placement and value-row layout (handlers/graph.py).
    _addBackReferenceDanglingLinks = _graph.add_back_reference_dangling_links
    _addLinkToGraph = _graph.add_link_to_graph
    _addNewNodeFast = _graph.add_new_node_fast
    _addNodeFromDanglingLink = _graph.add_node_from_dangling_link
    _addNodesFromDanglingLink = _graph.add_nodes_from_dangling_link
    _addPrimAsNode = _graph.add_prim_as_node
    _classifyRelationshipLinkFromUsd = staticmethod(_graph.classify_relationship_link_from_usd)
    _collectSiblingDanglingLinks = _graph.collect_sibling_dangling_links
    _computeLinkBounds = staticmethod(_graph.compute_link_bounds)
    _findLinkToInput = _graph.find_link_to_input
    _findPinIndex = staticmethod(_graph.find_pin_index)
    _getLinkEndpointPosition = _graph.get_link_endpoint_position
    _getLinksForNodeDirection = _graph.get_links_for_node_direction
    _getLinksForNodeFlat = _graph.get_links_for_node_flat
    _hasExactLink = _graph.has_exact_link
    _invalidateBackReferenceLinkDataCache = _graph.invalidate_back_reference_link_data_cache
    _makeLinkFromUsdData = staticmethod(_graph.make_link_from_usd_data)
    _populateNodeLinksFromPrim = _graph.populate_node_links_from_prim
    _processNodeLinks = _graph.process_node_links
    _rebuildLinks = _graph.rebuild_links
    _reconcileMovedNodes = _graph.reconcile_moved_nodes
    _removeLinkFromGraph = _graph.remove_link_from_graph
    _resolveLinkDisplayPinName = _graph.resolve_link_display_pin_name
    _resolvePortPropertyName = staticmethod(_graph.resolve_port_property_name)
    _setupDanglingLinkEndpoint = _graph.setup_dangling_link_endpoint
    _setupLinkEndpoints = _graph.setup_link_endpoints
    _surfaceConnectionEndpointPins = _graph.surface_connection_endpoint_pins
    _syncLinksIfNeeded = _graph.sync_links_if_needed
    _updateLinksForMovedNodes = _graph.update_links_for_moved_nodes
    _updateNodeLinkEndpoints = _graph.update_node_link_endpoints
    _applyMovedNodeDerivedState = _graph.apply_moved_node_derived_state
    _batchExtents = _graph.batch_extents
    _getNodeTopCenterPosition = staticmethod(
        _graph.get_node_top_center_position
    )
    _getPortPosition = _graph.get_port_position
    _getPropertyOutputSide = staticmethod(_graph.get_property_output_side)
    _getRelationshipRowEndpointPosition = (
        _graph.get_relationship_row_endpoint_position
    )
    _getVisiblePortPosition = _graph.get_visible_port_position
    _gridPlaceNodes = _graph.grid_place_nodes
    _mirrorPortPosition = staticmethod(_graph.mirror_port_position)
    _nodeHasAuthoredPosition = staticmethod(_graph.node_has_authored_position)
    _nodeHasVisiblePort = staticmethod(_graph.node_has_visible_port)
    _placeAddedNodes = _graph.place_added_nodes
    _positionNodeInViewport = _graph.position_node_in_viewport
    _pushBelowOccupied = _graph.push_below_occupied
    _updateNodeSpatialBounds = _graph.update_node_spatial_bounds
    getConnectedNodes = _graph.get_connected_nodes
    _asWorldXY = staticmethod(_graph.as_world_xy)
    _editableValueCells = _graph.editable_value_cells
    _findValueRow = _graph.find_value_row
    _valueAxisWidth = _graph.value_axis_width
    _valueCellRectFor = _graph.value_cell_rect_for
    _valueDigitAdvance = _graph.value_digit_advance
    _valueFittedTexts = _graph.value_fitted_texts
    _valueFontSize = _graph.value_font_size
    _valueRowGeometry = _graph.value_row_geometry
    _valueRowLayout = staticmethod(_graph.value_row_layout)
    _valueStateColors = staticmethod(_graph.value_state_colors)
    _valueTextWidth = _graph.value_text_width

    # Connection records and authoring-layer lookup (handlers/link_records.py).
    _collectSelectedLinkData = _link_records._collectSelectedLinkData
    _collectIncidentLinkKeys = _link_records._collectIncidentLinkKeys
    _makeSerializedLinkRecord = staticmethod(_link_records._makeSerializedLinkRecord)
    _deserializeLinkRecord = staticmethod(_link_records._deserializeLinkRecord)
    _linkMatchesRecord = staticmethod(_link_records._linkMatchesRecord)
    _expandSdfListOpItems = staticmethod(_link_records._expandSdfListOpItems)
    _buildAttrSearchPaths = staticmethod(_link_records._buildAttrSearchPaths)
    _buildRelSearchEntries = staticmethod(_link_records._buildRelSearchEntries)
    _layerAuthorsAttrConnection = staticmethod(_link_records._layerAuthorsAttrConnection)
    _layerAuthorsRelTarget = staticmethod(_link_records._layerAuthorsRelTarget)
    _findConnectionAuthoringLayer = _link_records._findConnectionAuthoringLayer
    def _findLibraryForPrim(self, prim):
        return _link_records.find_library_for_prim(self._nodeLibraries, prim)

    # Picking, gestures, navigation and animation (handlers/interaction.py).
    _getNodeIdAtWorldPos = _interaction._getNodeIdAtWorldPos
    _getPropertyAtPoint = _interaction._getPropertyAtPoint
    _findPropertyRowHover = _interaction._findPropertyRowHover
    _findRelationshipRowHover = _interaction._findRelationshipRowHover
    _relationshipDragRowHover = _interaction._relationshipDragRowHover
    _getRowHitMetrics = staticmethod(_interaction._getRowHitMetrics)
    _valueCellAtPoint = _interaction._valueCellAtPoint
    _findRowEdgeDragStart = _interaction._findRowEdgeDragStart
    _rowEdgePinCandidates = staticmethod(_interaction._rowEdgePinCandidates)
    _pinAtRowEdge = _interaction._pinAtRowEdge
    _findArrowheadUnderCursor = _interaction._findArrowheadUnderCursor
    _findDanglingIndicatorUnderCursor = _interaction._findDanglingIndicatorUnderCursor
    _findDanglingLinkAtPort = _interaction._findDanglingLinkAtPort
    _updateHoveredPort = _interaction._updateHoveredPort
    _setHoveredPort = _interaction._setHoveredPort
    _updateNodeUnderCursor = _interaction._updateNodeUnderCursor
    _centerOnNode = _interaction._centerOnNode
    _setZoom = _interaction._setZoom
    _zoomAroundPoint = _interaction._zoomAroundPoint
    navigateBackward = _interaction.navigateBackward
    navigateForward = _interaction.navigateForward
    _jumpToSourceNode = _interaction._jumpToSourceNode
    _jumpToTargetNode = _interaction._jumpToTargetNode
    _jumpToSourceNodeInternal = _interaction._jumpToSourceNodeInternal
    _jumpToTargetNodeInternal = _interaction._jumpToTargetNodeInternal
    _navigateAlongRelationshipLink = _interaction._navigateAlongRelationshipLink
    _clearValueInteractionState = _interaction._clearValueInteractionState
    _updateAnimator = _interaction._updateAnimator
    _updatePanAnimation = _interaction._updatePanAnimation
    _updateKeyboardState = _interaction._updateKeyboardState
    _finalizeNodeDrag = _interaction._finalizeNodeDrag
    _startLinkDrag = _interaction._startLinkDrag
    _snapLinkDragToPort = _interaction._snapLinkDragToPort
    _updateLinkDrag = _interaction._updateLinkDrag
    _completeLinkDrag = _interaction._completeLinkDrag
    _startLinkReconnect = _interaction._startLinkReconnect
    _clearReconnectState = _interaction._clearReconnectState
    _cancelLinkReconnect = _interaction._cancelLinkReconnect
    _finishReconnectDisconnect = _interaction._finishReconnectDisconnect


# What the canvas asks of the handlers. Each takes the session (or a
# stand-in holding the same names) so the view reaches no model intent and
# no handler module directly.


def gesture_begin_node_drag(session, node_id, toggle):
    """Start dragging *node_id* (``toggle`` adds it to the selection)."""
    _interaction._dispatch_gesture(
        session,
        _intents.BeginNodeDrag(node_id, toggle),
        lambda: _interaction.begin_node_drag(session, node_id, toggle),
    )


def gesture_update_node_drag(session, dx, dy):
    """Move the dragged nodes by a world-space delta."""
    _interaction._dispatch_gesture(
        session,
        _intents.UpdateNodeDrag(dx, dy),
        lambda: _interaction.move_dragged_nodes(session, dx, dy),
    )


def gesture_finish_node_drag(session):
    """Commit the node drag."""
    _interaction._dispatch_gesture(
        session, _intents.FinishNodeDrag(), lambda: session._finalizeNodeDrag()
    )


def gesture_begin_marquee(session, origin, mode):
    """Start a marquee at the world point *origin* in selection *mode*."""
    _interaction._dispatch_gesture(
        session,
        _intents.BeginMarquee(origin, mode),
        lambda: _interaction.begin_marquee(session, origin, mode),
    )


def gesture_update_marquee(session, current):
    """Drag the marquee's free corner to the world point *current*."""
    _interaction._dispatch_gesture(
        session,
        _intents.UpdateMarquee(current),
        lambda: _interaction.update_marquee(session, current),
    )


def gesture_finish_marquee(session):
    """Commit the marquee selection."""
    _interaction._dispatch_gesture(
        session, _intents.FinishMarquee(), lambda: _interaction.finish_marquee(session)
    )


def gesture_pan(session, dx, dy):
    """Pan the camera by a world-space delta."""
    _interaction._dispatch_gesture(
        session,
        _intents.Pan(dx, dy),
        lambda: _interaction.pan_viewport(session, dx, dy),
    )


def gesture_zoom(session, focus, zoom):
    """Zoom the camera to *zoom* about the screen point *focus*."""
    _interaction._dispatch_gesture(
        session,
        _intents.Zoom(focus, zoom),
        lambda: _interaction.zoom_viewport(session, focus, zoom),
    )


def delete_selection(session):
    """Delete the selected nodes and links through the command registry.

    The one dispatch point for a session's delete: ``DeleteSelection`` is
    registered (``_makeCommandRegistry``) to ``_deleteAllSelected``, which
    expands it into one ``Delete`` (``editing._delete_selection``: the
    selected nodes, the selected links and the links incident to the
    nodes) and runs it on the session's ``Editor``. The Editor runs its own
    intents without the shared registry, so the ``Delete`` is never
    re-dispatched. A session always has its registry (``__init__`` makes
    it), so there is no second, registry-less path.
    """
    session._commandRegistry.dispatch(_intents.DeleteSelection())


def persist_title_fold(session, node):
    """Write *node*'s folded title state back to its prim."""
    _editing.persist_title_fold(session, node)


def close_stage_lifecycle(session):
    """Close the session's stage lifecycle (its notices and journal)."""
    _stage.closeStageLifecycle(session)


def api_schema_hotbox_items():
    """The applicable API schemas as creation-hotbox entries.

    Each entry's display name carries a "*api" marker the list filters on
    (no prim type contains "*"), and its "identifier" is what ApplyAPI
    receives. get_api_schemas() returns them sorted by plugin, which the
    list widget's group headers require.
    """
    from ....apiSchemas import API_SCHEMA_KIND, get_api_schemas

    return [
        {
            "name": f"{schema.identifier} *api",
            "family": f"API Schemas: {schema.plugin}",
            "identifier": schema.identifier,
            "library": None,
            "kind": API_SCHEMA_KIND,
        }
        for schema in get_api_schemas()
    ]
