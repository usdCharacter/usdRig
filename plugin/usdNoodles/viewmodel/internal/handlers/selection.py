#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Canonical graph selection and the bridge to the host's selection.

The host's own selection (usdview's prim tree) is reached only through the
SelectionSink port the host installs on the view (host/usdview
UsdviewSelection); none is installed when no host is attached.
"""

from pxr import Gf, Tf
from UsdNoodles.core import LinkSelectionMode

from ....pinUtils import direction_hint_candidate_names, split_direction_hint
from ....schemaGraphHints import group_members, is_graph_group
from UsdNoodles.model import intents as _intents
from UsdNoodles.model import LinkKey
from UsdNoodles.model import node_ops as _node_ops
from ..profiling import ProfileSection


class PrimTreeAdapter:
    """Synchronize path sets without accepting synchronous echo signals."""

    def __init__(self, read_paths, write_paths, selection, *, enabled=lambda: True):
        self.read_paths = read_paths
        self.write_paths = write_paths
        self.selection = selection
        self.enabled = enabled
        self._depth = 0

    @property
    def syncing(self):
        return self._depth > 0

    def from_tree(self, *, read=None, current=None, apply=None):
        if self.syncing or not self.enabled():
            return False
        self._depth += 1
        try:
            paths = set((read or self.read_paths)())
            if paths == (current() if current else self.selection.node_ids):
                return False
            if apply:
                apply(paths)
            else:
                self.selection.update('replace', paths, self.selection.link_keys)
            return True
        finally:
            self._depth -= 1

    def to_tree(self, *, read=None, paths=None, write=None):
        if self.syncing or not self.enabled():
            return False
        self._depth += 1
        try:
            desired = set(self.selection.node_ids if paths is None else paths())
            if desired == set((read or self.read_paths)()):
                return False
            (write or self.write_paths)(desired)
            return True
        finally:
            self._depth -= 1


def selected_node_ids(session):
    return session._selection.node_ids


def syncing_selection(session):
    return session._primTreeAdapter.syncing


def selected_link_indices(session):
    keys = session._selection.link_keys
    return {i for i, link in enumerate(session.links) if LinkKey.from_link(link) in keys} if keys else set()


def project_nodes(session):
    for node_id, node in session.nodes.items():
        _node_ops.set_selected(node, node_id in session._selectedNodes)


def project_links(session):
    indices = session._selectedLinks
    for i, link in enumerate(session.links):
        link.selected = i in indices
    session._linksNeedSync = True


def select_node(session, node_id, *, toggle=False):
    selected = session._selectedNodes  # Also supports legacy duck-typed views.
    if toggle and node_id in selected:
        selected.discard(node_id)
    else:
        selected.add(node_id)
    session.nodes[node_id].selected = node_id in selected


def reconcile(session):
    if hasattr(session, '_selection'):
        session._selection.remap({}, session)
        session._marqueeBase.remap({}, session)
        project_nodes(session)
        project_links(session)
        session._updateLinkSelectionFromNodes()


def selection_sink(session):
    """The SelectionSink the host installed on *view*, or None."""
    return getattr(session, "_selectionSink", None)


def _tree_available(session):
    sink = selection_sink(session)
    return sink is not None and sink.available()


def _prim_paths(session):
    return {str(prim.GetPath()) for prim in selection_sink(session).prims()} - {'/'}


def _prop_paths(session):
    return {str(prop.GetPath()) for prop in selection_sink(session).props()}


def _write_tree_paths(session, paths, *, properties=False):
    stage = session._usdviewApi.stage
    sink = selection_sink(session)
    prim_paths = {path for path in paths if '.' not in path}
    prop_paths = paths - prim_paths
    if prim_paths != _prim_paths(session):
        prims = [stage.GetPrimAtPath(path) for path in sorted(prim_paths)]
        sink.show_prims([prim for prim in prims if prim])
        if prims and prims[0] and session._frameInPrimTreeOnSelect:
            sink.reveal(prims[0])
    if properties and prop_paths != _prop_paths(session):
        props = [stage.GetPropertyAtPath(path) for path in sorted(prop_paths)]
        sink.show_props([prop for prop in props if prop])


def empty_selection(session):
    """A new empty selection of the kind the session's view model keeps."""
    selection = session._selection.copy()
    selection.update('replace', (), ())
    return selection


def make_prim_tree_adapter(session, selection=None, *, detached=False):
    """The session's prim-tree adapter, over its selection or ``selection``.

    A ``detached`` adapter keeps no selection: it only writes the paths
    each ``to_tree(paths=...)`` call is given.
    """
    if not detached and selection is None:
        selection = session._selection
    return PrimTreeAdapter(
        lambda: _prim_paths(session), lambda paths: _write_tree_paths(session, paths),
        selection,
        enabled=lambda: bool(session.nodeGraph and session.nodeGraph.syncSelectionToPrimTree
                             and _tree_available(session) and session._usdviewApi.stage),
    )


def _link_tree_paths(session):
    stage = session._usdviewApi.stage
    paths = set()
    for i in session._selectedLinks:
        link = session.links[i]
        key = LinkKey.from_link(link)
        owner, _, name = key.owner_property.partition('.')
        owner = owner or str(getattr(link, 'propertyOwnerNodeId', '') or
                             (key.target_id if getattr(link, 'is_input_link', False) else key.source_id))
        if not owner or '#' in owner:
            continue
        prim = stage.GetPrimAtPath(owner)
        if not prim:
            continue
        paths.add(owner)
        if name and prim.GetProperty(name):
            paths.add(key.owner_property)
        elif key.kind != 'relationship':
            is_input = getattr(link, 'is_input_link', False)
            pin = link.targetPort if is_input else link.sourcePort
            for candidate in direction_hint_candidate_names(pin, is_input=is_input):
                attr = prim.GetAttribute(candidate)
                if attr:
                    paths.add(str(attr.GetPath()))
                    break
    return paths


def _change_link_selection(session, mode, index):
    if hasattr(session, '_selection'):
        keys = {LinkKey.from_link(session.links[index])}
        nodes = session._selection.node_ids if mode == 'replace' else ()
        session._selection.update(mode, nodes, keys)
    elif mode == 'replace':
        session._selectedLinks.clear()
        session._selectedLinks.add(index)
    elif mode == 'toggle':
        session._selectedLinks.symmetric_difference_update({index})
    else:
        session._selectedLinks.add(index)
    project_links(session)
    session._syncLinkSelectionToPrimtree()
    session.update()


def get_link_selection_mode(session):
    return session._linkSelectionMode


def set_link_selection_mode(session, mode):
    session._linkSelectionMode = mode
    session._updateLinkSelectionFromNodes()
    session.update()


def _updateLinkSelectionFromNodes(session):
    with ProfileSection(session._profiler, "Update Link Selection"):
        for link in session.links:
            link.highlighted = False
        # Highlight flags changed on the link snapshot; re-mirror to C++.
        session._linksNeedSync = True

        if session._linkSelectionMode == LinkSelectionMode.NODES_ONLY:
            return

        selectedNodeIds = {
            nodeId for nodeId, node in session.nodes.items() if node.selected
        }

        if not selectedNodeIds:
            return

        for _i, link in enumerate(session.links):
            dataSource = getattr(link, "data_sourceNodeId", None)
            dataTarget = getattr(link, "data_targetNodeId", None)

            sourceSelected = dataSource in selectedNodeIds if dataSource else False
            targetSelected = dataTarget in selectedNodeIds if dataTarget else False

            shouldHighlight = False
            if session._linkSelectionMode == LinkSelectionMode.WITH_ALL_LINKS:
                shouldHighlight = sourceSelected or targetSelected
            elif session._linkSelectionMode == LinkSelectionMode.WITH_INPUTS:
                shouldHighlight = targetSelected
            elif session._linkSelectionMode == LinkSelectionMode.WITH_OUTPUTS:
                shouldHighlight = sourceSelected

            if shouldHighlight:
                link.highlighted = True


def _selectLink(session, linkIndex, addToSelection=False):
    if 0 <= linkIndex < len(session.links):
        _change_link_selection(session, 'union' if addToSelection else 'replace', linkIndex)


def _toggleLinkSelection(session, linkIndex):
    if 0 <= linkIndex < len(session.links):
        _change_link_selection(session, 'toggle', linkIndex)


def _syncLinkSelectionToPrimtree(session):
    if session._selectedLinks:
        session._primTreeAdapter.to_tree(
            read=lambda: _prim_paths(session) | _prop_paths(session),
            paths=lambda: _link_tree_paths(session) or (_prim_paths(session) | _prop_paths(session)),
            write=lambda paths: _write_tree_paths(session, paths, properties=True),
        )


def clearLinkSelection(session):
    if hasattr(session, '_selection'):
        session._selection.link_keys.clear()
    else:
        session._selectedLinks.clear()
    project_links(session)


def _getFirstSelectedLink(session):
    if not session._selectedLinks:
        return None

    # Get the first selected link index
    firstIndex = min(session._selectedLinks)
    if firstIndex < len(session.links):
        return session.links[firstIndex]
    return None


def _selectFirstLinkInDirection(session, node, direction):
    """Select the first link in the given direction from a node.

    Args:
        node: The NodeModel to find links for.
        direction: "input" or "output"

    If we previously arrived at this node via a link in the requested direction,
    we'll return to that same link instead of selecting the first one.

    If no links exist in the requested direction, swaps to the opposite
    direction and selects from there instead.
    """
    # Check if we have a history link to return to
    historyLinkIndex = -1
    if direction == "input" and session._lastInputLinkIndex >= 0:
        # Check if this link still connects to the current node
        if session._lastInputLinkIndex < len(session.links):
            historyLink = session.links[session._lastInputLinkIndex]
            historyTarget = getattr(historyLink, "data_targetNodeId", None)
            if historyTarget == node.id:
                historyLinkIndex = session._lastInputLinkIndex
    elif direction == "output" and session._lastOutputLinkIndex >= 0:
        # Check if this link still connects to the current node
        if session._lastOutputLinkIndex < len(session.links):
            historyLink = session.links[session._lastOutputLinkIndex]
            historySource = getattr(historyLink, "data_sourceNodeId", None)
            if historySource == node.id:
                historyLinkIndex = session._lastOutputLinkIndex

    # If we have a valid history link, use it
    if historyLinkIndex >= 0:
        # Show popup with direction indicator
        popupKey = "[" if direction == "input" else "]"
        popupDirection = "left" if direction == "input" else "right"
        session._showHotkeyPopup(popupKey, popupDirection)

        # Update tracking
        session._lastJumpDirection = "source" if direction == "input" else "target"
        session._lastSelectedNode = node

        # Clear the history since we're using it now
        if direction == "input":
            session._lastInputLinkIndex = -1
        else:
            session._lastOutputLinkIndex = -1

        # Clear node selection and select the link
        session.clearSelection()
        session.clearLinkSelection()
        session._selectLink(historyLinkIndex, addToSelection=False)

        session.update()
        return

    # No history link - try the requested direction first
    links = session._getLinksForNodeFlat(node, direction)

    # If no links in requested direction, swap to opposite
    if not links:
        oppositeDirection = "output" if direction == "input" else "input"
        links = session._getLinksForNodeFlat(node, oppositeDirection)
        if links:
            direction = oppositeDirection  # Update for popup display

    if not links:
        return  # No links at all

    # Select the first link
    linkIndex, _link = links[0]

    # Show popup with direction indicator
    popupKey = "[" if direction == "input" else "]"
    popupDirection = "left" if direction == "input" else "right"
    session._showHotkeyPopup(popupKey, popupDirection)

    # Update tracking for 1,2,3 key navigation
    session._lastJumpDirection = "source" if direction == "input" else "target"
    session._lastSelectedNode = node
    navigation = session.viewModel.navigation
    navigation.last_pin_index = 0
    navigation.last_link_cycle_index = 0

    # Clear node selection and select the link
    session.clearSelection()
    session.clearLinkSelection()
    session._selectLink(linkIndex, addToSelection=False)

    session.update()


def _getFirstSelectedNode(session):
    for node in session.nodes.values():
        if node.selected:
            return node
    return None


def selectLinkByPinIndex(session, pinIndex, reverseDirection=False):
    """Select a link connected to the nth input or output of a node.

    Enhanced navigation features:
    - Uses _lastSelectedNode if no node is currently selected (allows 1,2,3 switching)
    - Supports reverseDirection (Shift+number) to go opposite direction
    - Falls back to opposite direction if current direction has no links
    - Cycles through multiple links on the same pin when pressed repeatedly

    Args:
        pinIndex: 0-based index of the pin (0 = first, 1 = second, etc.)
        reverseDirection: If True, use opposite direction from _lastJumpDirection
    """
    # Get the node to work with - either currently selected or last selected
    node = session._getFirstSelectedNode()

    if node is None and session._lastSelectedNode is not None:
        # No node selected, but we have a last selected node
        # This allows pressing 1,2,3 to switch links from the same node
        node = session._lastSelectedNode
    elif node is not None:
        # A node is selected - remember it for future use
        session._lastSelectedNode = node

    if not node:
        return

    # Determine primary direction based on last jump and reverse flag
    if session._lastJumpDirection == "target":
        primaryDirection = "output"
        fallbackDirection = "input"
    else:
        primaryDirection = "input"
        fallbackDirection = "output"

    # Reverse if Shift is held
    if reverseDirection:
        primaryDirection, fallbackDirection = fallbackDirection, primaryDirection

    # Get links for primary direction
    pinsToLinks = session._getLinksForNodeDirection(node, primaryDirection)

    # If no links in primary direction, try fallback
    if not pinsToLinks:
        pinsToLinks = session._getLinksForNodeDirection(node, fallbackDirection)

    if not pinsToLinks:
        return  # No links at all

    # Get sorted list of pin indices
    sortedPins = sorted(pinsToLinks.keys())

    if pinIndex >= len(sortedPins):
        return  # No pin at this index

    # Get the actual pin index from our sorted list
    actualPinIdx = sortedPins[pinIndex]
    linksForPin = pinsToLinks[actualPinIdx]

    if not linksForPin:
        return

    # Determine which link to select (cycling through multiple links on same pin)
    navigation = session.viewModel.navigation
    if pinIndex == navigation.last_pin_index and len(linksForPin) > 1:
        # Same pin pressed again - cycle to next link
        navigation.last_link_cycle_index = (navigation.last_link_cycle_index + 1) % len(linksForPin)
    else:
        # Different pin - reset cycle
        navigation.last_pin_index = pinIndex
        navigation.last_link_cycle_index = 0

    linkIndex, _link = linksForPin[navigation.last_link_cycle_index]

    # Determine popup direction and key text
    # If primaryDirection is "output", we're selecting outputs (arrow right)
    # If primaryDirection is "input", we're selecting inputs (arrow left)
    popupDirection = "right" if primaryDirection == "output" else "left"
    keyText = str(pinIndex + 1)  # Just show the number, arrow indicates direction
    session._showHotkeyPopup(keyText, popupDirection)

    # Clear node selection and select the link
    session.clearSelection()
    session.clearLinkSelection()
    session._selectLink(linkIndex, addToSelection=False)

    session.update()


def _onPropSelectionChanged(session):
    def read_matches():
        paths = _prop_paths(session)
        matches = set()
        for link in session.links:
            key = LinkKey.from_link(link)
            if key.owner_property in paths:
                matches.add(key)
                continue
            for path in paths:
                owner, _, name = path.partition('.')
                side, pin = split_direction_hint(name)
                source_match = (owner, pin) == (key.source_id, link.sourcePort)
                target_match = (owner, pin) == (key.target_id, link.targetPort)
                if side is None and (source_match or target_match):
                    matches.add(key)
                    break
                if source_match and getattr(link, 'is_input_link', True) == (side == 'input'):
                    matches.add(key)
                    break
        # Unrelated properties do not replace the graph's link selection.
        return matches or session._selection.link_keys

    def apply(keys):
        session._selection.update('replace', session._selection.node_ids, keys)
        project_links(session)
        session.update()

    session._primTreeAdapter.from_tree(read=read_matches,
                                   current=lambda: session._selection.link_keys, apply=apply)


def _onPrimSelectionChanged(session):
    def read_nodes():
        prims = [p for p in selection_sink(session).prims() if str(p.GetPath()) != '/']
        if prims:
            session._lastPrimTreeSelection = prims
        return {str(p.GetPath()) for p in prims}.intersection(session.nodes)

    def apply(nodes):
        session._selection.update('replace', nodes, session._selection.link_keys)
        project_nodes(session)
        session._updateLinkSelectionFromNodes()
        session.update()

    session._primTreeAdapter.from_tree(read=read_nodes, apply=apply)


def _syncSelectionToPrimtree(session):
    with ProfileSection(session._profiler, "Sync Selection to Primtree"):
        def paths():
            stage = session._usdviewApi.stage
            valid = {path for path in session._selectedNodes
                     if '#' not in path and stage.GetPrimAtPath(path)}
            # A selection consisting only of synthetic pins has no tree equivalent.
            return valid if valid or not session._selectedNodes else _prim_paths(session)

        if hasattr(session, '_primTreeAdapter'):
            session._primTreeAdapter.to_tree(paths=paths)
        elif not session._syncingSelection:
            make_prim_tree_adapter(session, detached=True).to_tree(paths=paths)


def _frameInPrimTree(session, prim):
    """Scroll the host's tree to *prim* (SelectionSink.reveal)."""
    sink = selection_sink(session)
    if sink is not None and prim:
        sink.reveal(prim)


def _setLinkSelectionMode(session, mode):
    session.linkSelectionMode = mode


def _toggleFrameInPrimTree(session, checked):
    session._frameInPrimTreeOnSelect = checked


def _clearSelectionAndSync(session):
    session.clearSelection()
    session._syncSelectionToPrimtree()


def _selectNodesInMarquee(session, nodeIds, marqueeBounds):
    newlySelected = set()
    for nodeId in nodeIds:
        if nodeId in session.nodes:
            node = session.nodes[nodeId]
            nodeBounds = Gf.Range2d(node.position, node.position + node.size)
            if not Gf.Range2d.GetIntersection(marqueeBounds, nodeBounds).IsEmpty():
                newlySelected.add(node.id)
    return newlySelected


def _selectLinksInMarquee(session, linkIndices, marqueeBounds):
    candidateLinks = []
    candidateIndices = []
    for linkIndex in linkIndices:
        if linkIndex < len(session.links):
            candidateLinks.append(session.links[linkIndex])
            candidateIndices.append(linkIndex)

    newlySelected = set()
    if candidateLinks:
        hitPositions = session.linkRenderer.findLinksInBounds(
            candidateLinks, marqueeBounds
        )
        for hitPos in hitPositions:
            linkIndex = candidateIndices[hitPos]
            newlySelected.add(linkIndex)
    return newlySelected


def _updateMarqueeSelection(session):
    """Project hits against the immutable gesture-start snapshot."""
    if not session.marqueeActive:
        return

    dx = abs(session.marqueeCurrent.x() - session.marqueeStart.x())
    dy = abs(session.marqueeCurrent.y() - session.marqueeStart.y())
    nodes, indices = set(), set()
    if max(dx, dy) >= 2.0 / session.zoom:
        bounds = Gf.Range2d(
            Gf.Vec2d(min(session.marqueeStart.x(), session.marqueeCurrent.x()),
                     min(session.marqueeStart.y(), session.marqueeCurrent.y())),
            Gf.Vec2d(max(session.marqueeStart.x(), session.marqueeCurrent.x()),
                     max(session.marqueeStart.y(), session.marqueeCurrent.y())),
        )
        node_ids, link_indices = session._spatialIndex.queryRegion(bounds)
        nodes = session._selectNodesInMarquee(node_ids, bounds)
        indices = session._selectLinksInMarquee(link_indices, bounds)

    if hasattr(session, '_selection'):
        session._selection.marquee(session._marqueeBase, session._marqueeMode, nodes,
                                {LinkKey.from_link(session.links[i]) for i in indices})
    else:
        # Legacy unbound callers supply a gesture snapshot in row coordinates.
        session._selectedNodes = session._marqueeBaseSelectedNodes | nodes
        session._selectedLinks = session._marqueeBaseSelectedLinks | indices
        session._marqueePrevSelectedNodes = set(session._selectedNodes)
        session._marqueePrevSelectedLinks = set(session._selectedLinks)
    project_nodes(session)
    project_links(session)


def selectAll(session):
    session._selectedNodes.update(session.nodes)
    project_nodes(session)
    session.update()
    session._syncSelectionToPrimtree()


def clearSelection(session):
    session._selectedNodes.clear()
    project_nodes(session)
    session.update()


def addNodesFromPrimTreeSelection(session):
    """Add nodes from the USD prim tree selection to the editor.

    When the user presses 'A', this method:
    1. Gets the currently selected prims from the prim tree
    2. If a schema-declared group is selected, adds the group, its member
       nodes and the prims they target (``schemaGraphHints.group_members``)
    3. Otherwise creates NodeModel instances for valid node prims
    4. Adds them to the graph with their incoming/outgoing links
    5. Links to nodes not in the graph become dangling links
    6. If the graph was empty, frames the view to show the added nodes
    """
    if not session._usdviewApi:
        Tf.Warn("Cannot add nodes: usdviewApi not available")
        return

    try:
        if not _tree_available(session):
            return

        stage = session._usdviewApi.stage
        if not stage:
            return

        livePrims = list(selection_sink(session).prims())
        # If only the root prim is selected (happens when canvas click resets selection),
        # fall back to the last meaningful prim tree selection. Also fall back when
        # the cached selection contains MORE non-root prims than the live API — this
        # guards against cases where the live selection has been narrowed (e.g. by
        # focus changes) but the user's intent was to add the full multi-selection.
        liveNonRoot = [
            p for p in livePrims if p.IsValid() and p.GetPath().pathString != "/"
        ]
        cachedNonRoot = [
            p
            for p in session._lastPrimTreeSelection
            if p.IsValid() and p.GetPath().pathString != "/"
        ]
        if len(cachedNonRoot) > len(liveNonRoot):
            selectedPrims = cachedNonRoot
        elif liveNonRoot:
            selectedPrims = liveNonRoot
        elif cachedNonRoot:
            selectedPrims = cachedNonRoot
        else:
            session._showPopupMessage("No prims selected")
            return

        # Deduplicate by path — getPrims() can list a prim multiple times
        # (e.g. via instance proxies) and we should only add each once.
        seenPaths = set()
        uniquePrims = []
        for p in selectedPrims:
            pathStr = str(p.GetPath())
            if pathStr == "/" or pathStr in seenPaths:
                continue
            seenPaths.add(pathStr)
            uniquePrims.append(p)
        selectedPrims = uniquePrims
        if not selectedPrims:
            session._showPopupMessage("No valid node prims selected")
            return

        # Whether this add is populating an empty canvas or landing in a
        # graph the user has already arranged decides both where the batch
        # goes and whether the camera is allowed to move (see below).
        graphWasEmpty = not session.nodes

        addedCount = 0
        selectedExistingCount = 0
        addedNodeIds = []

        for prim in selectedPrims:
            # A prim whose schema declares it a group means "show me its
            # members": the group, its declared node children, and the prims
            # they target, so their links land on nodes.
            if is_graph_group(prim):
                for memberPrim in group_members(prim):
                    memberPathStr = str(memberPrim.GetPath())
                    if memberPathStr in session.nodes:
                        select_node(session, memberPathStr)
                        selectedExistingCount += 1
                    elif session._addPrimAsNode(memberPrim, stage, addedNodeIds):
                        addedCount += 1
            else:
                primPathStr = str(prim.GetPath())
                if primPathStr in session.nodes:
                    # Node already in graph — select it so the user can see it
                    select_node(session, primPathStr)
                    selectedExistingCount += 1
                elif session._addPrimAsNode(prim, stage, addedNodeIds):
                    addedCount += 1

        if addedCount > 0 or selectedExistingCount > 0:
            if addedCount > 0:
                # Place the newly added nodes by connection: each lands
                # beside the neighbors it wires to, and only the new
                # nodes move. Unconnected additions fall back to the
                # world origin into an empty canvas (framed onto below)
                # and to the viewport the user is looking at otherwise,
                # because the camera is about to stay exactly where
                # they left it and a node placed below far-off content
                # would simply never be seen.
                session._placeAddedNodes(
                    [session.nodes[nid] for nid in addedNodeIds if nid in session.nodes],
                    fallback=None if graphWasEmpty else session._viewportAnchor(),
                )
                session.linksChanged = True
                session.textChanged = True
                session._clearRenderCache()
                session.textRenderer.resetPositionCaches()
                session._cppIconRenderer.resetPositionCaches()
                session._nodeRenderManager.resetNodeQuadCaches()
                session._nodeTransformFrame.reset()

            # Enable prim tree syncing since we now have nodes with valid USD paths
            session.nodeGraph.syncSelectionToPrimTree = True

            # Move the camera only when the batch cannot be seen from where
            # it already is.
            #
            # Reframing on every add throws away the pan and zoom the user
            # chose, mid-task, every time they add a prim -- and it is not
            # needed, because the batch was just anchored into the viewport
            # above. But grid placement only moves nodes still at the USD
            # default (0, 0): a prim carrying an authored
            # ui:nodegraph:node:pos goes back to wherever it was last
            # dropped, which may be nowhere near the current view. Adding a
            # node the user cannot see and cannot find is worse than moving
            # the camera, so that case still frames.
            if addedNodeIds:
                # Calculate bounds of added nodes
                addedBounds = Gf.Range2d()
                for nodeId in addedNodeIds:
                    if nodeId in session.nodes:
                        node = session.nodes[nodeId]
                        nodeBounds = Gf.Range2d(
                            node.position, node.position + node.size
                        )
                        addedBounds = Gf.Range2d.GetUnion(addedBounds, nodeBounds)

                if not addedBounds.IsEmpty() and (
                    graphWasEmpty or not session._isVisible(addedBounds)
                ):
                    # Frame with 1.4 margin (40% extra space around nodes)
                    session._frameNodeBounds(addedBounds, margin=1.4)

            session.update()
            if addedCount > 0 and selectedExistingCount > 0:
                session._showPopupMessage(
                    f"Added {addedCount} node(s), selected {selectedExistingCount} existing"
                )
            elif addedCount > 0:
                session._showPopupMessage(f"Added {addedCount} node(s)")
            else:
                session._showPopupMessage(
                    f"Selected {selectedExistingCount} existing node(s)"
                )
        else:
            session._showPopupMessage("No valid nodes to add")

    except Exception as e:
        Tf.Warn(f"Error adding nodes from selection: {e}")
        import traceback

        traceback.print_exc()


def removeSelectedNodes(session):
    """Remove selected nodes from the editor view.

    When the user presses 'D', this method:
    1. Gets the currently selected nodes in the editor
    2. Removes them from the graph (visual only, not from USD)
    3. Updates links - any links to removed nodes become dangling
    """
    if not session._selectedNodes:
        session._showPopupMessage("No nodes selected")
        return

    if getattr(session, '_editor', None) is not None and session.nodeGraph.getStage():
        count = session._editor.execute(_intents.RemoveVisual(tuple(session._selectedNodes)))
        session._showPopupMessage(f"Removed {count} node(s)" if count else "No nodes removed")
        return

    removedCount = 0
    nodesToRemove = list(session._selectedNodes)

    for nodeId in nodesToRemove:
        if nodeId in session.nodes:
            del session.nodes[nodeId]
            session._selectedNodes.discard(nodeId)
            session._spatialIndex.removeNode(nodeId)
            removedCount += 1

    if removedCount > 0:
        session.linksChanged = True
        session.textChanged = True
        session._clearRenderCache()
        # Rebuild links immediately so surviving prims' connections to the
        # removed prim become dangling links right away. Without this, the
        # rebuild is deferred to the next paint, and any user input that
        # fires before that paint (e.g. a double-click on a now-stale
        # port) sees inconsistent state.
        session._rebuildLinks()
        session.update()
        session._showPopupMessage(f"Removed {removedCount} node(s)")
    else:
        session._showPopupMessage("No nodes removed")


def _resolveSelectedPrims(session):
    """Return the prims the user means by "the selection" in usdview.

    Clicking the Noodles canvas resets usdview's selection to the pseudo-
    root, so the live selection alone is not trustworthy while the editor
    has focus. Fall back to the last meaningful prim tree selection, the
    same way addNodesFromPrimTreeSelection does. The pseudo-root and
    duplicates (getPrims can repeat a prim via instance proxies) are
    dropped.

    Returns:
        List[Usd.Prim]: Selected prims, empty if nothing is selected.
    """
    if not session._usdviewApi or not _tree_available(session):
        return []

    liveNonRoot = [
        prim
        for prim in selection_sink(session).prims()
        if prim and prim.IsValid() and prim.GetPath().pathString != "/"
    ]
    cachedNonRoot = [
        prim
        for prim in session._lastPrimTreeSelection
        if prim and prim.IsValid() and prim.GetPath().pathString != "/"
    ]
    if len(cachedNonRoot) > len(liveNonRoot):
        selectedPrims = cachedNonRoot
    else:
        selectedPrims = liveNonRoot or cachedNonRoot

    seenPaths = set()
    uniquePrims = []
    for prim in selectedPrims:
        pathStr = str(prim.GetPath())
        if pathStr in seenPaths:
            continue
        seenPaths.add(pathStr)
        uniquePrims.append(prim)
    return uniquePrims


def _resolveSelectedParentPrim(session):
    """Return the prim new prims should be created under, or None.

    Prefers usdview's focus prim - the last one clicked, which its own UI
    treats as primary - and falls back to the last prim of the resolved
    selection when the focus prim is unusable, which is what usdview
    reports after a click on the Noodles canvas.
    """
    selectedPrims = session._resolveSelectedPrims()
    if not selectedPrims:
        return None

    sink = selection_sink(session)
    focusPrim = sink.focus_prim() if sink is not None else None
    if focusPrim and focusPrim.IsValid():
        focusPath = str(focusPrim.GetPath())
        if any(str(prim.GetPath()) == focusPath for prim in selectedPrims):
            return focusPrim

    return selectedPrims[-1]
