#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Legacy link-record helpers the editor session calls.

The intent payloads and their ``CommandRegistry`` live in the model
(``UsdNoodles.model.intents``); what is left here serializes and matches
link records, finds the layer that authored a link (a ``Delete`` routes
removals of records without owner metadata there) and the library that
handles a prim.
"""

from pxr import Tf

from ....pinUtils import direction_hint_candidate_names


def _collectSelectedLinkData(session):
    """Return serialized connection data for selected links."""
    result = []
    if session._selectedLinks:
        for linkIndex in sorted(session._selectedLinks, reverse=True):
            if 0 <= linkIndex < len(session.links):
                link = session.links[linkIndex]
                result.append(
                    session._makeSerializedLinkRecord(
                        link.sourceNodeId,
                        link.sourcePort,
                        link.targetNodeId,
                        link.targetPort,
                        sourcePropertyName=str(
                            getattr(link, "sourcePropertyName", "")
                        ),
                        targetPropertyName=str(
                            getattr(link, "targetPropertyName", "")
                        ),
                    )
                )
    return result


def _collectIncidentLinkKeys(session, selectedNodeIds, existingLinkRecords=None):
    """Collect deduplicated link-key tuples for links incident to selectedNodeIds.

    If existingLinkRecords is provided, those are deserialized and seeded
    into the seen set so they are not duplicated in the result.
    """
    seen = set()
    if existingLinkRecords:
        for linkRecord in existingLinkRecords:
            try:
                record = session._deserializeLinkRecord(linkRecord)
            except (KeyError, IndexError, TypeError):
                continue
            seen.add(
                (
                    record["sourceNodeId"],
                    record["sourcePort"],
                    record["targetNodeId"],
                    record["targetPort"],
                    record["sourcePropertyName"],
                    record["targetPropertyName"],
                )
            )
    result = []
    for link in session.links:
        if (
            link.sourceNodeId in selectedNodeIds
            or link.targetNodeId in selectedNodeIds
        ):
            key = (
                link.sourceNodeId,
                link.sourcePort,
                link.targetNodeId,
                link.targetPort,
                str(getattr(link, "sourcePropertyName", "")),
                str(getattr(link, "targetPropertyName", "")),
            )
            if key not in seen:
                seen.add(key)
                result.append(key)
    return result


def _makeSerializedLinkRecord(
    srcId,
    srcPort,
    tgtId,
    tgtPort,
    *,
    sourcePropertyName="",
    targetPropertyName="",
):
    return {
        "sourceNodeId": srcId,
        "sourcePort": srcPort,
        "targetNodeId": tgtId,
        "targetPort": tgtPort,
        "sourcePropertyName": sourcePropertyName,
        "targetPropertyName": targetPropertyName,
    }


def _deserializeLinkRecord(linkRecord):
    if isinstance(linkRecord, dict):
        return {
            "sourceNodeId": str(linkRecord.get("sourceNodeId", "")),
            "sourcePort": str(linkRecord.get("sourcePort", "")),
            "targetNodeId": str(linkRecord.get("targetNodeId", "")),
            "targetPort": str(linkRecord.get("targetPort", "")),
            "sourcePropertyName": str(linkRecord.get("sourcePropertyName", "")),
            "targetPropertyName": str(linkRecord.get("targetPropertyName", "")),
        }

    srcId, srcPort, tgtId, tgtPort = linkRecord[:4]
    sourcePropertyName = linkRecord[4] if len(linkRecord) > 4 else ""
    targetPropertyName = linkRecord[5] if len(linkRecord) > 5 else ""
    return {
        "sourceNodeId": srcId,
        "sourcePort": srcPort,
        "targetNodeId": tgtId,
        "targetPort": tgtPort,
        "sourcePropertyName": sourcePropertyName,
        "targetPropertyName": targetPropertyName,
    }


def _linkMatchesRecord(session, link, linkRecord):
    record = session._deserializeLinkRecord(linkRecord)
    return (
        link.sourceNodeId == record["sourceNodeId"]
        and link.sourcePort == record["sourcePort"]
        and link.targetNodeId == record["targetNodeId"]
        and link.targetPort == record["targetPort"]
        and str(getattr(link, "sourcePropertyName", ""))
        == record["sourcePropertyName"]
        and str(getattr(link, "targetPropertyName", ""))
        == record["targetPropertyName"]
    )


def _expandSdfListOpItems(listOp):
    """Flatten an Sdf list-op into a single list across all four slots."""
    if not listOp:
        return []
    return (
        list(listOp.explicitItems)
        + list(listOp.prependedItems)
        + list(listOp.appendedItems)
        + list(listOp.addedItems)
    )


def _buildAttrSearchPaths(inputPath, outputPath, targetPort, srcPort):
    """Build (propPath, otherPrimPath, portNameSet) tuples for attr scan.

    Enumerates every direction-hint spelling and the bare/literal name on
    both sides, so connections authored on ``in:``/``input:``/``inputs:``
    (or namespaced attrs such as ``rig1:space``) are all discoverable.
    """
    srcPortNames = set(direction_hint_candidate_names(srcPort, is_input=False))
    tgtPortNames = set(direction_hint_candidate_names(targetPort, is_input=True))
    paths = []
    if targetPort:
        for name in direction_hint_candidate_names(targetPort, is_input=True):
            paths.append((inputPath.AppendProperty(name), outputPath, srcPortNames))
    if srcPort:
        for name in direction_hint_candidate_names(srcPort, is_input=False):
            paths.append((outputPath.AppendProperty(name), inputPath, tgtPortNames))
    return paths


def _buildRelSearchEntries(inputPath, outputPath, targetPort, srcPort):
    """Build (relName, ownerPath, targetPrimPath) tuples for relationship scan."""
    entries = []
    if targetPort:
        entries.append((targetPort, inputPath, outputPath))
    if srcPort:
        entries.append((srcPort, outputPath, inputPath))
    return entries


def _layerAuthorsAttrConnection(session, layer, attrPaths):
    """Return True if any attr path in this layer has a matching connection."""
    for propPath, otherPrimPath, portNames in attrPaths:
        attrSpec = layer.GetAttributeAtPath(propPath)
        if not attrSpec:
            continue
        for conn_path in session._expandSdfListOpItems(attrSpec.connectionPathList):
            if (
                conn_path.GetPrimPath() == otherPrimPath
                and conn_path.name in portNames
            ):
                return True
    return False


def _layerAuthorsRelTarget(session, layer, relEntries):
    """Return True if any relationship in this layer targets the other prim."""
    for relName, ownerPath, targetPrimPath in relEntries:
        propSpec = layer.GetPropertyAtPath(ownerPath.AppendProperty(relName))
        if not propSpec:
            continue
        targetList = getattr(propSpec, "targetPathList", None)
        for target in session._expandSdfListOpItems(targetList):
            if target == targetPrimPath or target.GetPrimPath() == targetPrimPath:
                return True
    return False


def _findConnectionAuthoringLayer(session, inputPrim, targetPort, outputPrim, srcPort):
    """Find which layer in the stack authors the connection.

    Checks both attribute connections and relationship targets.
    Returns the layer identifier (string) or None if not found.
    """
    stage = session.nodeGraph.getStage()
    if not stage:
        return None
    if not inputPrim or not inputPrim.IsValid():
        return None
    if not outputPrim or not outputPrim.IsValid():
        return None

    inputPath = inputPrim.GetPath()
    outputPath = outputPrim.GetPath()
    attrPaths = session._buildAttrSearchPaths(
        inputPath, outputPath, targetPort, srcPort
    )
    relEntries = session._buildRelSearchEntries(
        inputPath, outputPath, targetPort, srcPort
    )

    for layer in stage.GetLayerStack():
        if session._layerAuthorsAttrConnection(layer, attrPaths):
            return layer.identifier
        if session._layerAuthorsRelTarget(layer, relEntries):
            return layer.identifier
    return None


def _findLibraryForPrim(session, prim):
    """Find which node library can handle this prim type."""
    if __debug__:
        matches = [
            lib
            for lib in session._nodeLibraries
            if lib.enabled and lib.can_handle_prim(prim)
        ]
        if len(matches) > 1:
            Tf.Warn(
                f"Multiple libraries claim prim {prim.GetPath()}: "
                f"{[m.get_name() for m in matches]}"
            )
    for library in session._nodeLibraries:
        if library.enabled and library.can_handle_prim(prim):
            return library
    return None
