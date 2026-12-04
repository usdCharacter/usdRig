#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#
"""Compose one noodle editor: an ``EditorSession`` hosted by a ``GraphCanvas``.

``GraphView`` is the composition the host and the suite still construct:
the canvas (``UsdNoodles.view``) with a session (``UsdNoodles.api``) made
for it from the legacy ``NoodlesConfig`` and the native animator, spatial
index and temporary link. Every name the session owns stays reachable on
the widget under its old name (``graphview/compat.py``), so
``GraphView.<name>`` and ``view.<name>`` keep working until plan stage 7
moves the callers to the session.
"""

from UsdNoodles.api import EditorSession
from UsdNoodles.core import Animator, LinkData, LinkSelectionMode
from UsdNoodles.spatial import SpatialIndex
from UsdNoodles.view import GraphCanvas

from ..nodeGraph import subscribe_edit_target_warning
from .compat import bind_compat
from .legacy import legacy_symbol


def _config():
    return legacy_symbol("NoodlesConfig")


def _dragLinkTempLink():
    """The temporary LinkData drawn while a link is dragged out of a port."""
    link = LinkData()
    link.sourceNodeId = ""
    link.targetNodeId = ""
    link.sourcePort = ""
    link.targetPort = ""
    link.sourcePropertyName = ""
    link.targetPropertyName = ""
    link.is_relationship_link = False
    return link


class GraphView(GraphCanvas):
    """Coordinate the graph editor's canvas and its session."""

    def __init__(self, parent=None, settings=None):
        def make_session(canvas):
            if settings is not None:
                _config().initialize(settings)
            session = EditorSession(
                canvas, _config,
                animator=Animator(),
                spatial_index=SpatialIndex(maxDepth=4, maxItems=20),
                temp_link=_dragLinkTempLink(),
                link_selection_mode=LinkSelectionMode.NODES_ONLY,
            )
            subscribe_edit_target_warning(canvas._showWarningPopup)
            return session

        GraphCanvas.__init__(self, parent, config=_config, make_session=make_session)


bind_compat(GraphView, EditorSession)
