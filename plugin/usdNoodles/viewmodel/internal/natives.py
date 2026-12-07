#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The native helpers one editor session runs on.

The api layer composes a session but may not import ``native.core``; the
view model may, so it makes them here: the animator, the spatial index,
the temporary link drawn while a link is dragged out of a port, and the
link selection mode (link_selection_modes() hands a host the enum for its
menus). The import is guarded like the model's so the view
model stays importable where the extension is not built; asking for the
helpers there raises.
"""

try:
    from UsdNoodles.native.core import Animator, LinkData, LinkSelectionMode, SpatialIndex
except ImportError:  # the extension is not built here
    Animator = LinkData = LinkSelectionMode = SpatialIndex = None


def _drag_link_temp_link():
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


def session_natives():
    """Keyword arguments for ``EditorSession``: one editor's native helpers."""
    if Animator is None:
        raise ImportError("UsdNoodles.native.core is not built; an editor needs it")
    return {
        "animator": Animator(),
        "spatial_index": SpatialIndex(maxDepth=4, maxItems=20),
        "temp_link": _drag_link_temp_link(),
        "link_selection_mode": LinkSelectionMode.NODES_ONLY,
    }


def link_selection_modes():
    """The native ``LinkSelectionMode`` enum, for a host's selection menu."""
    if LinkSelectionMode is None:
        raise ImportError("UsdNoodles.native.core is not built; an editor needs it")
    return LinkSelectionMode
