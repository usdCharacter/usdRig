#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The canonical graph selection and the marquee gesture's state.

``Selection`` is the set of selected node ids and link keys every view of
the graph projects (moved from ``graphview/selection.py``, plan stage 5;
the widget-side selection functions there still operate on it).
``MarqueeState`` is the rectangle gesture: the selection it started from
(``base``), how it combines (``mode``) and its world-space corners.
"""

from dataclasses import replace

from UsdNoodles.model import LinkKey


def _path_rewriter(path_map):
    prefixes = sorted(path_map, key=len, reverse=True)

    def rewrite(path):
        for old in prefixes:
            if path == old or (path.startswith(old) and path[len(old)] in '/.#'):
                return path_map[old] + path[len(old):]
        return path

    return rewrite


class Selection:
    def __init__(self, node_ids=(), link_keys=()):
        self.node_ids = set(node_ids)
        self.link_keys = set(link_keys)

    def copy(self):
        return Selection(self.node_ids, self.link_keys)

    def update(self, mode, node_ids, link_keys):
        nodes, links = set(node_ids), set(link_keys)
        if mode == 'replace':
            self.node_ids, self.link_keys = nodes, links
        elif mode in ('union', 'add'):
            self.node_ids |= nodes
            self.link_keys |= links
        elif mode in ('toggle', 'symmetric_difference'):
            self.node_ids ^= nodes
            self.link_keys ^= links
        else:
            raise ValueError(f'Unknown selection mode: {mode}')

    def marquee(self, base, mode, node_ids, link_keys):
        result = base.copy()
        result.update(mode, node_ids, link_keys)
        self.update('replace', result.node_ids, result.link_keys)

    def _rewrite(self, path_map):
        rewrite = _path_rewriter(path_map)
        self.node_ids = {rewrite(path) for path in self.node_ids}
        self.link_keys = {
            replace(key, owner_property=rewrite(key.owner_property),
                    source_id=rewrite(key.source_id), target_id=rewrite(key.target_id),
                    dangling_id=rewrite(key.dangling_id))
            for key in self.link_keys
        }

    def remap(self, path_map, model):
        self._rewrite(path_map)
        model = getattr(model, 'graph', model)
        self.node_ids.intersection_update(model.nodes)
        if self.link_keys:
            self.link_keys.intersection_update(
                link if isinstance(link, LinkKey) else LinkKey.from_link(link)
                for link in model.links
            )


class MarqueeState:
    """An armed marquee: base snapshot, mode and world-space corners."""

    def __init__(self):
        self.active = False
        self.base = Selection()
        self.mode = "replace"
        self.start = (0.0, 0.0)
        self.current = (0.0, 0.0)

    def begin(self, selection, origin, mode):
        self.base = selection.copy()
        self.mode = mode
        self.active = True
        self.start = (float(origin[0]), float(origin[1]))
        self.current = self.start

    def finish(self):
        self.active = False
        self.base = Selection()

    def rect(self):
        """Normalized world ``(min_x, min_y, max_x, max_y)``."""
        (x0, y0), (x1, y1) = self.start, self.current
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
