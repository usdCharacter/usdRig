# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.

"""PrimTreeAdapter: settling path sets with the prim tree."""

import unittest

from UsdNoodles.viewmodel.internal.handlers.selection import PrimTreeAdapter
from UsdNoodles.viewmodel import GraphEditorViewModel


def Selection(node_ids=()):
    """A view model's selection holding ``node_ids``."""
    selection = GraphEditorViewModel().selection
    selection.update('replace', node_ids, ())
    return selection


class PrimTreeAdapterTest(unittest.TestCase):
    def test_feedback_settles_in_one_round(self):
        paths = {'/A'}
        writes = []
        selection = Selection()

        def write(new_paths):
            writes.append(set(new_paths))
            paths.clear()
            paths.update(new_paths)
            adapter.from_tree()

        adapter = PrimTreeAdapter(lambda: paths, write, selection)
        adapter.from_tree()
        adapter.to_tree()
        self.assertEqual(selection.node_ids, {'/A'})
        self.assertEqual(writes, [])
        selection.update('replace', {'/B'}, ())
        adapter.to_tree()
        adapter.to_tree()
        self.assertEqual(paths, {'/B'})
        self.assertEqual(writes, [{'/B'}])

    def test_guard_released_after_write_raises(self):
        selection = Selection({'/A'})
        paths = {'/B'}

        def write(_paths):
            adapter.from_tree()
            raise RuntimeError('write failed')

        adapter = PrimTreeAdapter(lambda: paths, write, selection)
        with self.assertRaisesRegex(RuntimeError, 'write failed'):
            adapter.to_tree()
        self.assertEqual(selection.node_ids, {'/A'})
        adapter.from_tree()
        self.assertEqual(selection.node_ids, {'/B'})
