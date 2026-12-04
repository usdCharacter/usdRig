# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.

"""The view model's Selection: modes, marquee, link keys and remapping."""

from types import SimpleNamespace
import unittest

from UsdNoodles.model import LinkKey
from UsdNoodles.viewmodel.internal.selection import Selection


class SelectionTest(unittest.TestCase):
    def setUp(self):
        self.a = LinkKey('attribute', '/A.inputs:x', '/B', 'out', '/A', 'x', '')
        self.b = LinkKey('attribute', '/A.inputs:y', '/Missing', 'out', '/A', 'y', '/Missing')
        self.selection = Selection({'/A'}, {self.a})

    def test_update_modes(self):
        self.selection.update('union', {'/B'}, {self.b})
        self.assertEqual(self.selection.node_ids, {'/A', '/B'})
        self.assertEqual(self.selection.link_keys, {self.a, self.b})
        self.selection.update('toggle', {'/B', '/C'}, {self.a})
        self.assertEqual(self.selection.node_ids, {'/A', '/C'})
        self.assertEqual(self.selection.link_keys, {self.b})
        self.selection.update('replace', {'/D'}, {self.a})
        self.assertEqual(self.selection.node_ids, {'/D'})
        self.assertEqual(self.selection.link_keys, {self.a})

    def test_marquee_uses_gesture_start(self):
        base = self.selection.copy()
        for hits, links, expected_nodes, expected_links in (
            ({'/A', '/B'}, {self.a, self.b}, {'/B'}, {self.b}),
            ({'/A'}, {self.a}, set(), set()),
            (set(), set(), {'/A'}, {self.a}),
        ):
            self.selection.marquee(base, 'toggle', hits, links)
            self.assertEqual(self.selection.node_ids, expected_nodes)
            self.assertEqual(self.selection.link_keys, expected_links)

    def test_keys_distinguish_properties_with_the_same_display_pin(self):
        fields = dict(sourceNodeId='/A', sourcePort='affects', targetNodeId='',
                      targetPort='x', data_targetNodeId='/B', isDangling=True,
                      danglingDirection='output', is_relationship_link=True,
                      propertyOwnerNodeId='/A', propertyName='affects')
        first = LinkKey.from_link(SimpleNamespace(**fields, targetPropertyName='in:x'))
        second = LinkKey.from_link(SimpleNamespace(**fields, targetPropertyName='inputs:x'))
        self.assertNotEqual(first, second)
        self.assertEqual(first.owner_property, '/A.affects')
        self.assertEqual(first.dangling_id, '/B')
        self.selection.update('replace', (), {first})
        self.selection.remap({}, SimpleNamespace(nodes={}, links=[second, first]))
        self.assertEqual(self.selection.link_keys, {first})

    def test_remap_prunes_and_rewrites_owner_endpoints_and_dangling(self):
        self.selection.update('union', {'/A/Child', '/Deleted'}, {self.b})
        live = LinkKey('attribute', '/Group/A.inputs:y', '/NewMissing', 'out',
                       '/Group/A', 'y', '/NewMissing')
        model = SimpleNamespace(nodes={'/Group/A', '/Group/A/Child'}, links=[live])
        self.selection.remap({'/A': '/Group/A', '/Missing': '/NewMissing'}, model)
        self.assertEqual(self.selection.node_ids, {'/Group/A', '/Group/A/Child'})
        self.assertEqual(self.selection.link_keys, {live})


if __name__ == '__main__':
    unittest.main()
