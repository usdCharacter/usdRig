#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Node positions: ``ui:nodegraph:node:pos`` and its recorded opinion."""

from dataclasses import dataclass

from pxr import Gf, Sdf

from ..journal import set_spec_field
from .activation import capture_activation_at, prune_activation_ancestors

POSITION = 'ui:nodegraph:node:pos'
# Graph space is 1000x the authored UsdUI coordinates.
POSITION_SCALE = 1000.0


def write_node_position(prim, value):
    """Author display coordinates without requiring a node in any open view."""
    if not prim or not prim.IsValid():
        return
    # The pseudo-root and instance proxies cannot receive authored attributes.
    if not prim.GetPath().name or prim.IsInstanceProxy():
        return
    attr = prim.GetAttribute(POSITION)
    if not attr:
        attr = prim.CreateAttribute(POSITION, Sdf.ValueTypeNames.Float2)
    attr.Set(Gf.Vec2f(value[0] / POSITION_SCALE, value[1] / POSITION_SCALE))


@dataclass(frozen=True)
class PositionOpinion:
    """The position spec at one edit site, captured so it can be restored."""

    prim: object
    path: object
    existed: bool
    fields: object

    @classmethod
    def capture(cls, target, scene_path):
        prim = capture_activation_at(target, scene_path)
        path = target.MapToSpecPath(Sdf.Path(scene_path).AppendProperty(POSITION))
        if not path or path.GetPrimPath() != prim.path:
            raise RuntimeError(f"Cannot map position for {scene_path}")
        spec = prim.layer.GetAttributeAtPath(path)
        fields = tuple((key, spec.GetInfo(key)) for key in spec.ListInfoKeys()) if spec else ()
        return cls(prim, path, bool(spec), fields)

    def restore(self):
        layer = self.prim.layer
        spec = layer.GetAttributeAtPath(self.path)
        if self.existed:
            fields = dict(self.fields)
            if spec:
                spec.owner.RemoveProperty(spec)
            owner = layer.GetPrimAtPath(self.prim.path)
            if not owner:
                owner = Sdf.CreatePrimInLayer(layer, self.prim.path)
            spec = Sdf.AttributeSpec(
                owner, POSITION,
                Sdf.ValueTypeNames.Find(fields.get('typeName', 'float2')))
            for key, field_value in self.fields:
                if key != 'typeName':
                    set_spec_field(spec, key, field_value)
        elif spec:
            spec.ClearInfo('default')
            if set(spec.ListInfoKeys()) <= {"custom", "typeName", "variability"}:
                spec.owner.RemoveProperty(spec)
            prune_activation_ancestors(self.prim)
