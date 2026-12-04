#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

# pyre-strict
from __future__ import annotations

"""
USD Typed Prim Library Base Class.

Provides default implementations for describing, reading and resolving the
connections of standard USD typed prims. Libraries for specific prim domains (
Graph Composition, Asset Data, generic USD Prims) inherit from this base
and only need to define type discovery and ownership.
"""

from pxr import Tf, Usd

from UsdNoodles.model import intents

from .._schema_pin_names import populate_descriptor_pins
from ..nodeLibraries import NodeLibrary
from ..pinUtils import collect_links_for_prim, direction_hint_candidate_names


def _matching_connections(attr, other_prim_path, port_name):
    variants = (*direction_hint_candidate_names(port_name, is_input=True),
                *direction_hint_candidate_names(port_name, is_input=False))
    return tuple(path for path in attr.GetConnections()
                 if path.GetPrimPath() == other_prim_path and path.name in variants)


class UsdTypedPrimLibraryBase(NodeLibrary):
    """
    Base class for libraries that handle standard USD typed prims.

    Provides default implementations for node specs, descriptor generation,
    connection resolution, and link discovery (the Editor authors nodes and
    connections from them). Subclasses define which prim
    types they own via get_families/get_node_types/can_handle_prim.
    """

    def node_spec(self, stage: Usd.Stage, identifier: str) -> intents.NodeSpec:
        """A typed prim named and typed after *identifier*; the Editor authors it."""
        return intents.NodeSpec(
            type_name=identifier,
            base_name=identifier,
            created=f"Created USD prim '{identifier}' at {{path}}",
            failure="Error creating USD prim node",
        )

    def create_node_descriptor_from_prim(
        self, prim: Usd.Prim, stage: Usd.Stage
    ) -> dict | None:
        """Create a node descriptor by reading prim attributes."""
        if not self.can_handle_prim(prim):
            return None

        # Lazy import, kept from when NoodlesConfig pulled in usdview and Qt;
        # it now delegates to an injected SettingsPort and imports neither.
        from ..noodlesConfig import NoodlesConfig

        descriptor = {
            "primPath": prim.GetPath(),
            "inputPins": [],
            "outputPins": [],
            "inputPinTypes": {},
            "outputPinTypes": {},
            "uiStyle": NoodlesConfig.get("nodeRendererType", "default"),
            "renderer": None,
        }
        populate_descriptor_pins(prim, descriptor)
        return descriptor

    def get_prim_ui_style(self, prim: Usd.Prim) -> str | None:
        """Return renderer style for handled prims."""
        if self.can_handle_prim(prim):
            from ..noodlesConfig import NoodlesConfig

            return NoodlesConfig.get("nodeRendererType", "default")
        return None

    def prepare_connection_removal(
        self, source_prim, source_port, target_prim, target_port, *,
        source_property_name='', target_property_name='',
    ):
        """Resolve composed endpoints before Sdf authoring invalidates them."""
        for prim, name, other, other_port, other_name, is_input in (
            (source_prim, source_property_name or source_port,
             target_prim, target_port, target_property_name, True),
            (target_prim, target_property_name or target_port,
             source_prim, source_port, source_property_name, False),
        ):
            rel = prim.GetRelationship(name) if name else None
            if rel:
                path = self._resolve_endpoint_path(other, other_port, other_name, is_input=is_input)
                return ((rel, (path,)),) if path in rel.GetTargets() else ()
        changes = []
        for prim, port, other, other_port, is_input in (
            (target_prim, target_port, source_prim, source_port, True),
            (source_prim, source_port, target_prim, target_port, False),
        ):
            for name in direction_hint_candidate_names(port, is_input=is_input):
                attr = prim.GetAttribute(name)
                if attr and (paths := _matching_connections(attr, other.GetPath(), other_port)):
                    changes.append((attr, paths))
        return tuple(changes)

    def can_connect(
        self,
        source_prim,
        source_port,
        source_is_output,
        target_prim,
        target_port,
        target_is_output,
    ):
        """Validate connection direction and attribute existence."""
        target_rel = target_prim.GetRelationship(target_port)
        source_rel = source_prim.GetRelationship(source_port)
        if (target_rel and target_rel.IsValid()) or (
            source_rel and source_rel.IsValid()
        ):
            # USD relationships are directionless; the graph editor enforces
            # input/output sides before calling can_connect, so direction is
            # not re-validated here.
            return bool(source_port or target_port)

        if source_is_output == target_is_output:
            return False

        source_attr = self._resolve_attr(
            source_prim, source_port, is_input=not source_is_output
        )
        target_attr = self._resolve_attr(
            target_prim, target_port, is_input=not target_is_output
        )
        return source_attr is not None and target_attr is not None

    def get_links_for_prim(self, prim: Usd.Prim) -> list[dict]:
        """Get all connections for a prim as link data."""
        if not self.can_handle_prim(prim):
            return []
        return collect_links_for_prim(prim)

    @staticmethod
    def _resolve_attr(prim, port_name, is_input):
        """Resolve a port name to a USD attribute.

        Tries each direction-hint spelling for the side (``inputs:``/``input:``/
        ``in:`` for inputs, ``outputs:``/``output:``/``out:`` for outputs) and
        finally the bare/literal name (which also covers namespaced pins such as
        ``rig1:space`` whose full name is kept).
        """
        if not port_name:
            return None
        for name in direction_hint_candidate_names(port_name, is_input=is_input):
            attr = prim.GetAttribute(name)
            if attr.IsValid():
                return attr
        return None

    @classmethod
    def _resolve_endpoint_path(
        cls,
        prim,
        port_name,
        property_name,
        *,
        is_input,
    ):
        if not property_name and not port_name:
            return prim.GetPath()

        resolved_property_name = property_name
        if not resolved_property_name:
            attr = cls._resolve_attr(prim, port_name, is_input)
            if attr and attr.IsValid():
                resolved_property_name = attr.GetName()

        if not resolved_property_name:
            relationship = prim.GetRelationship(port_name)
            if relationship and relationship.IsValid():
                resolved_property_name = relationship.GetName()

        if not resolved_property_name:
            return prim.GetPath()

        attr = prim.GetAttribute(resolved_property_name)
        if attr and attr.IsValid():
            return attr.GetPath()

        relationship = prim.GetRelationship(resolved_property_name)
        if relationship and relationship.IsValid():
            return relationship.GetPath()

        return prim.GetPath().AppendProperty(resolved_property_name)


# Register UsdTypedPrimLibraryBase as a TfType so that subclasses declared in
# plugInfo.json with this base can be discovered via Plug.Registry.
Tf.Type.Define(UsdTypedPrimLibraryBase)
