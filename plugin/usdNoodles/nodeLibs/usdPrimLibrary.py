#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

#
# pyre-strict

"""
USD Prim Node Library Implementation.

Unified library for all standard USD prim types, including UsdShade shaders.
Discovers concrete typed prim schemas from UsdSchemaRegistry at runtime
(``schemaGraphHints.concrete_prim_types``), and queries the Sdr (Shader Definition Registry) for
shader-specific node types and port introspection.

Standard USD plugin families (usdGeom, usdLux, usdMedia, usdRender, usdShade,
usdSkel, usdUI, usdVol, usdProc, usdPhysics) plus any other concrete typed prim
are all handled here: this is the generic, lowest-precedence catch-all. External
plugin libraries (discovered via plugInfo.json) still claim their own types first.
"""

from __future__ import annotations

from dataclasses import replace

from pxr import Tf, Usd

from UsdNoodles.model import intents

from .._schema_pin_names import populate_descriptor_pins
from ..schemaGraphHints import concrete_prim_types
from ..pinUtils import collect_links_for_prim
from .usdTypedPrimBase import UsdTypedPrimLibraryBase


def _get_all_shader_nodes(registry: object) -> list:
    """Get all shader node objects from the Sdr registry.

    Uses GetShaderNodesByFamily() which is the standard Sdr.Registry API
    for enumerating all registered shader nodes.

    Returns:
        List of Sdr shader node objects.
    """
    if hasattr(registry, "GetShaderNodesByFamily"):
        try:
            nodes = registry.GetShaderNodesByFamily()
            if nodes:
                return list(nodes)
        except TypeError:
            # Some versions require an explicit family argument
            pass

    return []


def _read_noodles_config(key: str, default: object) -> object:
    """Read a NoodlesConfig value, tolerating headless environments.

    ``NoodlesConfig`` no longer imports Qt (it delegates to an injected
    SettingsPort), but node and descriptor creation must work without a GUI
    (unit tests, batch tooling), so if the import fails fall back to the
    caller's default.
    """
    try:
        from ..noodlesConfig import NoodlesConfig
    except ImportError:
        return default

    return NoodlesConfig.get(key, default)


class UsdPrimLibrary(UsdTypedPrimLibraryBase):
    """
    Unified node library for standard USD prim types and UsdShade shaders.

    Discovers concrete typed prim schemas from UsdSchemaRegistry at runtime,
    grouped by the plugin that registers them. For Shader prims, additionally
    queries the Sdr (Shader Definition Registry) for port definitions and
    shader identifiers.
    """

    def __init__(self, enabled: bool = True) -> None:
        super().__init__(enabled)
        self._sdr_registry: object | None = None
        self._cached_sdr_families: list[str] | None = None
        self._cached_sdr_nodes: dict[str, list[dict[str, str]]] = {}

    def _get_sdr_registry(self) -> object:
        """Lazy-load the Sdr (Shader Definition Registry)."""
        if self._sdr_registry is None:
            from pxr import Sdr

            self._sdr_registry = Sdr.Registry()
        return self._sdr_registry

    def get_name(self) -> str:
        return "USD Prims"

    def get_families(self) -> list[str]:
        """Return schema plugin families merged with Sdr shader families."""
        # Schema plugin families (usdGeom, usdLux, usdShade, etc.)
        families: set[str] = set(concrete_prim_types())

        # Sdr shader families (UsdPreviewSurface, MaterialX, etc.)
        try:
            sdr = self._get_sdr_registry()
            for sdr_node in _get_all_shader_nodes(sdr):
                source_type = sdr_node.GetSourceType()
                if source_type:
                    families.add(source_type)
        except Exception:
            pass

        return sorted(families)

    def get_node_types(self, family: str) -> list[dict[str, str]]:
        """Return node types for a family, from the schema registry or Sdr."""
        # Concrete typed schemas first (covers standard and plugin prims)
        type_names = concrete_prim_types().get(family, ())
        if type_names:
            return [
                {"name": name, "identifier": name, "family": family}
                for name in type_names
            ]

        # Try Sdr (covers shader source-type families)
        if family in self._cached_sdr_nodes:
            return self._cached_sdr_nodes[family]

        try:
            sdr = self._get_sdr_registry()
            node_types = []
            for sdr_node in _get_all_shader_nodes(sdr):
                if sdr_node.GetSourceType() != family:
                    continue
                node_name = sdr_node.GetName()
                identifier = sdr_node.GetIdentifier()
                if not identifier:
                    identifier = node_name
                node_types.append(
                    {"name": node_name, "identifier": identifier, "family": family}
                )
            self._cached_sdr_nodes[family] = node_types
            return node_types
        except Exception:
            return []

    def can_handle_prim(self, prim: Usd.Prim) -> bool:
        # Generic catch-all: handle every valid prim. Registered at the lowest
        # precedence so any external plugInfo.json library still claims its own
        # types first (first-match-by-priority in the factory/registry).
        return bool(prim and prim.IsValid())

    def node_spec(self, stage: Usd.Stage, identifier: str) -> intents.NodeSpec:
        """Describe a USD typed prim or shader node; the Editor authors it.

        Concrete schema types (e.g. ``GeometryLight``, ``DomeLight``) take
        precedence over Sdr shader lookup. Several UsdLux light types are
        registered both as concrete typed schemas AND in the shader
        definition registry; without this precedence, the hotbox would
        create a ``Shader`` prim with ``info:id=GeometryLight`` instead of
        a proper typed ``GeometryLight``, causing pin discovery to see a
        shader with no schema-declared inputs.

        For identifiers that are *not* concrete schemas but *are* registered
        in Sdr (real shaders like ``UsdPreviewSurface``), describe a
        ``UsdShade.Shader`` prim with the proper ``info:id`` attribute.
        Otherwise fall back to the generic typed prim.
        """
        typed = super().node_spec(stage, identifier)
        schema_reg = Usd.SchemaRegistry()
        definition = schema_reg.FindConcretePrimDefinition(identifier)
        if definition is not None:
            return self._with_companion_schemas(typed, definition)

        # Not a concrete typed schema — check Sdr for shader identifiers.
        try:
            sdr = self._get_sdr_registry()
            sdr_node = sdr.GetShaderNodeByIdentifier(identifier)
            if sdr_node:
                return self._shader_node_spec(sdr_node)
        except Exception:
            pass

        # Fall back to the generic typed prim (the schema registry may
        # still discover the type lazily).
        return typed

    @staticmethod
    def _with_companion_schemas(spec, definition):
        """*spec* with the companion API schemas its type expects.

        In USD 24.11, ShadowAPI and ShapingAPI are standalone schemas — they
        don't declare ``apiSchemaAutoApplyTo`` and are not built-in on light
        types. They are prepended explicitly at the new spec so light nodes
        surface shadow and shaping pins. Read from the prim definition, since
        the new prim does not compose yet when they are authored. Extend
        the list below for other prim families.
        """
        applied = tuple(str(s) for s in definition.GetAppliedAPISchemas())
        if not any("LightAPI" in s for s in applied):
            return spec

        try:
            from pxr import UsdLux
        except ImportError:
            return spec

        return replace(
            spec,
            api_schemas=tuple(
                cls.__name__ for cls in (UsdLux.ShadowAPI, UsdLux.ShapingAPI)
            ),
            defined_schemas=applied,
        )

    @staticmethod
    def _shader_node_spec(sdr_node: object) -> intents.NodeSpec:
        """A ``UsdShade.Shader`` prim with ``info:id`` from Sdr."""
        shader_id = sdr_node.GetIdentifier()
        shader_name = sdr_node.GetName()
        return intents.NodeSpec(
            type_name="Shader",
            base_name=shader_name,
            attributes=(intents.NodeAttribute("info:id", "token", shader_id),),
            created=f"Created shader '{shader_name}' (id: {shader_id}) at {{path}}",
            failure="Error creating shader node",
        )

    def create_node_descriptor_from_prim(
        self, prim: Usd.Prim, stage: Usd.Stage
    ) -> dict[str, object] | None:
        """Create a node descriptor: Sdr for Shader prims, generic Python otherwise."""
        if not self.can_handle_prim(prim):
            return None

        if prim.GetTypeName() == "Shader":
            return self._shader_descriptor_from_prim(prim)

        # Non-shader: generic Python pin discovery, the single source of truth
        # shared with the renderer's get_schema_aware_pin_properties path.
        descriptor: dict[str, object] = {
            "primPath": prim.GetPath(),
            "inputPins": [],
            "outputPins": [],
            "inputPinTypes": {},
            "outputPinTypes": {},
            "uiStyle": _read_noodles_config("nodeRendererType", "default"),
            "renderer": None,
        }
        self._populate_descriptor_from_attributes(prim, descriptor)
        return descriptor

    def _shader_descriptor_from_prim(self, prim: Usd.Prim) -> dict[str, object]:
        """Build a descriptor for a Shader prim, querying Sdr for port definitions."""
        descriptor: dict[str, object] = {
            "primPath": prim.GetPath(),
            "inputPins": [],
            "outputPins": [],
            "inputPinTypes": {},
            "outputPinTypes": {},
            "uiStyle": _read_noodles_config("nodeRendererType", "default"),
            "renderer": None,
        }

        # Try Sdr-based introspection for richer port discovery
        shader_id_attr = prim.GetAttribute("info:id")
        if shader_id_attr and shader_id_attr.HasValue():
            shader_id = shader_id_attr.Get()
            try:
                sdr = self._get_sdr_registry()
                sdr_node = sdr.GetShaderNodeByIdentifier(shader_id)
                if sdr_node:
                    self._populate_descriptor_from_sdr(sdr_node, descriptor)
                    if descriptor["inputPins"] or descriptor["outputPins"]:
                        return descriptor
            except Exception as e:
                Tf.Warn(f"Failed to query Sdr for shader '{shader_id}': {e}")

        # Fall back to reading from USD attributes
        self._populate_descriptor_from_attributes(prim, descriptor)
        return descriptor

    @staticmethod
    def _populate_descriptor_from_sdr(
        sdr_node: object, descriptor: dict[str, object]
    ) -> None:
        """Populate descriptor input/output pins from Sdr shader definition."""
        UsdPrimLibrary._collect_sdr_ports(
            sdr_node,
            "Input",
            descriptor["inputPins"],
            descriptor["inputPinTypes"],
        )
        UsdPrimLibrary._collect_sdr_ports(
            sdr_node,
            "Output",
            descriptor["outputPins"],
            descriptor["outputPinTypes"],
        )

    @staticmethod
    def _collect_sdr_ports(
        sdr_node: object,
        direction: str,
        pins: list[str],
        pin_types: dict[str, str],
    ) -> None:
        """Collect port names and types from an Sdr node for a given direction."""
        try:
            names = getattr(sdr_node, f"Get{direction}Names")()
        except AttributeError:
            return

        getter = getattr(sdr_node, f"GetShader{direction}", None)
        if getter is None:
            return

        for name in names:
            try:
                sdr_prop = getter(name)
                if not sdr_prop:
                    continue
                pins.append(name)
                type_name = UsdPrimLibrary._extract_sdf_type_name(sdr_prop)
                if type_name:
                    pin_types[name] = type_name
            except Exception:
                pass

    @staticmethod
    def _extract_sdf_type_name(sdr_prop: object) -> str | None:
        """Extract the SdfType name string from an Sdr property, or None."""
        type_tuple = sdr_prop.GetTypeAsSdfType()
        if type_tuple and len(type_tuple) > 0 and type_tuple[0]:
            return str(type_tuple[0])
        return None

    @staticmethod
    def _populate_descriptor_from_attributes(
        prim: Usd.Prim, descriptor: dict[str, object]
    ) -> None:
        """Populate descriptor input/output pins from schema + authored attributes."""
        populate_descriptor_pins(
            prim,
            descriptor,
            check_port_type=True,
            hide_ui=bool(_read_noodles_config("hideUiNamespacePins", True)),
        )

    def get_links_for_prim(self, prim: Usd.Prim) -> list[dict[str, object]]:
        """Get all links via generic Python discovery (single source of truth)."""
        if not self.can_handle_prim(prim):
            return []
        return collect_links_for_prim(prim)


Tf.Type.Define(UsdPrimLibrary)
