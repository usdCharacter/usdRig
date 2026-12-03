#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""What a prim type's schema tells the node graph about itself.

A schema plugin can put node-graph hints in its plugInfo.json type entry;
usdGenSchema writes a class's ``customData`` ``extraPlugInfo`` there. The
editor reads four keys, and none of them names a particular schema:

``nodeGraphIcon``
    Icon art, read by ``NodeFactory``.
``nodeGraphNode``
    Prims of this type are graph nodes wherever they sit on the stage, not
    only as root children. Their relationship targets come into the graph
    too, one hop and no further, so the links they draw land on nodes.
``nodeGraphGroup``
    Selecting a prim of this type selects its node children and their
    relationship targets, rather than the prim alone.
``nodeGraphCreatable``
    False keeps the type out of the create menu, for prims that only make
    sense authored elsewhere.

The nearest declaring type wins, so a subtype inherits its base's hints.
Everything here is pure USD reads -- no Qt, no native extension -- so it
imports headless.
"""

from __future__ import annotations

from collections import defaultdict
from functools import lru_cache

from pxr import Plug, Tf, Usd

NODE_KEY = "nodeGraphNode"
GROUP_KEY = "nodeGraphGroup"
CREATABLE_KEY = "nodeGraphCreatable"

# Active, loaded and not a class -- but not necessarily *defined*: a layer
# that only annotates a model writes its ancestors as ``over``, and the
# prims under an ``over`` are undefined while still holding typed data the
# graph should show.
_GRAPH_PREDICATE = Usd.PrimIsActive & Usd.PrimIsLoaded & ~Usd.PrimIsAbstract


@lru_cache(maxsize=None)
def _type_hint(type_name: str, key: str):
    """The value the nearest declaring schema type gives *key*, or None."""
    if not type_name:
        return None
    tf_type = Usd.SchemaRegistry.GetTypeFromSchemaTypeName(type_name)
    if tf_type.isUnknown:
        return None
    registry = Plug.Registry()
    for candidate in tf_type.GetAllAncestorTypes():
        plugin = registry.GetPluginForType(candidate)
        if not plugin:
            continue
        metadata = plugin.GetMetadataForType(candidate) or {}
        if key in metadata:
            return metadata[key]
    return None


def _truthy(value) -> bool:
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def is_graph_node(prim) -> bool:
    """True when *prim*'s type declares itself a node at any depth."""
    if not prim or not prim.IsValid():
        return False
    return _truthy(_type_hint(str(prim.GetTypeName()), NODE_KEY))


def is_graph_group(prim) -> bool:
    """True when selecting *prim* means selecting its members."""
    if not prim or not prim.IsValid():
        return False
    return _truthy(_type_hint(str(prim.GetTypeName()), GROUP_KEY))


def is_creatable(type_name: str) -> bool:
    """False only when the type's schema says it is not made in the graph."""
    value = _type_hint(type_name, CREATABLE_KEY)
    return True if value is None else _truthy(value)


def relationship_targets(prim) -> list:
    """The valid prims *prim*'s relationships target, in authored order."""
    stage = prim.GetStage()
    targets = []
    seen = set()
    for rel in prim.GetRelationships():
        for path in rel.GetForwardedTargets():
            prim_path = path.GetPrimPath()
            if prim_path in seen:
                continue
            target = stage.GetPrimAtPath(prim_path)
            if target and target.IsValid():
                seen.add(prim_path)
                targets.append(target)
    return targets


def _with_targets(nodes) -> list:
    """*nodes*, then every relationship target not already among them."""
    ordered = list(nodes)
    seen = {prim.GetPath() for prim in ordered}
    for prim in list(ordered):
        for target in relationship_targets(prim):
            if target.GetPath() not in seen:
                seen.add(target.GetPath())
                ordered.append(target)
    return ordered


def declared_graph_prims(stage) -> list:
    """Every declared node on *stage* and its one-hop relationship targets.

    Declared nodes come first, in stage order, so a group precedes its
    members; targets follow, each once.
    """
    if stage is None:
        return []
    nodes = [
        prim
        for prim in Usd.PrimRange.Stage(stage, _GRAPH_PREDICATE)
        if is_graph_node(prim)
    ]
    return _with_targets(nodes)


def group_members(group_prim) -> list:
    """A group, its declared node children, and their relationship targets.

    The targets are part of the answer: a member on its own says what it
    is, while the member next to the prim it points at is what the graph
    is for. Empty for a prim whose type is not a declared group.
    """
    if not is_graph_group(group_prim):
        return []
    members = [
        c for c in group_prim.GetFilteredChildren(_GRAPH_PREDICATE) if is_graph_node(c)
    ]
    return [group_prim] + _with_targets(members)


@lru_cache(maxsize=1)
def concrete_prim_types() -> dict:
    """Concrete typed schemas by plugin family, for the create menu.

    Abstract and API schemas are skipped, and so are types whose schema
    declares ``nodeGraphCreatable`` false. Families and the names in each
    are sorted. Cached for the session, like the schema registry itself.
    """
    families = defaultdict(list)
    registry = Plug.Registry()
    # Ask Plug rather than Tf: a codeless schema's type is declared from its
    # plugInfo, and Tf only lists it once something has asked for it.
    base = Tf.Type.FindByName("UsdSchemaBase")
    for tf_type in registry.GetAllDerivedTypes(base):
        if not Usd.SchemaRegistry.IsConcrete(tf_type):
            continue
        name = Usd.SchemaRegistry.GetSchemaTypeName(tf_type)
        if not name or not is_creatable(name):
            continue
        plugin = registry.GetPluginForType(tf_type)
        families[plugin.name if plugin else "Other"].append(name)
    return {family: tuple(sorted(names)) for family, names in sorted(families.items())}
