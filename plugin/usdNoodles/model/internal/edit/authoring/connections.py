#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Links as authored list ops: attribute connections and relationship targets.

``prepare_connection`` resolves one link to the property specs that carry it
(nothing authored); ``write_connection`` adds or removes the endpoint in that
spec's list op. The ``Connect``, ``Disconnect``, ``Replace``, ``Reconnect``
and ``Delete`` handlers journal the layers before writing.
"""

from functools import partial

from pxr import Sdf, Usd

from ..journal import LIST_FIELDS, EditSite


def _prim_path(node_id):
    """The prim-path half of a node id (``/Prim#pin`` -> ``/Prim``)."""
    return node_id.split("#", 1)[0]


def prepare_connection(stage, ends, create, library_for, *, removal_target=None):
    """The list-op writes that add (*create*) or remove one link.

    Each write is ``(site, spec path, endpoint, field, factory, create)``:
    the edit site it was mapped at, the property spec path in that layer,
    the mapped endpoint, ``targetPaths`` or ``connectionPaths``, a factory
    that creates the property spec when the layer has none, and the
    direction. *library_for* answers the node library handling a prim; a
    removal without owner metadata asks it which properties hold the link.
    Raises RuntimeError when the link cannot be resolved; nothing is
    authored here.
    """
    source = stage.GetPrimAtPath(_prim_path(ends.source_id))
    dest = stage.GetPrimAtPath(_prim_path(ends.target_id))
    if ((create and (not source or not dest)) or
            any(prim and prim.IsInstanceProxy() for prim in (source, dest))):
        raise RuntimeError('Invalid USD connection endpoints')
    target = stage.GetEditTarget()
    source_path = Sdf.Path(_prim_path(ends.source_id))
    dest_path = Sdf.Path(_prim_path(ends.target_id))
    sp, tp = ends.source_port, ends.target_port
    sn, tn = ends.source_property_name, ends.target_property_name
    if not create and ends.owner_property:
        owner = Sdf.Path(ends.owner_property)
        prop = (stage.GetRelationshipAtPath(owner) if ends.relationship else
                stage.GetAttributeAtPath(owner))
        if not prop:
            raise RuntimeError(f'Connection owner not found: {owner}')
        other, name = ((source_path, sn) if owner.GetPrimPath() == dest_path else
                       (dest_path, tn))
        endpoint = other.AppendProperty(name) if name else other
        paths = prop.GetTargets() if ends.relationship else prop.GetConnections()
        changes = ((prop, (endpoint,)),) if endpoint in paths else ()
    else:
        library = library_for(dest if dest else source)
        if not library:
            raise RuntimeError('No library handles the connection endpoints')
        if create:
            for prim, name, other, port, prop, is_input in (
                    (source, sn or sp, dest, tp, tn, True),
                    (dest, tn or tp, source, sp, sn, False)):
                rel = prim.GetRelationship(name) if name else None
                if rel:
                    path = library._resolve_endpoint_path(other, port, prop, is_input=is_input)
                    changes = ((rel, (path,)),)
                    break
            else:
                a = source.GetAttribute(sn) if sn else library._resolve_attr(source, sp, False)
                b = dest.GetAttribute(tn) if tn else library._resolve_attr(dest, tp, True)
                if not a or not b:
                    raise RuntimeError('Failed to resolve connection attributes')
                changes = ((b, (a.GetPath(),)),)
        elif source and dest:
            changes = library.prepare_connection_removal(
                source, sp, dest, tp, source_property_name=sn, target_property_name=tn)
        else:
            changes = ()
    if not changes:
        raise RuntimeError('Connection not found in USD')
    writes = []
    for prop, paths in changes:
        relationship = isinstance(prop, Usd.Relationship)
        field = 'targetPaths' if relationship else 'connectionPaths'
        for endpoint in paths:
            if not relationship and not create:
                owner_is_dest = prop.GetPrim() == dest
                owner_name, other_name = (tn, sn) if owner_is_dest else (sn, tn)
                if (owner_name and prop.GetName() != owner_name or
                        other_name and endpoint.name != other_name):
                    continue
            path = prop.GetPath()
            edit_target = removal_target or target
            if not create and removal_target is None:
                for spec in prop.GetPropertyStack():
                    if not spec.HasInfo(field):
                        continue
                    candidate = (target if target.GetLayer() == spec.layer else
                                 stage.GetEditTargetForLocalLayer(spec.layer)
                                 if stage.HasLocalLayer(spec.layer) else None)
                    if candidate is None or candidate.MapToSpecPath(path) != spec.path:
                        continue
                    mapped = candidate.MapToSpecPath(endpoint).StripAllVariantSelections()
                    op = spec.GetInfo(field)
                    if mapped in (*op.explicitItems, *op.addedItems,
                                  *op.prependedItems, *op.appendedItems):
                        edit_target = candidate
                        break
            site = EditSite.capture(stage, edit_target, (path, endpoint))
            mapped_path, mapped_endpoint = (pair[1] for pair in site.paths)
            layer = edit_target.GetLayer()
            factory = (partial(Sdf.CreateRelationshipInLayer, layer, mapped_path,
                               Sdf.VariabilityUniform, prop.IsCustom()) if relationship else
                       partial(Sdf.CreatePrimAttributeInLayer, layer, mapped_path,
                               prop.GetTypeName(), prop.GetVariability(), prop.IsCustom()))
            writes.append((site, mapped_path, mapped_endpoint.StripAllVariantSelections(),
                           field, factory, create))
    if not writes:
        raise RuntimeError('Connection not found at the specified properties')
    return writes


def write_connection(write):
    """Author one prepared list-op write."""
    site, path, endpoint, field, factory, create = write
    layer = site.target.GetLayer()
    spec = layer.GetObjectAtPath(path) or factory()
    if not spec:
        raise RuntimeError(f'Cannot edit {path}')
    proxy = getattr(spec, LIST_FIELDS[field])
    if not create:
        proxy.Remove(endpoint)
    elif proxy.isExplicit:
        if endpoint not in proxy.explicitItems:
            proxy.explicitItems = [*proxy.explicitItems, endpoint]
    else:
        if endpoint in proxy.deletedItems:
            proxy.deletedItems = [p for p in proxy.deletedItems if p != endpoint]
        if all(endpoint not in bucket for bucket in
               (proxy.addedItems, proxy.prependedItems, proxy.appendedItems)):
            proxy.prependedItems = [*proxy.prependedItems, endpoint]
