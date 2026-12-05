#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Link identity shared by the graph state, selection, intents and editing.

``LinkKey`` is the one definition of a link's identity: canonical endpoint
ids/pins plus the property identity and, for unresolved ends, the dangling
id, without row/index or address. Two derivations build it from a live link:

``link_key_for`` is the graph state's key (``GraphModelState``
journals, ``ChangeSet`` link entries, ``LinkRecord.key``): the owning ``propertyName`` as given
("" for plain attribute links) and the endpoint ports as drawn.

``LinkKey.from_link`` is the selection and edit key: it resolves the owning
property to ``owner.property`` (falling back to the endpoint property name
or the first direction-hint candidate for the port), prefers authored
property names over drawn ports and prefers the data-side node ids.

It sits at the bottom of the model layer, below the graph state and the
document, and the rest of the editor imports it from ``UsdNoodles.model``.
"""

from dataclasses import dataclass

from UsdNoodles.pinNames import direction_hint_candidate_names


KIND_ATTRIBUTE = "attribute"
KIND_RELATIONSHIP = "relationship"


@dataclass(frozen=True, slots=True)
class LinkKey:
    """Canonical identity of one link, without row/index or address.

    ``kind`` is ``KIND_ATTRIBUTE`` or ``KIND_RELATIONSHIP``;
    ``owner_property`` is the owning property ("" when there is none);
    ``dangling_id`` is the unresolved end's node id for dangling links and
    "" for complete ones.
    """

    kind: str
    owner_property: str
    source_id: str
    source_pin: str
    target_id: str
    target_pin: str
    dangling_id: str = ""

    @classmethod
    def from_link(cls, link):
        """The selection/edit key for ``link`` (see the module docstring)."""
        source = str(getattr(link, 'data_sourceNodeId', '') or link.sourceNodeId)
        target = str(getattr(link, 'data_targetNodeId', '') or link.targetNodeId)
        is_input = getattr(link, 'is_input_link', False)
        relationship = getattr(link, 'is_relationship_link', False)
        owner = str(getattr(link, 'propertyOwnerNodeId', '') or
                    (target if is_input else source))
        name = str(getattr(link, 'propertyName', ''))
        if not name:
            endpoint = 'target' if is_input else 'source'
            name = str(getattr(link, endpoint + 'PropertyName', ''))
        if not name:
            port = str(link.targetPort if is_input else link.sourcePort)
            name = direction_hint_candidate_names(port, is_input=is_input)[0] if port else ''
        dangling = ''
        if getattr(link, 'isDangling', False):
            missing_source = getattr(link, 'danglingDirection', '') == 'input'
            dangling = (source if missing_source else target) or (
                'source' if missing_source else 'target'
            )
        return cls(KIND_RELATIONSHIP if relationship else KIND_ATTRIBUTE,
                   f'{owner}.{name}' if owner and name else '',
                   source, str(getattr(link, 'sourcePropertyName', '') or link.sourcePort),
                   target, str(getattr(link, 'targetPropertyName', '') or link.targetPort),
                   dangling)


def link_key_for(link):
    """The graph-state key for ``link`` (see the module docstring)."""
    if getattr(link, "is_relationship_link", False):
        kind = KIND_RELATIONSHIP
    else:
        kind = KIND_ATTRIBUTE
    dangling_id = ""
    if getattr(link, "isDangling", False):
        if getattr(link, "danglingDirection", "") == "output":
            dangling_id = str(link.targetNodeId)
        else:
            dangling_id = str(link.sourceNodeId)
    return LinkKey(
        kind=kind,
        owner_property=str(getattr(link, "propertyName", "") or ""),
        source_id=str(link.sourceNodeId),
        source_pin=str(link.sourcePort),
        target_id=str(link.targetNodeId),
        target_pin=str(link.targetPort),
        dangling_id=dangling_id,
    )
