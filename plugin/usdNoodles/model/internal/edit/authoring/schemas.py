#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Apply and remove applied API schemas on one prim.

The catalog, instance-name and presence checks are reads and stay in
``UsdNoodles.apiSchemas``; these three author, so the ``Schema`` intent's
handler is their production caller.
"""

from pxr import Tf

from UsdNoodles.apiSchemas import (
    ALREADY_PRESENT,
    APPLIED,
    SKIPPED,
    _terse,
    has_applied_schema,
    is_multiple_apply,
    make_instance_name,
)


def apply_named(prim, identifier, instanceName=""):
    """Apply *identifier* to *prim* using an already chosen instance name.

    Used for redo, where reusing the original instance name matters. Callers
    authoring a schema for the first time should use apply_to_prim instead.

    Args:
        prim: Target prim.
        identifier: Schema identifier.
        instanceName: Instance name for multiple-apply schemas, "" otherwise.

    Returns:
        (str, str): One of APPLIED / ALREADY_PRESENT / SKIPPED, and the reason
        when the prim was skipped.
    """
    if not prim or not prim.IsValid():
        return SKIPPED, "invalid prim"

    if has_applied_schema(prim, identifier, instanceName):
        return ALREADY_PRESENT, ""

    try:
        # CanApplyAPI has to be consulted explicitly: ApplyAPI itself does not
        # enforce canOnlyApplyTo and will happily author a schema onto a prim
        # type the schema forbids.
        if instanceName:
            allowed = prim.CanApplyAPI(identifier, instanceName)
        else:
            allowed = prim.CanApplyAPI(identifier)
        if not allowed:
            return SKIPPED, allowed.whyNot or "not applicable to this prim"

        if instanceName:
            applied = prim.ApplyAPI(identifier, instanceName)
        else:
            applied = prim.ApplyAPI(identifier)
    except Tf.ErrorException as e:
        return SKIPPED, _terse(e)

    if not applied:
        return SKIPPED, "ApplyAPI failed"
    return APPLIED, ""


def apply_to_prim(prim, identifier):
    """Apply *identifier* to *prim*, choosing an instance name if one is needed.

    Args:
        prim: Target prim.
        identifier: Schema identifier.

    Returns:
        (str, str, str): One of APPLIED / ALREADY_PRESENT / SKIPPED, the
        instance name used ("" for single-apply schemas), and the reason when
        the prim was skipped.
    """
    if not prim or not prim.IsValid():
        return SKIPPED, "", "invalid prim"

    instanceName = ""
    if is_multiple_apply(identifier):
        instanceName = make_instance_name(prim, identifier)
        if not instanceName:
            return SKIPPED, "", "no unused instance name available"

    status, reason = apply_named(prim, identifier, instanceName)
    return status, instanceName, reason


def remove_from_prim(prim, identifier, instanceName=""):
    """Remove a previously applied API schema. Used to undo apply_to_prim."""
    if not prim or not prim.IsValid():
        return False

    try:
        if instanceName:
            return bool(prim.RemoveAPI(identifier, instanceName))
        return bool(prim.RemoveAPI(identifier))
    except Tf.ErrorException as e:
        Tf.Warn(f"Failed to remove {identifier} from {prim.GetPath()}: {e}")
        return False
