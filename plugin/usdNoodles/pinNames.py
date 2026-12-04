#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

# pyre-strict
"""Pin-name rules shared by pin discovery and link discovery.

Direction hints (``inputs:``/``outputs:`` and their short forms), hidden pin
namespaces and the relationship pin sets. ``pinUtils`` and
``_schema_pin_names`` both build on these, so they live below both of them
and import nothing from the package.
"""

from __future__ import annotations


_RELATIONSHIP_INPUT_PINS: frozenset[str] = frozenset({"sources"})
# Relationship properties are displayed as outgoing authoring pins in the UI.
# Keep `sources` in the input set for backwards-compatible target-side edits.
_RELATIONSHIP_OUTPUT_PINS: frozenset[str] = frozenset({"sources", "affects"})
# Relationship authoring should preserve all authored targets for both
# constraint source/affect lists when users add links interactively.
_RELATIONSHIP_MULTI_TARGET_INPUT_PINS: frozenset[str] = frozenset(
    {"sources", "affects"}
)

# Direction-hint namespaces. The trailing ':' makes each prefix an exact
# namespace-token match: "internal:foo".startswith("in:") is False because the
# character after "in" is "t", not ":". The three spellings per side are
# mutually unambiguous for the same reason, so tuple order is irrelevant.
_INPUT_HINT_PREFIXES: tuple[str, ...] = ("inputs:", "input:", "in:")
_OUTPUT_HINT_PREFIXES: tuple[str, ...] = ("outputs:", "output:", "out:")


_HIDDEN_PIN_NAMESPACES: tuple[str, ...] = ("ui:",)


def split_direction_hint(name: str) -> tuple[str | None, str]:
    """Split a property name into its direction hint and the remaining name.

    Returns ``("input" | "output" | None, stripped_name)``.  ``None`` means the
    name carries no direction hint (it is bare or uses some other namespace), in
    which case ``stripped_name`` is the original name unchanged.
    """
    for prefix in _INPUT_HINT_PREFIXES:
        if name.startswith(prefix):
            return ("input", name[len(prefix) :])
    for prefix in _OUTPUT_HINT_PREFIXES:
        if name.startswith(prefix):
            return ("output", name[len(prefix) :])
    return (None, name)


def is_hidden_namespace_pin(name: str, *, hide_ui: bool) -> bool:
    """True when ``name`` is in a namespace hidden from pins (when ``hide_ui``)."""
    return hide_ui and name.startswith(_HIDDEN_PIN_NAMESPACES)


def direction_hint_candidate_names(port_name: str, *, is_input: bool) -> list[str]:
    """Ordered USD attribute-name candidates for a pin's ``port_name`` on a side.

    Each direction-hint prefix for the side is applied (``inputs:``/``input:``/
    ``in:`` for inputs, ``outputs:``/``output:``/``out:`` for outputs), followed
    by the bare ``port_name`` itself. The bare form also resolves namespaced
    pins whose full name was kept (e.g. ``rig1:space``); for those the prefixed
    forms are skipped, since ``inputs:rig1:space`` is never a real attribute.
    """
    prefixes = _INPUT_HINT_PREFIXES if is_input else _OUTPUT_HINT_PREFIXES
    candidates: list[str] = []
    if ":" not in port_name:
        candidates.extend(f"{prefix}{port_name}" for prefix in prefixes)
    candidates.append(port_name)
    return candidates


def is_relationship_input_pin(pin_name: str) -> bool:
    return pin_name in _RELATIONSHIP_INPUT_PINS


def is_relationship_output_pin(pin_name: str) -> bool:
    return pin_name in _RELATIONSHIP_OUTPUT_PINS


def is_relationship_pin(pin_name: str) -> bool:
    return is_relationship_input_pin(pin_name) or is_relationship_output_pin(pin_name)


def is_multi_target_relationship_input_pin(pin_name: str) -> bool:
    return pin_name in _RELATIONSHIP_MULTI_TARGET_INPUT_PINS
