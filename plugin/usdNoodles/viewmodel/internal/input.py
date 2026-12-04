#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Toolkit-free input: events the view model handles and the keymap.

A canvas translates its toolkit's events (Qt's, a test's) into
``InputEvent`` records and hands them to
``GraphEditorViewModel.handle``. Positions are screen-space pixels with
the origin at the canvas's top-left corner; keys are named the way a
key-sequence string names them ("L", "Escape", "[", "Delete").
"""

from __future__ import annotations

import enum
from dataclasses import dataclass, field


class EventKind(enum.Enum):
    PRESS = "press"
    MOVE = "move"
    RELEASE = "release"
    WHEEL = "wheel"
    KEY_PRESS = "key_press"
    KEY_RELEASE = "key_release"
    RESIZE = "resize"


class Button(enum.Enum):
    NONE = "none"
    LEFT = "left"
    MIDDLE = "middle"
    RIGHT = "right"


class Modifier(enum.Enum):
    SHIFT = "Shift"
    CTRL = "Ctrl"
    ALT = "Alt"
    META = "Meta"


@dataclass(frozen=True)
class InputEvent:
    """One toolkit-neutral input event.

    ``position`` is screen space; ``delta`` is the wheel's angle delta
    (120 per notch) for ``WHEEL`` and the new ``(width, height)`` for
    ``RESIZE``; ``key`` names the key for ``KEY_PRESS``/``KEY_RELEASE``.
    """

    kind: EventKind
    position: tuple = (0.0, 0.0)
    button: Button = Button.NONE
    modifiers: frozenset = field(default_factory=frozenset)
    delta: tuple = (0.0, 0.0)
    key: str = ""

    def __post_init__(self):
        object.__setattr__(self, "position", (float(self.position[0]), float(self.position[1])))
        object.__setattr__(self, "delta", (float(self.delta[0]), float(self.delta[1])))
        object.__setattr__(self, "modifiers", frozenset(self.modifiers))

    @property
    def ctrl(self):
        return Modifier.CTRL in self.modifiers

    @property
    def shift(self):
        return Modifier.SHIFT in self.modifiers


# The editor's default shortcuts (noodlesSettings "shortcuts", which the
# preferences dialog edits) plus the fixed keys keyPressEvent handles.
DEFAULT_SHORTCUTS = (
    ("toggleLinks", "Ctrl+Shift+L"),
    ("toggleNodes", "Ctrl+Shift+N"),
    ("toggleText", "Ctrl+Shift+T"),
    ("toggleLinkDimming", "G"),
    ("selectAll", "Ctrl+A"),
    ("clearSelection", "Escape"),
    ("frameAll", "Ctrl+Shift+F"),
    ("frameSelection", "F"),
    ("frameWithConnections", "Shift+F"),
    ("navigateBackward", "["),
    ("navigateForward", "]"),
    ("removeFromGraph", "D"),
    ("addFromPrimTree", "A"),
)
FIXED_SHORTCUTS = (
    ("deleteSelection", "Delete"),
    ("deleteSelection", "Backspace"),
    ("autoLayout", "L"),
    ("autoLayout", "Shift+L"),
    ("undo", "Ctrl+Z"),
    ("redo", "Ctrl+Shift+Z"),
    ("redo", "Ctrl+Y"),
)


def parse_sequence(text):
    """``"Ctrl+Shift+L"`` -> ``("L", frozenset({CTRL, SHIFT}))``.

    The last ``+``-separated part is the key, so ``"Ctrl++"`` names "+".
    """
    text = str(text or "").strip()
    if not text:
        return None
    if text.endswith("++"):
        head, key = text[:-2], "+"
    elif "+" in text:
        head, key = text.rsplit("+", 1)
    else:
        head, key = "", text
    modifiers = set()
    for part in head.split("+") if head else ():
        name = part.strip().capitalize()
        if name == "Control":
            name = "Ctrl"
        modifiers.add(Modifier(name))
    return (key.upper() if len(key) == 1 else key, frozenset(modifiers))


class Keymap:
    """Key sequences to action names; one action may have several keys."""

    def __init__(self, bindings=()):
        self._actions = {}
        for action, sequence in bindings:
            self.bind(action, sequence)

    @classmethod
    def defaults(cls):
        return cls(DEFAULT_SHORTCUTS + FIXED_SHORTCUTS)

    @classmethod
    def from_settings(cls, config):
        """Defaults, with each configurable shortcut read from ``config``.

        ``config.get("shortcutToggleLinks", default)`` names the sequence;
        an empty sequence unbinds the action.
        """
        bindings = []
        for action, default in DEFAULT_SHORTCUTS:
            key = "shortcut" + action[0].upper() + action[1:]
            bindings.append((action, config.get(key, default)))
        return cls(tuple(bindings) + FIXED_SHORTCUTS)

    def bind(self, action, sequence):
        parsed = parse_sequence(sequence)
        if parsed is not None:
            self._actions[parsed] = action

    def action_for(self, key, modifiers=frozenset()):
        """The action bound to ``key`` with exactly ``modifiers``, or None."""
        name = key.upper() if len(key) == 1 else key
        return self._actions.get((name, frozenset(modifiers)))

    def bindings(self):
        return dict(self._actions)
