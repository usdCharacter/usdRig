#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Ports: what the editor asks of the application that hosts it.

The host implements each port (host/usdview/ holds the usdview adapters)
and tests pass fakes, so nothing below the host reaches for usdview. Each
protocol lists exactly the calls the editor makes today; a new call is a
reviewed change to tools/usdNoodlesApi.json.
"""

from typing import Any, Callable, Iterable, Optional, Protocol


class SettingsPort(Protocol):
    """Editor settings by key. ``NoodlesConfig`` delegates to the injected one."""

    def get(self, key: str, default: Any = None) -> Any:
        """The stored value for *key*, or *default* when the key is unknown."""
        ...

    def set(self, key: str, value: Any) -> bool:
        """Store *value*; False when *key* is not a known setting."""
        ...

    def save(self) -> None:
        """Persist the stored values."""
        ...

    def source(self) -> Any:
        """The object the preference dialogs edit, or None when there is none."""
        ...


class StagePort(Protocol):
    """The stage the host shows and the time it shows it at.

    Read when asked, never cached: the host may replace its stage at any
    time, and a closed editor must not ask at all.
    """

    def stage(self) -> Any:
        """The host's current stage, or None when it shows none."""
        ...

    def frame(self) -> Any:
        """The host's current time (a ``Usd.TimeCode`` or a number)."""
        ...


class HistoryPort(Protocol):
    """An external undo history serving one stage.

    ``undoHistory.set_history_backend(fn)`` installs ``fn(stage)``, which
    answers a HistoryPort or None (None: the editor keeps its own lists).
    """

    def Push(self, description: str, do_func: Callable[..., Any],
             undo_func: Callable[..., Any], edit_target: Any,
             view_ref: Callable[[], Any]) -> None:
        ...

    def Undo(self) -> None:
        ...

    def Redo(self) -> None:
        ...

    def CanUndo(self) -> bool:
        ...

    def CanRedo(self) -> bool:
        ...

    def UndoText(self) -> str:
        ...

    def RedoText(self) -> str:
        ...

    def AddReloadListener(self, fn: Callable[[], None]) -> Any:
        """Call *fn* after each replay; answers a token that keeps it registered."""
        ...

    def IsReplaying(self) -> bool:
        ...


class EditTargetPort(Protocol):
    """Hears that the stage's edit target will not keep its edits on save."""

    def warn(self, message: str) -> None:
        ...


class SelectionSink(Protocol):
    """The host's own selection (usdview's prim tree), which the graph mirrors.

    Prims and properties are the host's handles for the paths the graph
    selects; the sink only reads and replaces the host's selection.
    """

    def available(self) -> bool:
        """True while the host has a selection to read and write."""
        ...

    def prims(self) -> Iterable[Any]:
        """The host's selected prims, in its order (may repeat a prim)."""
        ...

    def props(self) -> Iterable[Any]:
        """The host's selected properties."""
        ...

    def focus_prim(self) -> Optional[Any]:
        """The prim the host treats as primary, or None."""
        ...

    def show_prims(self, prims: Iterable[Any]) -> None:
        """Replace the host's prim selection with *prims*, in one batch."""
        ...

    def show_props(self, props: Iterable[Any]) -> None:
        """Replace the host's property selection with *props*, in one batch."""
        ...

    def reveal(self, prim: Any) -> None:
        """Scroll the host's tree to *prim*; does nothing when it cannot."""
        ...
