#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Public surface of the usdNoodles view-model layer.

GraphEditorViewModel, input events, Frame records, Region and TextMetrics. Imports the model and native.core; no Qt, OpenGL, pxr.Usdviewq or USD writes.

Only the names in ``__all__`` are public; the package ``__init__`` re-exports
exactly them and everything else lives under ``internal/``.
tools/usdNoodlesApi.json records each exported name and its parameter names,
and tools/check_graphview_layers.py fails when the two drift apart.

The view model (plan stage 5): ``GraphEditorViewModel`` owns the camera,
selection, gesture state, display toggles, per-frame settings
(``settings``, keyed by ``SETTING_KEYS``) and keymap, and builds frames. Input arrives as
``InputEvent``s (``EventKind``, ``Button``, ``Modifier``) mapped through a
``Keymap``; measuring goes through ``TextMetrics`` and ``Region``.

The frame: ``FrameBuilder`` pins one immutable ``Frame`` per paint from
the records below; ``Frame.hit`` returns a ``Hit``; ``find_node`` and
``find_link`` look records up by identity, and ``build_link_record``
detaches one live link (the canvas uses it for the link being dragged). Gesture machines and state
bags stay internal. ``ProfileSection`` times a named section into a profiler
(the canvas' render profiler) for the paint passes and the graph handlers.
``session_natives()`` makes the native helpers (animator, spatial index,
drag link, link selection mode) the api layer composes a session with;
``link_selection_modes()`` is the selection-mode enum a host's menu offers.
"""

from .internal.editor import GraphEditorViewModel
from .internal.frame.builder import FrameBuilder, build_link_record
from .internal.frame.hit import Frame, find_link, find_node
from .internal.frame.records import (
    AnimationOutputs,
    FlashRecord,
    GlyphInputs,
    Hit,
    HitCandidates,
    HitParams,
    HotboxRecord,
    InteractionState,
    LinkHitCandidate,
    LinkId,
    LinkRecord,
    NodeHitCandidate,
    NodeRecord,
    OverlayState,
    PanAnim,
    PopupRecord,
    PortRecord,
    TemporaryLinkRecord,
    TransformFrameInputs,
    TransformOffset,
    ValueCellCandidate,
    ValueEditorRecord,
    ValueInput,
    Viewport,
    link_id_for,
    link_id_from_key,
)
from .internal.input import Button, EventKind, InputEvent, Keymap, Modifier
from .internal.metrics import Region, TextMetrics
from .internal.natives import link_selection_modes, session_natives
from .internal.profiling import ProfileSection

__all__ = [
    "AnimationOutputs",
    "Button",
    "EventKind",
    "FlashRecord",
    "Frame",
    "FrameBuilder",
    "GlyphInputs",
    "GraphEditorViewModel",
    "Hit",
    "HitCandidates",
    "HitParams",
    "HotboxRecord",
    "InputEvent",
    "InteractionState",
    "Keymap",
    "LinkHitCandidate",
    "LinkId",
    "LinkRecord",
    "Modifier",
    "NodeHitCandidate",
    "NodeRecord",
    "OverlayState",
    "PanAnim",
    "PopupRecord",
    "PortRecord",
    "ProfileSection",
    "Region",
    "TemporaryLinkRecord",
    "TextMetrics",
    "TransformFrameInputs",
    "TransformOffset",
    "ValueCellCandidate",
    "ValueEditorRecord",
    "ValueInput",
    "Viewport",
    "build_link_record",
    "find_link",
    "find_node",
    "link_id_for",
    "link_id_from_key",
    "link_selection_modes",
    "session_natives",
]
