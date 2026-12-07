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

The graph handlers (plan stage 6): ``SessionHandlers`` binds the handler
functions (stage lifecycle and reconcile, editing, selection, graph and
value-row layout, connection records, picking and gestures) under the
session's method names; the api layer's ``EditorSession`` derives from it.
The canvas drives the gesture cores through ``gesture_*`` (each dispatches
its intent through the session's command registry), deletes through
``delete_selection``, persists a title fold with ``persist_title_fold``,
closes the stage lifecycle with ``close_stage_lifecycle`` and fills the
creation hotbox's schema rows from ``api_schema_hotbox_items``;
``is_relationship_pin`` tells a relationship port's name apart.
``value_cell`` re-exports the model's value-cell geometry and theme module
for the view's passes.

``SessionView(session)`` is the view's whole surface onto its session:
the canvas and its event and paint code reach every private session
name through it (the layer checker counts any they still spell), and it
carries the pxr helpers the event code needs (``world_point``,
``warn``, ``status``) so the view imports no pxr.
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
    PortHighlightRecord,
    PortRecord,
    StickerRecord,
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
from .internal.session_view import SessionView
from UsdNoodles.model import value_cell
from .internal.handlers import (
    SessionHandlers,
    api_schema_hotbox_items,
    close_stage_lifecycle,
    delete_selection,
    gesture_begin_marquee,
    gesture_begin_node_drag,
    gesture_finish_marquee,
    gesture_finish_node_drag,
    gesture_pan,
    gesture_update_marquee,
    gesture_update_node_drag,
    gesture_zoom,
    is_relationship_pin,
    persist_title_fold,
)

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
    "PortHighlightRecord",
    "PortRecord",
    "ProfileSection",
    "Region",
    "SessionHandlers",
    "SessionView",
    "StickerRecord",
    "TemporaryLinkRecord",
    "TextMetrics",
    "TransformFrameInputs",
    "TransformOffset",
    "ValueCellCandidate",
    "ValueEditorRecord",
    "ValueInput",
    "Viewport",
    "api_schema_hotbox_items",
    "build_link_record",
    "close_stage_lifecycle",
    "delete_selection",
    "find_link",
    "find_node",
    "gesture_begin_marquee",
    "gesture_begin_node_drag",
    "gesture_finish_marquee",
    "gesture_finish_node_drag",
    "gesture_pan",
    "gesture_update_marquee",
    "gesture_update_node_drag",
    "gesture_zoom",
    "is_relationship_pin",
    "link_id_for",
    "link_id_from_key",
    "link_selection_modes",
    "persist_title_fold",
    "session_natives",
    "value_cell",
]
