#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The settings the editor reads every frame, cached off the config.

``ViewSettings`` holds the plain values ``GraphView._initCachedSettings``
used to copy onto the widget as ``_cached<Key>`` attributes (plan stage
5). Each is stored under its config key -- ``settings.linkLineWidth`` is
what ``NoodlesConfig.get("linkLineWidth", 12.0)`` returned at the last
``reload`` -- so the name a user sees in the preferences file is the
name the code reads. Paint caches built from settings (the value-cell
theme, the render config, glyph caches) stay with the canvas.
"""

# (config key, default) in the order the widget read them.
SETTINGS = (
    ("linkHoveredColor", [1.0, 1.0, 0.0, 1.0]),
    ("linkSelectedColor", [1.0, 1.0, 0.3, 1.0]),
    ("linkActiveColor", [0.0, 0.8, 1.0, 1.0]),
    ("linkHighlightedColor", [0.31, 0.78, 0.47, 1.0]),
    ("linkAttributeBaseColor", [0.31, 0.55, 0.86, 1.0]),
    ("linkRelationshipBaseColor", [0.78, 0.24, 0.24, 1.0]),
    ("nodeSelectedStrokeColor", [1.0, 1.0, 0.3, 1.0]),
    ("panAnimationSpeed", 18.0),
    # Link picking matches the drawn ribbon width (its visible 0.5 SDF
    # edge); see linkRenderer.findLinkUnderCursor.
    ("linkLineWidth", 12.0),
    ("portHitRadiusMultiplier", 1.5),
    ("frameInPrimTreeOnSelect", True),
    ("enableRenderProfiling", False),
    ("profilingPrintInterval", 60),
    ("nodeMarginV", 18.0),
    ("nodePinFontSize", 18.0),
    ("portRingThickness", 2.0),
    ("portConnectedFillColor", [0.7, 0.8, 0.0, 1.0]),
    ("portConnectedRingColor", [1.0, 1.0, 1.0, 0.0]),
    ("portDisconnectedFillColor", [0.235, 0.235, 0.235, 1.0]),
    ("portDisconnectedRingColor", [0.7, 0.8, 0.0, 1.0]),
    ("portHoverColor", [0.4, 0.7, 1.0, 1.0]),
    # Minimap overlay visibility. Off skips both the per-frame minimap
    # draw (which uploads a rect per node) and its mouse hit-testing.
    ("showMinimap", True),
    ("showAttributeValues", True),
    ("valueMinPixelHeight", 9.0),
    ("mungDragThresholdPx", 3.0),
    ("valueWriteMode", "auto"),
    ("valueFontScale", 0.9),
)

KEYS = tuple(key for key, _ in SETTINGS)

# The link colours a frame carries, in ``InteractionState.link_colors``
# order (hovered, selected, attribute base, relationship base, highlighted).
LINK_COLOR_KEYS = (
    "linkHoveredColor",
    "linkSelectedColor",
    "linkAttributeBaseColor",
    "linkRelationshipBaseColor",
    "linkHighlightedColor",
)


def link_colors(settings, defaults):
    """The configured link colours as float tuples, in frame order.

    A key ``settings`` lacks, or a value that is not a sequence of
    numbers, keeps its entry from ``defaults``.
    """
    colors = []
    for key, default in zip(LINK_COLOR_KEYS, defaults):
        value = getattr(settings, key, None) if settings is not None else None
        try:
            colors.append(tuple(float(c) for c in value))
        except Exception:
            colors.append(tuple(default))
    return tuple(colors)


def cached_name(key):
    """The widget attribute a key used to be cached under."""
    return "_cached" + key[0].upper() + key[1:]


class ViewSettings:
    """Per-frame settings, one attribute per config key."""

    __slots__ = KEYS

    def __init__(self, config=None):
        for key, default in SETTINGS:
            setattr(self, key, _copy(default))
        if config is not None:
            self.reload(config)

    def reload(self, config):
        """Re-read every key from ``config`` (anything with ``get(key, default)``)."""
        for key, default in SETTINGS:
            setattr(self, key, config.get(key, _copy(default)))

    def as_dict(self):
        return {key: getattr(self, key) for key in KEYS}


def _copy(value):
    return list(value) if isinstance(value, list) else value
