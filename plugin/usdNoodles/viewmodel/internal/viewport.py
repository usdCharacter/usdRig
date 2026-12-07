#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The camera: zoom, pan, the pan animation and the canvas size.

``ViewportState`` owns what ``GraphView.zoom``/``panX``/``panY`` and the
pan animators used to hold on the widget. The math is the widget's,
moved without change: ``zoom_around`` is ``_zoomAroundPoint``,
``center_on`` is ``_centerOnNode``, ``settle_pan`` is
``_updatePanAnimation`` and ``frame_bounds`` is ``_frameNodeBounds``.
Bounds are plain ``(min_x, min_y, max_x, max_y)`` tuples; nothing here
reads Qt or USD.
"""

from __future__ import annotations

import math

from .frame.records import PanAnim, Viewport

# Pan completion snap, world units (the widget's _updatePanAnimation rule).
PAN_SNAP_WORLD = 0.5


class AnimatedValue:
    """A pure-Python stand-in for a native ``AnimatableProperty``.

    Holds ``current``/``target``/``speed`` and eases ``current`` toward
    ``target`` exponentially in ``step``. A view model built with the
    widget's native animator uses the animator's properties instead, so
    the widget's one ``Animator.update`` keeps advancing them.
    """

    def __init__(self, speed=1.0, value=0.0):
        self.speed = speed
        self.target = value
        self.current = value

    def step(self, dt):
        try:
            rate = 1.0 - math.exp(-float(self.speed) * max(float(dt), 0.0))
        except Exception:
            rate = 1.0
        self.current += (self.target - self.current) * rate


def animated(animator, speed, value):
    """One animated value: native when an animator is given, else Python."""
    if animator is None:
        return AnimatedValue(speed, value)
    prop = animator.addProperty()
    prop.speed = speed
    prop.target = value
    prop.current = value
    return prop


class ViewportState:
    """Zoom and pan of the graph camera: world = screen / zoom + pan."""

    def __init__(self, animator=None, pan_speed=18.0):
        self.zoom = 1.0
        self.pan_x = 0.0
        self.pan_y = 0.0
        self.width = 0.0
        self.height = 0.0
        self.pan_x_anim = animated(animator, pan_speed, 0.0)
        self.pan_y_anim = animated(animator, pan_speed, 0.0)
        self.pan_animating = False

    def resize(self, width, height):
        """Record the canvas size in screen pixels."""
        self.width = float(width)
        self.height = float(height)

    def screen_to_world(self, point):
        zoom = self.zoom if self.zoom else 1.0
        return (point[0] / zoom + self.pan_x, point[1] / zoom + self.pan_y)

    def world_to_screen(self, point):
        zoom = self.zoom if self.zoom else 1.0
        return ((point[0] - self.pan_x) * zoom, (point[1] - self.pan_y) * zoom)

    def visible_bounds(self):
        """What the camera shows, as world ``(min_x, min_y, max_x, max_y)``."""
        zoom = self.zoom if self.zoom else 1.0
        return (self.pan_x, self.pan_y,
                self.pan_x + self.width / zoom, self.pan_y + self.height / zoom)

    def pan_by(self, dx, dy):
        """Pan by a screen-space pixel delta (a middle or space drag)."""
        self.pan_x -= dx / self.zoom
        self.pan_y -= dy / self.zoom

    def zoom_limits(self, graph_bounds=None):
        """``(min_zoom, max_zoom)`` for the canvas size and graph bounds.

        Min: the graph bounds occupy about 25% of the screen (4x out from
        fit). Max: a typical 200x100 node takes about 1/5 of the screen,
        capped at 100 and at least twice the minimum.
        """
        min_zoom = 0.001
        if graph_bounds is not None:
            size_x = graph_bounds[2] - graph_bounds[0]
            size_y = graph_bounds[3] - graph_bounds[1]
            if size_x > 0 and size_y > 0:
                fit_zoom = min(self.width / size_x, self.height / size_y)
                min_zoom = max(0.001, fit_zoom * 0.25)
        typical_node_width = 200.0
        typical_node_height = 100.0
        max_zoom = min(max(self.width / (typical_node_width * 5.0),
                           self.height / (typical_node_height * 5.0)), 100.0)
        max_zoom = max(max_zoom, min_zoom * 2.0)
        return min_zoom, max_zoom

    def zoom_around(self, new_zoom, focus, graph_bounds=None):
        """Zoom to ``new_zoom`` (clamped) keeping ``focus`` (screen) fixed."""
        min_zoom, max_zoom = self.zoom_limits(graph_bounds)
        new_zoom = max(min_zoom, min(new_zoom, max_zoom))
        self.pan_x += focus[0] * (1.0 / self.zoom - 1.0 / new_zoom)
        self.pan_y += focus[1] * (1.0 / self.zoom - 1.0 / new_zoom)
        self.zoom = new_zoom

    def center_on(self, center, animate=True, speed=18.0):
        """Center the camera on world ``center``, animated or at once."""
        target_x = center[0] - self.width / self.zoom * 0.5
        target_y = center[1] - self.height / self.zoom * 0.5
        if animate:
            for anim, current, target in ((self.pan_x_anim, self.pan_x, target_x),
                                          (self.pan_y_anim, self.pan_y, target_y)):
                anim.current = current
                anim.target = target
                anim.speed = speed
            self.pan_animating = True
        else:
            self.pan_x = target_x
            self.pan_y = target_y
            self.pan_animating = False

    def step(self, dt):
        """Advance Python-side pan animators (headless) by ``dt`` seconds."""
        for anim in (self.pan_x_anim, self.pan_y_anim):
            step = getattr(anim, "step", None)
            if callable(step):
                step(dt)

    def settle_pan(self):
        """Copy the animated pan in, snapping and stopping near the target."""
        if not self.pan_animating:
            return
        self.pan_x = self.pan_x_anim.current
        self.pan_y = self.pan_y_anim.current
        if (abs(self.pan_x_anim.current - self.pan_x_anim.target) < PAN_SNAP_WORLD
                and abs(self.pan_y_anim.current - self.pan_y_anim.target) < PAN_SNAP_WORLD):
            self.pan_x = self.pan_x_anim.target
            self.pan_y = self.pan_y_anim.target
            self.pan_animating = False

    def frame_bounds(self, bounds, margin=1.0):
        """Fit world ``bounds`` (scaled by ``margin``) into the canvas."""
        size_x = bounds[2] - bounds[0]
        size_y = bounds[3] - bounds[1]
        if size_x <= 0 or size_y <= 0 or not self.width or not self.height:
            return False
        center_x = (bounds[0] + bounds[2]) * 0.5
        center_y = (bounds[1] + bounds[3]) * 0.5
        size_x *= margin
        size_y *= margin
        self.zoom = min(self.width / size_x, self.height / size_y)
        self.pan_x = center_x - size_x * 0.5 - (self.width / self.zoom - size_x) * 0.5
        self.pan_y = center_y - size_y * 0.5 - (self.height / self.zoom - size_y) * 0.5
        return True

    def record(self):
        """The frozen :class:`Viewport` a frame pins."""
        return Viewport(pan_x=self.pan_x, pan_y=self.pan_y, zoom=self.zoom,
                        width=self.width, height=self.height)

    def pan_record(self):
        """The frozen :class:`PanAnim` a frame advances."""
        return PanAnim(
            current_x=float(self.pan_x_anim.current),
            current_y=float(self.pan_y_anim.current),
            target_x=float(self.pan_x_anim.target),
            target_y=float(self.pan_y_anim.target),
            speed=float(self.pan_x_anim.speed),
            animating=bool(self.pan_animating),
        )
