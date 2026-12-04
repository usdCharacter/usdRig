#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Ports the view model measures through: text metrics and regions.

The view model lays nothing out with a toolkit; when it needs a text
width (a rename field, a value cell) it asks a ``TextMetrics`` the canvas
supplies (the widget's font atlas; a fixed-advance fake in tests).
``Region`` is a screen- or world-space rectangle.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable


@runtime_checkable
class TextMetrics(Protocol):
    """Measures text the canvas will draw."""

    def text_width(self, text, size): ...

    def line_height(self, size): ...


class FixedTextMetrics:
    """Every glyph ``advance`` times the size wide; for headless use."""

    def __init__(self, advance=0.5, leading=1.2):
        self.advance = float(advance)
        self.leading = float(leading)

    def text_width(self, text, size):
        return len(str(text)) * float(size) * self.advance

    def line_height(self, size):
        return float(size) * self.leading


@dataclass(frozen=True)
class Region:
    """An axis-aligned rectangle ``(x, y)`` .. ``(x + width, y + height)``."""

    x: float = 0.0
    y: float = 0.0
    width: float = 0.0
    height: float = 0.0

    @classmethod
    def from_bounds(cls, bounds):
        min_x, min_y, max_x, max_y = bounds
        return cls(min_x, min_y, max_x - min_x, max_y - min_y)

    @property
    def bounds(self):
        return (self.x, self.y, self.x + self.width, self.y + self.height)

    def contains(self, point):
        return (self.x <= point[0] <= self.x + self.width
                and self.y <= point[1] <= self.y + self.height)

    def intersects(self, other):
        a, b = self.bounds, other.bounds
        return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])
