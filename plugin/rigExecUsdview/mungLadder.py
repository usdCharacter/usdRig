#
# RigExec usdview plugin: the mung ladder, for number fields outside the
# node graph.
#
# "Munging" is pressing in a number field and dragging left or right to
# change the value, the way usdNoodles' value cells work
# (plugin/usdNoodles/noodlesValues.py, "The mung ladder", and
# graphview/editing.py _updateMung). The rules are the same here, so a
# number drags the same way in the node graph and in these panels:
#
#   - The press only arms the drag. Below THRESHOLD_PX of horizontal
#     travel it is still a click, which edits the text.
#   - One pixel is worth Step(base): the step tracks the magnitude of the
#     value the drag started from, so a value near 1 moves 0.01 per pixel
#     and a value near 100 moves 1 per pixel. Integers step exactly 1.
#   - Shift multiplies the step by 10, Ctrl by 0.1, both by 1.
#   - The value follows base + dx * step * multiplier, measured from the
#     press, so dragging back to the press puts the value back.
#   - Readout() is the "x0.01 /px" label shown next to the cursor.
#
# Kept here rather than imported: usdNoodles is its own plugin, and
# loading it pulls in its editor and Qt. tests/python/test_anim_layer_mung.py
# pins the numbers to the node graph's.
#
# No Qt, no USD.
#
import math

THRESHOLD_PX = 3.0
SHIFT_MULTIPLIER = 10.0
CTRL_MULTIPLIER = 0.1


def Step(base, integer=False):
    """Value per pixel of horizontal drag, for a drag starting at `base`."""
    if integer:
        return 1.0
    try:
        magnitude = abs(float(base))
    except (TypeError, ValueError):
        magnitude = 0.0
    if not math.isfinite(magnitude) or magnitude < 1e-6:
        return 0.01
    decade = math.floor(math.log10(magnitude))
    return min(max(10.0 ** (decade - 2), 1e-4), 1e3)


def Multiplier(shift=False, ctrl=False):
    """Modifier multiplier on the step: Shift x10, Ctrl x0.1."""
    multiplier = 1.0
    if shift:
        multiplier *= SHIFT_MULTIPLIER
    if ctrl:
        multiplier *= CTRL_MULTIPLIER
    return multiplier


class Mung(object):
    """
    One press-drag on a number. `Move(dx, shift, ctrl)` returns the new
    value once the drag has started, else None; `lo` and `hi` clamp it.
    """

    def __init__(self, base, lo=None, hi=None, integer=False,
                 threshold=THRESHOLD_PX):
        self.base = float(base)
        self.lo = lo
        self.hi = hi
        self.integer = bool(integer)
        self.step = Step(self.base, self.integer)
        self.threshold = float(threshold)
        self.active = False
        self.value = self.base

    def Move(self, dx, shift=False, ctrl=False):
        if not self.active:
            if abs(dx) < self.threshold:
                return None
            self.active = True
        value = self.base + dx * self.step * Multiplier(shift, ctrl)
        if self.integer:
            value = float(int(round(value)))
        if self.lo is not None:
            value = max(self.lo, value)
        if self.hi is not None:
            value = min(self.hi, value)
        self.value = value
        return value

    def Readout(self, shift=False, ctrl=False):
        return "x%g /px" % (self.step * Multiplier(shift, ctrl))
