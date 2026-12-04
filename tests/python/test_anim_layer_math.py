#!/usr/bin/env python
"""
Headless test for plugin/rigExecUsdview/animLayerMath.py: the animation
layer blend, its inverse, solo and mute, and where a key goes.

Usage: test_anim_layer_math.py

Pure Python: the module imports neither pxr nor Qt, so this test needs no
USD install and registers no schema.
"""
import itertools
import math
import os
import random
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(_HERE)), "plugin", "rigExecUsdview"))

import animLayerMath as alm  # noqa: E402

C = alm.Contribution
R, K = alm.BLEND_REPLACE, alm.BLEND_COMBINE


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Close(a, b, tol=1e-9):
    if isinstance(a, tuple):
        return all(_Close(x, y, tol) for x, y in zip(a, b))
    return abs(a - b) <= tol


def _Axis(axis, degrees):
    half = math.radians(degrees) / 2.0
    s = math.sin(half)
    return (math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


def TestReplace():
    _Check(alm.Evaluate(alm.KIND_ADD, 0.0, [C(4.0, R, 1.0)]) == 4.0,
           "full replace takes the layer's value")
    _Check(_Close(alm.Evaluate(alm.KIND_ADD, 2.0, [C(4.0, R, 0.25)]), 2.5),
           "replace at 25% is a quarter of the way from below")
    _Check(_Close(alm.Evaluate(alm.KIND_ADD, (0.0, 0.0, 0.0),
                               [C((2.0, 4.0, 6.0), R, 0.5)]),
                  (1.0, 2.0, 3.0)), "replace is componentwise")


def TestCombine():
    stack = [C(1.0, R, 1.0), C(2.0, K, 1.0), C(4.0, K, 0.5)]
    _Check(_Close(alm.Evaluate(alm.KIND_ADD, 0.0, stack), 5.0),
           "combine adds a translation, scaled by influence")
    _Check(_Close(alm.Evaluate(alm.KIND_MULTIPLY, 1.0,
                               [C(2.0, R, 1.0), C(3.0, K, 1.0)]), 6.0),
           "combine multiplies a scale")
    _Check(_Close(alm.Evaluate(alm.KIND_MULTIPLY, 1.0,
                               [C(2.0, R, 1.0), C(3.0, K, 0.5)]), 4.0),
           "half-influence combine scale goes halfway to the product")
    q = alm.Evaluate(alm.KIND_QUAT, (1.0, 0.0, 0.0, 0.0),
                     [C(_Axis((0, 0, 1), 30), R, 1.0),
                      C(_Axis((0, 0, 1), 60), K, 1.0)])
    _Check(alm.QuatClose(q, _Axis((0, 0, 1), 90)),
           "combine composes rotations: 30 + 60 is 90")
    q = alm.Evaluate(alm.KIND_QUAT, (1.0, 0.0, 0.0, 0.0),
                     [C(_Axis((0, 0, 1), 80), K, 0.5)])
    _Check(alm.QuatClose(q, _Axis((0, 0, 1), 40)),
           "half-influence combine rotation is half the angle")


def TestPassThroughAndDefault():
    stack = [C(3.0, R, 1.0), C(None, R, 1.0)]
    _Check(alm.Evaluate(alm.KIND_ADD, 0.0, stack) == 3.0,
           "a layer that does not animate the channel passes it through")
    _Check(alm.Evaluate(alm.KIND_ADD, 7.0, [C(None)]) == 7.0,
           "with nothing animating, the default shows")
    _Check(_Close(alm.Evaluate(alm.KIND_ADD, 10.0, [C(0.0, R, 0.0)]), 10.0),
           "influence 0 on the bottom layer blends to the default")
    _Check(_Close(alm.Evaluate(alm.KIND_ADD, 10.0, [C(20.0, R, 0.5)]), 15.0),
           "a bottom layer blends with the default, not with nothing")
    _Check(not alm.Animated([C(None), C(None)]), "nothing animates")
    _Check(alm.Animated([C(None), C(1.0)]), "one layer animates")


def TestStep():
    _Check(alm.Evaluate(alm.KIND_STEP, "a", [C("b", K, 0.7)]) == "b",
           "a step channel takes the layer's value over one half")
    _Check(alm.Evaluate(alm.KIND_STEP, "a", [C("b", R, 0.3)]) == "a",
           "and keeps the value below under one half")


def TestAudible():
    layers = [dict(mute=False, solo=False), dict(mute=True, solo=False),
              dict(mute=False, solo=False)]
    _Check(alm.Audible(layers) == [True, False, True],
           "a muted layer is silent")
    layers[2]["solo"] = True
    _Check(alm.Audible(layers) == [False, False, True],
           "a solo silences the rest")
    layers[0]["solo"] = True
    _Check(alm.Audible(layers) == [True, False, True],
           "several layers can be soloed")
    layers[0]["mute"] = True
    _Check(alm.Audible(layers) == [False, False, True],
           "mute wins over solo")
    layers = [dict(mute=False, solo=False), dict(mute=True, solo=True)]
    _Check(alm.Audible(layers) == [True, False],
           "a muted solo silences nothing")


def TestMuteVersusZeroInfluence():
    # A channel only the top layer animates: muting the layer leaves the
    # value that was there; influence 0 blends to the default.
    default = 0.0
    _Check(not alm.Animated([C(None)]),
           "muted: the layer no longer animates the channel")
    _Check(alm.Evaluate(alm.KIND_ADD, default, [C(5.0, R, 0.0)]) == default,
           "influence 0 still animates it, to the default")


def _Value(kind, rng):
    if kind == alm.KIND_QUAT:
        axis = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1, 1))
        n = math.sqrt(sum(a * a for a in axis)) or 1.0
        return _Axis(tuple(a / n for a in axis), rng.uniform(-150, 150))
    if kind == alm.KIND_MULTIPLY:
        return tuple(rng.uniform(0.5, 2.0) for _ in range(3))
    return tuple(rng.uniform(-10, 10) for _ in range(3))


def _Same(kind, a, b):
    if kind == alm.KIND_QUAT:
        return alm.QuatClose(a, b, 1e-6)
    return _Close(a, b, 1e-6)


def TestSolveKeyRoundTrips():
    rng = random.Random(154504)
    defaults = {alm.KIND_ADD: (0.0, 0.0, 0.0),
                alm.KIND_MULTIPLY: (1.0, 1.0, 1.0),
                alm.KIND_QUAT: (1.0, 0.0, 0.0, 0.0)}
    checked = 0
    for kind, trial in itertools.product(defaults, range(120)):
        size = rng.randint(1, 4)
        stack = []
        for _ in range(size):
            animates = rng.random() < 0.8
            stack.append(C(_Value(kind, rng) if animates else None,
                           rng.choice(alm.BLEND_MODES),
                           rng.choice((0.25, 0.5, 0.9, 1.0))))
        index = rng.randrange(size)
        own = stack[index]
        target = _Value(kind, rng)
        try:
            solved = alm.SolveKey(kind, target, defaults[kind], stack,
                                  index, own.mode, own.influence)
        except alm.KeyBlocked as error:
            blocked = any(c.value is not None and c.mode == R and
                          c.influence >= 1.0 for c in stack[index + 1:])
            # A rotation past what a fractional influence can reach has
            # no unique value on the layer; refusing it is the rule.
            blocked = blocked or (kind == alm.KIND_QUAT and
                                  "too large" in str(error))
            _Check(blocked, "%s: refused a reachable key in %r at %d"
                   % (kind, stack, index))
            continue
        keyed = list(stack)
        keyed[index] = C(solved, own.mode, own.influence)
        result = alm.Evaluate(kind, defaults[kind], keyed)
        _Check(_Same(kind, result, target),
               "%s: keying layer %d of %r gave %r, not %r"
               % (kind, index, stack, result, target))
        checked += 1
    _Check(checked > 200, "the round trip ran on most stacks")


def TestSolveKeyBlocked():
    stack = [C(1.0, R, 1.0), C(2.0, R, 1.0)]
    try:
        alm.SolveKey(alm.KIND_ADD, 5.0, 0.0, stack, 0, R, 1.0)
    except alm.KeyBlocked:
        pass
    else:
        raise AssertionError("a full replace above must refuse the key")
    # The same layer above, not animating the channel, does not block.
    stack = [C(1.0, R, 1.0), C(None, R, 1.0)]
    _Check(alm.SolveKey(alm.KIND_ADD, 5.0, 0.0, stack, 0, R, 1.0) == 5.0,
           "a layer that does not animate the channel does not block")
    try:
        alm.SolveKey(alm.KIND_ADD, 5.0, 0.0, [C(None)], 0, R, 0.0)
    except alm.KeyBlocked:
        pass
    else:
        raise AssertionError("a layer at influence 0 cannot take a key")


def TestChooseKeyLayer():
    def layers(n, locked=()):
        return [dict(lock=i in locked) for i in range(n)]

    _Check(alm.ChooseKeyLayer([], None, [], False) is None,
           "no layers: the caller makes one")
    _Check(alm.ChooseKeyLayer(layers(1), 0, [], True) == 0,
           "one layer takes every key")
    _Check(alm.ChooseKeyLayer(layers(3), 1, [2], False) == 1,
           "unchecked: keys go to the active layer")
    _Check(alm.ChooseKeyLayer(layers(3), 1, [], True) == 1,
           "checked, nothing animating: the active layer")
    _Check(alm.ChooseKeyLayer(layers(3), 1, [2], True) == 2,
           "checked, one animating: that layer")
    _Check(alm.ChooseKeyLayer(layers(3), 1, [0, 1], True) == 1,
           "checked, several including the active: the active layer")
    _Check(alm.ChooseKeyLayer(layers(4), 3, [0, 1, 2], True) == 2,
           "checked, several without the active: the topmost")
    _Check(alm.ChooseKeyLayer(layers(4, {2}), 3, [0, 1, 2], True) == 1,
           "the topmost UNLOCKED one")
    try:
        alm.ChooseKeyLayer(layers(2, {1}), 1, [], False)
    except alm.LayerLocked:
        pass
    else:
        raise AssertionError("a locked active layer refuses the key")


def main():
    for name, test in sorted(globals().items()):
        if name.startswith("Test") and callable(test):
            test()
    print("test_anim_layer_math: ok")


if __name__ == "__main__":
    main()
