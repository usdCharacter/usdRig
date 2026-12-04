#
# RigExec usdview animation layers: the blending rules, with no pxr and
# no Qt.
#
# An animation layer stack mixes the keys of several layers into one
# value per channel and frame. This module is that mix and its inverse,
# on plain Python numbers and tuples, so every rule is testable without a
# USD install (tests/python/test_anim_layer_math.py). animLayerModel.py
# reads values off USD layers, calls these functions, and writes the
# result back as USD.
#
# The rules follow the layered-animation design Blender's Animation &
# Rigging module settled on for its layered Actions:
#
#   * Two blend modes. REPLACE is alpha-over: influence 0..1 blends from
#     the value below to the layer's value. COMBINE accumulates on top of
#     the value below, in the way the value's kind means: translations
#     and scalars add, scales multiply, quaternions multiply. Influence
#     0..1 blends from the value below to that accumulated result.
#   * A layer only affects the channels it animates. A channel a layer
#     does not animate passes through it untouched.
#   * With nothing below, a layer blends with the channel's default (the
#     rig's rest value), never "not at all".
#   * A muted layer is as if it were removed. That differs from influence
#     0 on a channel nothing below animates: influence 0 blends to the
#     default, while muting stops the layer animating the channel.
#   * Soloing plays the soloed layers alone; several may be soloed. Mute
#     wins over solo.
#   * Where a key goes: no layers -> make one; one layer -> it; several ->
#     the active layer, or, with "key the animating layer" on, the layer
#     already animating the channel (none -> active; one -> it; several ->
#     the active one if it is among them, else the topmost unlocked one).
#   * A key on a layer in the middle of the stack is solved so that the
#     final mix shows the pose the artist set ("crazy space" keying). When
#     no value on that layer can reach the pose -- a full-influence
#     replace layer above animates the channel -- the key is refused.
#
import math

BLEND_REPLACE = "replace"
BLEND_COMBINE = "combine"
BLEND_MODES = (BLEND_REPLACE, BLEND_COMBINE)

# How a channel's values accumulate under COMBINE.
KIND_ADD = "add"              # translate, scalar avars: a + b
KIND_MULTIPLY = "multiply"    # scale: a * b
KIND_QUAT = "quat"            # orientation: quaternion product
KIND_STEP = "step"            # bool, token, int-as-enum: no blending
KINDS = (KIND_ADD, KIND_MULTIPLY, KIND_QUAT, KIND_STEP)

_EPSILON = 1e-9


class KeyBlocked(Exception):
    """No value on the chosen layer can produce the requested pose."""


class LayerLocked(Exception):
    """The layer a key would go to is locked."""


class Contribution(object):
    """
    One layer's say in one channel at one time.

    `value` is None when the layer does not animate the channel, or is
    muted, or is silenced by another layer's solo: the layer then passes
    the value below through untouched.
    """

    __slots__ = ("value", "mode", "influence")

    def __init__(self, value, mode=BLEND_REPLACE, influence=1.0):
        if mode not in BLEND_MODES:
            raise ValueError("unknown blend mode %r" % (mode,))
        self.value = value
        self.mode = mode
        self.influence = float(influence)

    def __repr__(self):
        return "Contribution(%r, %r, %r)" % (
            self.value, self.mode, self.influence)


# Audibility

def Audible(layers):
    """
    Which layers play, as a list of bools in stack order.

    `layers` are objects or dicts with `mute` and `solo`. Any unmuted
    solo silences every layer that is not soloed. Mute always wins.
    """
    def flag(layer, name):
        if isinstance(layer, dict):
            return bool(layer.get(name, False))
        return bool(getattr(layer, name, False))
    anySolo = any(flag(l, "solo") and not flag(l, "mute") for l in layers)
    return [not flag(l, "mute") and (flag(l, "solo") or not anySolo)
            for l in layers]


# Value arithmetic, componentwise over a scalar or a tuple

def _IsSeq(value):
    return isinstance(value, (tuple, list))


def _Map(fn, *values):
    if _IsSeq(values[0]):
        return tuple(fn(*parts) for parts in zip(*values))
    return fn(*values)


def _Lerp(a, b, t):
    return _Map(lambda x, y: x + (y - x) * t, a, b)


# Quaternions, (real, i, j, k), unit length

def _QNorm(q):
    r, x, y, z = q
    length = math.sqrt(r * r + x * x + y * y + z * z)
    if length < _EPSILON:
        return (1.0, 0.0, 0.0, 0.0)
    return (r / length, x / length, y / length, z / length)


def _QMul(a, b):
    ar, ax, ay, az = a
    br, bx, by, bz = b
    return (ar * br - ax * bx - ay * by - az * bz,
            ar * bx + ax * br + ay * bz - az * by,
            ar * by - ax * bz + ay * br + az * bx,
            ar * bz + ax * by - ay * bx + az * br)


def _QInv(q):
    r, x, y, z = _QNorm(q)
    return (r, -x, -y, -z)


def _QCanon(q):
    """The same rotation with a non-negative real part: the shorter arc."""
    r, x, y, z = _QNorm(q)
    if r < 0.0:
        return (-r, -x, -y, -z)
    return (r, x, y, z)


def _QHalfAngle(q):
    r, x, y, z = _QNorm(q)
    return math.atan2(math.sqrt(x * x + y * y + z * z), r)


def _QPow(q, t):
    """q**t, taking q's sign as given (half-angles up to pi)."""
    r, x, y, z = _QNorm(q)
    s = math.sqrt(x * x + y * y + z * z)
    if s < _EPSILON:
        # +1 or -1: both are no rotation at all.
        return (1.0, 0.0, 0.0, 0.0)
    angle = math.atan2(s, r)
    c, sn = math.cos(angle * t), math.sin(angle * t) / s
    return (c, x * sn, y * sn, z * sn)


def _QSlerp(a, b, t):
    return _QNorm(_QMul(a, _QPow(_QCanon(_QMul(_QInv(a), b)), t)))


def _QRoot(q, t, limit, what):
    """
    _QPow(_QCanon(q), t), refused when the result's half-angle passes
    `limit`: a rotation that large has no unique value on the layer.
    """
    q = _QCanon(q)
    if _QHalfAngle(q) * abs(t) > limit + _EPSILON:
        raise KeyBlocked("the rotation is too large to key at this "
                         "%s's influence" % what)
    return _QPow(q, t)


def QuatClose(a, b, tol=1e-6):
    """True when two unit quaternions are the same rotation."""
    a, b = _QNorm(a), _QNorm(b)
    dot = sum(p * q for p, q in zip(a, b))
    return abs(abs(dot) - 1.0) <= tol


# The forward mix

def Blend(kind, below, value, mode, influence):
    """`value` mixed over `below` by one layer's mode and influence."""
    w = float(influence)
    if kind == KIND_STEP:
        return value if w >= 0.5 else below
    if kind == KIND_QUAT:
        if mode == BLEND_REPLACE:
            return _QSlerp(below, value, w)
        return _QNorm(_QMul(below, _QPow(value, w)))
    if mode == BLEND_REPLACE:
        return _Lerp(below, value, w)
    if kind == KIND_MULTIPLY:
        return _Map(lambda b, v: b * (1.0 + w * (v - 1.0)), below, value)
    return _Map(lambda b, v: b + w * v, below, value)


def Evaluate(kind, default, contributions):
    """
    The final value of a channel: `default` (the rig's rest value) mixed
    with each contribution in stack order, bottom first. A contribution
    whose value is None passes its input through.
    """
    result = default
    for c in contributions:
        if c.value is None:
            continue
        result = Blend(kind, result, c.value, c.mode, c.influence)
    return result


def Animated(contributions):
    """True when any contribution has a value."""
    return any(c.value is not None for c in contributions)


# The inverse mix: keying in the middle of the stack

def _Unblend(kind, out, c):
    """
    The input a layer must have received to output `out`, given its own
    contribution. Raises KeyBlocked when its output ignores its input.
    """
    w, a = c.influence, c.value
    if kind == KIND_STEP:
        if w >= 0.5:
            raise KeyBlocked("a layer above sets this channel outright")
        return out
    if kind == KIND_QUAT:
        if c.mode == BLEND_REPLACE:
            if w >= 1.0 - _EPSILON:
                raise KeyBlocked(
                    "a full-influence replace layer above animates it")
            # out = in * (in^-1 a)^w; let d = in^-1 a:
            # a^-1 out = d^(w-1)  ->  d = (a^-1 out)^(1/(w-1)), in = a d^-1
            d = _QRoot(_QMul(_QInv(a), out), 1.0 / (w - 1.0),
                       math.pi / 2.0, "layer above")
            return _QNorm(_QMul(a, _QInv(d)))
        return _QNorm(_QMul(out, _QInv(_QPow(a, w))))
    if c.mode == BLEND_REPLACE:
        if w >= 1.0 - _EPSILON:
            raise KeyBlocked(
                "a full-influence replace layer above animates it")
        return _Map(lambda o, v: (o - w * v) / (1.0 - w), out, a)
    if kind == KIND_MULTIPLY:
        def undo(o, v):
            factor = 1.0 + w * (v - 1.0)
            if abs(factor) < _EPSILON:
                raise KeyBlocked("a layer above scales this channel to 0")
            return o / factor
        return _Map(undo, out, a)
    return _Map(lambda o, v: o - w * v, out, a)


def _SolveOwn(kind, below, out, mode, influence):
    """The layer value that blends `below` into `out`."""
    w = float(influence)
    if kind == KIND_STEP:
        if w < 0.5:
            raise KeyBlocked("the layer's influence is under one half")
        return out
    if w < _EPSILON:
        raise KeyBlocked("the layer's influence is 0")
    if kind == KIND_QUAT:
        if mode == BLEND_REPLACE:
            return _QNorm(_QMul(below, _QRoot(_QMul(_QInv(below), out),
                                              1.0 / w, math.pi / 2.0,
                                              "layer")))
        return _QRoot(_QMul(_QInv(below), out), 1.0 / w, math.pi, "layer")
    if mode == BLEND_REPLACE:
        return _Map(lambda b, o: b + (o - b) / w, below, out)
    if kind == KIND_MULTIPLY:
        def solve(b, o):
            if abs(b) < _EPSILON:
                raise KeyBlocked("the value below is a scale of 0")
            return 1.0 + (o / b - 1.0) / w
        return _Map(solve, below, out)
    return _Map(lambda b, o: (o - b) / w, below, out)


def SolveKey(kind, target, default, contributions, index, mode, influence):
    """
    The value to key on layer `index` so that the whole stack evaluates
    to `target`.

    `contributions` is the stack bottom first; the entry at `index` is
    ignored (that is the value being solved for) and `mode` and
    `influence` are the keyed layer's own. Raises KeyBlocked when no value
    on that layer can reach `target`.
    """
    below = Evaluate(kind, default, contributions[:index])
    out = target
    for c in reversed(contributions[index + 1:]):
        if c.value is None:
            continue
        out = _Unblend(kind, out, c)
    return _SolveOwn(kind, below, out, mode, influence)


# Where a key goes

def ChooseKeyLayer(layers, active, animating, keyAnimatingLayer):
    """
    The index of the layer a new key goes to, or None when the stack is
    empty and the caller must make a layer first.

    `layers` are the stack's layers bottom first (objects or dicts with a
    `lock` flag); `active` is the active layer's index; `animating` is
    the indices of the layers that already animate the channel;
    `keyAnimatingLayer` is the artist's "key the animating layer" choice.
    Raises LayerLocked when the chosen layer is locked.
    """
    def locked(index):
        layer = layers[index]
        if isinstance(layer, dict):
            return bool(layer.get("lock", False))
        return bool(getattr(layer, "lock", False))

    if not layers:
        return None
    if active is None or not 0 <= active < len(layers):
        active = len(layers) - 1
    if len(layers) == 1:
        chosen = 0
    elif not keyAnimatingLayer:
        chosen = active
    else:
        animating = sorted(set(i for i in animating
                               if 0 <= i < len(layers)))
        if not animating:
            chosen = active
        elif len(animating) == 1:
            chosen = animating[0]
        elif active in animating:
            chosen = active
        else:
            unlocked = [i for i in animating if not locked(i)]
            chosen = unlocked[-1] if unlocked else animating[-1]
    if locked(chosen):
        raise LayerLocked("layer %d is locked" % chosen)
    return chosen


# Between keys

def Interpolate(kind, a, b, u):
    """
    The value a fraction `u` of the way from key `a` to key `b`, the way
    USD interpolates time samples: held for a step channel, along the
    shorter arc for a quaternion, straight for everything else.
    """
    if kind == KIND_STEP:
        return a
    if kind == KIND_QUAT:
        return _QSlerp(a, b, u)
    return _Lerp(a, b, u)
