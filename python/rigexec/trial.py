"""Trying things out on a rig: ``try_settings`` plays several versions of it
and ranks them.

Every version lives in a scratch layer over the stage, so the rig itself does
not change until one is kept.
"""

import difflib
import itertools

from ._mesh import numpy, prim_at
from ._play import Play, beside, clean, report, trouble

_CLOTH = ("RigExecClothMover", "RigExecClothConstraintSet")
_MOST = 64


def _setting(stage, rig_path, name):
    """The attributes a setting's name stands for, as paths."""
    from pxr import Usd
    root = prim_at(stage, rig_path, "rig")
    if "." in name:
        path = name if name.startswith("/") else "%s/%s" % (
            root.GetPath(), name)
        if not stage.GetAttributeAtPath(path):
            raise ValueError("no attribute at %s" % path)
        return [path]
    found, known = [], set()
    for prim in Usd.PrimRange(root):
        kind = prim.GetTypeName()
        if kind not in _CLOTH:
            continue
        if kind == _CLOTH[1] and prim.GetAttribute(
                "rigExec:kind").Get() != "collision":
            continue
        for attr in prim.GetAttributes():
            space, _, short = attr.GetName().partition(":")
            if space not in ("inputs", "rigExec"):
                continue
            known.add(short)
            if name in (short, attr.GetName()):
                found.append(str(attr.GetPath()))
    if not found:
        near = difflib.get_close_matches(name, known, 3, 0.5)
        raise ValueError(
            "no cloth or contact under %s has a setting %s%s. For anything "
            "else give its path, such as Movers/Hand.inputs:damping" % (
                root.GetPath(), name,
                " (near it: %s)" % ", ".join(near) if near else ""))
    return found


def _set(attr, value):
    kind = attr.GetTypeName().type.pythonClass
    if isinstance(value, (list, tuple)) and kind and not (
            attr.GetTypeName().isArray):
        value = kind(*value)
    if not attr.Set(value):
        raise ValueError("%s does not take %r" % (attr.GetPath(), value))


def _plain(value):
    return "%g" % value if isinstance(value, float) else str(value)


def _versions(tries):
    """[(name, settings or a function)] from what the caller gave."""
    if isinstance(tries, dict):
        lists = [v if isinstance(v, (list, tuple)) else [v]
                 for v in tries.values()]
        tries = [dict(zip(tries, values))
                 for values in itertools.product(*lists)]
    out = []
    for one in tries:
        name = None
        if isinstance(one, (tuple, list)):
            name, one = one
        if not callable(one) and not isinstance(one, dict):
            raise TypeError(
                "a try is a dict of settings or a function of the stage, "
                "not %r" % (one,))
        if name is None:
            name = one.__name__ if callable(one) else ", ".join(
                "%s %s" % (k, _plain(v)) for k, v in one.items())
        out.append((name, one))
    if not out or len(out) > _MOST:
        raise ValueError("%d tries; 1 to %d is what this can play"
                         % (len(out), _MOST))
    return out


class Try:
    """One version: ``number``, ``name``, ``report`` (None if it failed),
    ``error`` and ``trouble``, the number it is ranked by."""

    def __init__(self, number, name, edit):
        self.number, self.name, self.edit = number, name, edit
        self.report = self.error = self.shots = None
        self.trouble, self.same = float("inf"), False

    def apply(self, stage, rig_path):
        """Make the change. Returns the stage to play: this one, or the one a
        function built and returned."""
        if callable(self.edit):
            return self.edit(stage) or stage
        for name, value in self.edit.items():
            for path in _setting(stage, rig_path, name):
                _set(stage.GetAttributeAtPath(path), value)
        return stage

    def row(self, solid):
        """The columns of the table, for the worst piece of each measure."""
        if self.error:
            return "failed: %s" % self.error
        each = [p for data in self.report["cloth"].values()
                for p in data["each"]]
        if not each:
            return self.name
        shake = max(each, key=lambda p: p["shake"])
        long = max(each, key=lambda p: max(p["longest"], -p["shortest"]))
        size = (long["longest"] if long["longest"] > -long["shortest"]
                else long["shortest"])
        cut = max(each, key=lambda p: p["through_mean"])
        cells = ["%d/%d" % (sum(clean(d) for d in
                                self.report["cloth"].values()), len(each)),
            "%.3g %s @%d" % (shake["shake"], shake["name"],
                             shake["shake_frame"]),
            "%+.1f%% %s" % (100 * size, long["name"])]
        if solid:
            total = sum(p["through_mean"] for p in each)
            cells.append("%.1f %s" % (total, cut["name"]) if total else "0")
        cells.append("%.3g" % (sum(p["start"] for p in each) / len(each)))
        return cells + [self.name + (" (changed nothing)" if self.same
                                     else "")]


class Tries(list):
    """The tries, best first. ``str()`` is the table, ``best`` the first that
    played, ``keep()`` puts one into the rig."""

    text, picture = "", None

    def __init__(self, stage, rig_path, tries):
        super().__init__(tries)
        self._stage, self._rig = stage, rig_path

    def __str__(self):
        return self.text

    @property
    def best(self):
        return self[0]

    def find(self, which=None):
        """The best try, or one by its number or name."""
        for one in self:
            if which is None or which in (one.number, one.name):
                return one
        raise ValueError("no try %r" % (which,))

    def keep(self, which=None):
        """Make a try's change in the stage's edit target: the best one, or
        the one with this number or name. Saving is up to you."""
        one = self.find(which)
        if one.error:
            raise ValueError("%s failed: %s" % (one.name, one.error))
        if one.apply(self._stage, self._rig) is not self._stage:
            raise ValueError("%s built a stage of its own; build the rig "
                             "that way instead" % one.name)
        return one


def _table(tries, solid, own_score):
    head = ["clean", "worst shake", "length"] + (["through"] if solid else []) + [
        "start", "try"]
    rows = [one.row(solid) for one in tries]
    wide = [max([len(h)] + [len(r[k]) for r in rows if isinstance(r, list)])
            for k, h in enumerate(head)]
    wide[-1] = 0

    def line(first, second, cells):
        return ("  %3s  %7s  %s" % (first, second, "  ".join(
            "%-*s" % (w, c) for w, c in zip(wide, cells)))).rstrip()

    out = [line("#", "score" if own_score else "trouble", head)]
    for one, row in zip(tries, rows):
        score = "-" if one.error else "%.3g" % one.trouble
        out.append(line(one.number, score, row) if isinstance(row, list)
                   else "  %3d  %7s  %s" % (one.number, score, row))
    return out


def try_settings(stage, rig_path="/Rig", tries=(), frames=None, solid=(),
                 samples=None, score=None, picture=None, done=None, **view):
    """Play several versions of a rig and rank them, as ``Tries``.

    ``tries`` is one of:

    * a dict of settings, each with a list of values: every combination,
      ``{"compliance": [.001, .003], "collisionDepth": [.04, .06]}``
    * a list with a dict of settings for each try, or a function that changes
      the stage it is given (more rings, another rest length) or builds and
      returns another (``lambda stage: build(pinned_rows=5)``), or
      ``(name, either)``

    A setting is a name of the cloth mover or its contact without its prefix
    (``damping``, ``substeps``, ``compliance``, ``thickness``), set wherever it
    occurs, or the path of any attribute, whole or from the rig root. The rig
    as it stands is always number 0.

    ``frames``, ``samples`` and ``solid`` are as for ``check``, which measures
    every try; ``tries[0].report`` is the best one's, with its line for every
    piece. They are ranked by ``trouble``: shake and length change as shares
    of the limits ``check`` warns at, and places passed through, added over
    all pieces. Rank by something else with ``score``, a function of a try's
    stage and report that returns a number, lower being better.

    ``picture`` is a PNG with a row for each of the best tries, all seen the
    same way; ``at=[frames]`` and the arguments of ``rigexec.picture`` go with
    it. ``done`` is called with each ``Try`` as it finishes.

    Nothing reaches the stage until ``keep()``."""
    from . import load_schema_plugin
    from .sheet import Scene, Shots, draw_sheet, spread
    load_schema_plugin()
    np = numpy()
    versions = [("as it is", {})] + _versions(tries)
    shots = ()
    if picture is not None:
        shots = view.pop("at", None) or spread(
            stage if frames is None else frames, 4)
        Scene(stage, **view)  # a wrong argument shows before the playing
    elif view:
        raise TypeError("unknown argument %s" % ", ".join(view))
    for _, edit in versions:
        if not callable(edit):
            for name in edit:  # so does a misspelled setting
                _setting(stage, rig_path, name)
    out = []
    for number, (name, edit) in enumerate(versions):
        one = Try(number, name, edit)
        out.append(one)
        try:
            version = one.apply(beside(stage), rig_path)
            scene = Scene(version, **view) if picture is not None else None
            play = Play(version, rig_path, frames, samples, solid, scene, shots)
            one.report = report(play)
            one.trouble = float(
                score(version, one.report) if score else sum(
                    trouble(d) for d in one.report["cloth"].values()) + sum(
                    4 * w["over_15_percent"]
                    for w in one.report["wrap"].values()))
            if one.report["skipped"]:
                one.trouble += 1000 * len(one.report["skipped"])
            if scene:
                one.shots = Shots(scene, play, one.report)
        except Exception as error:  # a bad try must not end the others
            # USD wraps its own errors in file and line; keep the sentence.
            text = str(error).strip().split(" : '")[-1].strip("'")
            one.error = "%s (%s)" % (text or type(error).__name__, name)
        if done:
            done(one)
    if all(one.error for one in out):
        raise ValueError("every try failed; the first: %s" % out[0].error)
    for one in out[1:]:
        if one.report and out[0].report and all(
                one.report["cloth"][path]["each"] == data["each"]
                for path, data in out[0].report["cloth"].items()
                if path in one.report["cloth"]) and out[0].report["cloth"]:
            one.same = True
    out.sort(key=lambda one: (one.error is not None, one.trouble
                              if np.isfinite(one.trouble) else 1e30))
    tries = Tries(stage, rig_path, out)
    lines = ["%d tries and the rig as it is, best first" % (len(out) - 1), ""]
    lines += _table(tries, bool(solid), score is not None)
    lines += ["", "clean: pieces within every limit check warns at. The other "
              "columns show their worst piece. %s. Compare the columns before "
              "keeping one: fixing one often costs another." % (
                  "score is your own" if score else
                  "trouble adds shake, length change and places passed "
                  "through over all pieces")]
    if any(one.same for one in tries):
        lines.append("A setting that changed nothing may be replaced by a "
                     "linked ClothConstraintSet; try the one there.")
    if picture is not None:
        draw_sheet([("%d  %s" % (one.number, one.name), one.shots)
                    for one in tries if not one.error][:6], picture)
        tries.picture = str(picture)
        lines.append("Picture %s, frames %s" % (
            picture, ", ".join(map(str, tries.best.shots.frames))))
    tries.text = "\n".join(lines)
    return tries


__all__ = ["try_settings", "Tries", "Try"]
