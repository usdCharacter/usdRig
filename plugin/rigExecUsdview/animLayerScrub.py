#
# RigExec usdview animation layers: an influence scrub, previewed in Hydra
# and committed to the stage once, later.
#
# The viewport tools' rule (docs/specs/viewport-gizmos.md, "Preview and
# commit") applied to the one continuous edit the Animation Layers panel
# makes: scrubbing a layer's influence (the spin box's arrows held, the
# wheel, typed values in a row). Each change is a preview -- the layer's
# movers' weights overridden in the evaluator through gizmoPreview, which
# puts the pose in front of Hydra with nothing authored. The stage gets
# one edit, the last value, once the changes stop for DELAY_MS or as soon
# as anything needs committed state, and that edit is one undo step for
# the whole scrub.
#
# The commit runs on the stage's owner thread, on a later event-loop turn,
# like every deferred commit in the plugin: USD stages take writes from one
# thread at a time, and usdview reads this stage on the main thread.
#
# Flush() commits now. The panel calls it before any other edit, before a
# rebuild, when the spin box loses focus, and (through the undo stack's
# flushers) before every undo and redo. OnPreview() commits it when another
# editor starts a preview, because the preview channel holds one
# manipulation at a time.
#
# Qt-free: the preview, the timer and the undo stack are handed in, so
# tests/python/test_anim_layer_model.py drives it headlessly.
#
from pxr import Sdf, Usd

import animLayerModel as model


class _Pending(object):
    """The scrub waiting for its commit."""

    def __init__(self, stage, rigPath, key, time, target, value):
        self.stage = stage
        self.rigPath = Sdf.Path(rigPath)
        self.key = key
        self.time = time
        self.target = target
        self.value = value
        self.pushed = False
        self.paths = frozenset()

    def Same(self, stage, rigPath, key, time):
        return (self.stage is stage and self.rigPath == Sdf.Path(rigPath)
                and self.key == key and self.time == time)


class InfluenceScrub(object):
    """
    One panel's pending influence edit.

    `push(pending, stage)` previews {path: value}; `end(stage, publish)`
    drops the preview (publish=False when a commit's own stage notice will
    publish); `republish()` puts the authored rig back on screen;
    `schedule(milliseconds, callback)` runs `callback` later on this thread.
    """

    DELAY_MS = 250
    LABEL = "Set influence"

    def __init__(self, push, end, republish, schedule, undoStack=None):
        self._push = push
        self._end = end
        self._republish = republish
        self._schedule = schedule
        self._undo = undoStack
        self._pending = None
        # Bumped by every change and every flush, so a timer that fires
        # after its scrub was already committed does nothing.
        self._generation = 0
        self._pushing = False

    def SetUndo(self, undoStack):
        self._undo = undoStack

    def HasPending(self):
        return self._pending is not None

    def Value(self, stack, key):
        """The value being scrubbed on layer `key` of `stack`, or None."""
        pending = self._pending
        if (pending is not None and stack is not None
                and pending.stage is stack.stage
                and pending.rigPath == stack.rigPath
                and pending.key == key):
            return pending.value
        return None

    def Set(self, stack, key, value, time=None):
        """
        Preview layer `key` at influence `value` and (re)start the commit
        timer. `time` is the frame to key a keyed influence at, else None.
        Returns True when the preview reached Hydra.
        """
        value = max(0.0, min(1.0, float(value)))
        pending = self._pending
        if pending is not None and not pending.Same(stack.stage,
                                                    stack.rigPath, key, time):
            self.Flush()
            pending = None
        if pending is None:
            pending = _Pending(stack.stage, stack.rigPath, key, time,
                               stack.stage.GetEditTarget(), value)
            self._pending = pending
        pending.value = value
        preview = model.InfluencePreview(stack, key, value)
        pending.paths = frozenset(preview)
        pushed = False
        if preview:
            self._pushing = True
            try:
                pushed = bool(self._push(preview, stack.stage))
            finally:
                self._pushing = False
            pending.pushed = pending.pushed or pushed
        self._generation += 1
        generation = self._generation
        self._schedule(self.DELAY_MS, lambda: self._Due(generation))
        return pushed

    def _Due(self, generation):
        if generation == self._generation:
            self.Flush()

    def Flush(self):
        """
        Commit the pending scrub now. None when there was none, True when
        it committed (or had nothing to change), else why it failed; a
        failed commit leaves the stage as it was and puts the authored rig
        back on screen.
        """
        pending, self._pending = self._pending, None
        self._generation += 1
        if pending is None:
            return None
        stage = pending.stage
        stack = None
        try:
            if stage is not None and stage.GetPseudoRoot():
                stack = model.Find(stage, pending.rigPath)
                if stack is not None:
                    stack.Layer(pending.key)
        except Exception:                # an expired stage, a lost layer
            stack = None
        if stack is None:
            # The layer, its stack or the stage went away under the scrub.
            if pending.pushed:
                self._end(stage, True)
            return "the layer being scrubbed is gone; nothing was set"
        # End first and without a republish: the commit's stage notice
        # publishes the committed rig, so there is no frame of the
        # pre-scrub pose in between (gizmoModel.Commit does the same).
        if pending.pushed:
            self._end(stage, False)
        error = None
        changed = False
        try:
            with Usd.EditContext(stage, pending.target):
                recording = model.Recording(stack, self._undo, self.LABEL)
                with recording:
                    stack.SetInfluence(pending.key, pending.value,
                                       pending.time)
                changed = recording.changed
        except Exception as exc:          # Recording put the scope back
            error = str(exc) or exc.__class__.__name__
        if pending.pushed and (error is not None or not changed):
            # No notice will publish: show the authored rig again.
            self._republish()
        return True if error is None else error

    def Cancel(self):
        """Drop the pending scrub without authoring it."""
        pending, self._pending = self._pending, None
        self._generation += 1
        if pending is not None and pending.pushed:
            self._end(pending.stage, True)

    def OnPreview(self, pending):
        """
        gizmoPreview listener. Another editor's preview replaces this
        one's in the preview channel, so the scrub commits first.
        """
        if self._pushing or pending is None or self._pending is None:
            return
        if set(pending) <= self._pending.paths:
            return
        self.Flush()
