"""Control zero poses: a shared limb zero and behaviour-mirrored frames."""

from . import _native


def set_limb_zero_pose(stage, fk_controls, orientation, ik_control=None,
                       ik_effector=None, pole_control=None):
    """Move the zero of one limb's controls to a pose given by orientation.

    With every control of the limb at zero the chain then points the same
    way on every character, whatever pose it was built in; the rest pose
    becomes the controls' authored avar defaults. No FK control's
    ``rest:space`` changes, so the skin and everything that reads rests is
    untouched. Authors at ``stage``'s edit target and never evaluates the
    rig.

    ``fk_controls`` lists the FK controls root first (the chain's root
    control, one control per bone, the end control), each under the one
    before. ``orientation`` is the Euler XYZ rotation, in degrees and in
    the rig's rest space, every FK control takes at zero.

    The root control's zero frame is authored as ``avars:defaultSpace``;
    every later control's as ``default:rx/ry/rz``, which leaves
    ``default:tx/ty/tz`` to the rig. ``ik_control`` and ``ik_effector``
    (the provider under the IK control the solver aims at) are given
    together: at zero the IK control sits where the end FK control is at
    zero, oriented like its parent's rest frame, and the effector has the
    limb's orientation; the IK control's rest frame is turned about its
    origin when that needs it. ``pole_control`` gets as zero its rest
    position carried from the rest pose to the zero pose by the control
    before the end.

    Returns a dict:

    ``defaults``
        ``{attribute path: value}``, the authored avar defaults.
    ``zero_frames``
        Per FK control, its rest-space frame at zero (rows of a 4x4).
    ``ik_zero_frame``, ``pole_zero_frame``
        The same for the IK and pole controls; identity when not given.
    ``ik_rest_reoriented``
        Whether the IK control's ``rest:space`` was turned.

    A rig that writes the root control's translation avars reads them in
    the zero frame afterwards; re-express such a writer with
    ``zero_frames[0]``. Raises ``ValueError`` for a malformed limb or a
    rest that is not rigid; nothing is authored then.
    """
    return _native.set_limb_zero_pose(stage, fk_controls, orientation,
                                      ik_control, ik_effector, pole_control)


def mirror_control_frames(stage, pairs, mirror_translation=True):
    """Make the second control of each pair the behaviour mirror of the first.

    Equal avar values on the two controls then give mirror-image motion,
    across the rest space's YZ plane, on every rotate and translate
    channel. ``pairs`` is a sequence of ``(first, second)`` control paths,
    in any order. Authors at ``stage``'s edit
    target and never evaluates the rig.

    The second control's rest axes become the first's, reflected and
    negated, about its own rest origin; its ``avars:rotationSign`` becomes
    ``(1, 1, 1)`` and, with ``mirror_translation``, its
    ``avars:unitScaleFactor`` turns negative. Providers under a turned
    control keep their rest placement and its guide keeps its shape. A
    ``<name>_offset`` ``RigExecJoint`` under each turned control holds its
    previous frame, and every ``RigExecFkChain`` that drove a joint from
    the control drives it from that joint instead, so the rest pose is
    unchanged.

    Returns a dict of parallel lists ``reoriented`` (control paths),
    ``offset_joints`` and ``previous_to_new`` (3x3 rows: previous rest
    rotation times the inverse of the new one), and ``retargeted_chains``.
    A value the rig writes into a turned control's default or avar
    translation is re-expressed with ``previous_to_new``.

    Raises ``ValueError`` for a missing control, a control named as the
    second of two pairs, a rest that is not rigid, or an offset joint name
    already in use; nothing is authored then.
    """
    return _native.mirror_control_frames(stage, pairs, mirror_translation)


__all__ = ["set_limb_zero_pose", "mirror_control_frames"]
