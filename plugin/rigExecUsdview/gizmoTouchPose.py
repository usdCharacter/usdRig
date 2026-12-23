"""What the viewport gizmo asks of TouchPose, which shares its stage view."""
import sys


def _Controller(usdviewApi):
    """`usdviewApi`'s TouchPose controller when one was built, else None.

    Looked up, not imported: the handles ask on every rebuild, and a session
    that never loaded the module has no controller in it. Never constructs
    one, which would load the mesh.
    """
    module = sys.modules.get("touchPoseUI")
    try:
        return (module.TouchPoseController.ForApi(usdviewApi)
                if module is not None else None)
    except Exception:
        return None


def IsActive(usdviewApi):
    """True while THIS session's TouchPose is running its own marquee.

    TouchPose selects touch REGIONS with the identical gesture and the
    identical three modes, and both filters sit on the same stage view, so
    without this an animator with TouchPose on would get two selections
    applied to one drag -- and which one landed last would depend on the
    order the panels happened to be opened in. The native marquee stands
    down for as long as TouchPose is on; it is the one that knows about the
    skin.

    STANDING DOWN IS NOT DROPPING OUT. It used to be: while TouchPose was
    on, a box round the IK controls selected nothing, because regions only
    cover the mesh and nothing else was looking. So TouchPose now folds
    `gizmoMarquee.ControlsInBand` into its own pick
    (touchPoseUI.TouchPoseController._ControlsInBand) and the band catches
    controls either way. Box selection is native to RigExec; which subsystem
    happens to own the drag is not something the animator should be able to
    feel.
    """
    controller = _Controller(usdviewApi)
    return controller is not None and bool(controller.active)


def HidesHandles(usdviewApi, paths):
    """True when a selection of `paths` was picked off skin that TouchPose
    poses by pulling on it, so no manipulator is wanted on it.

    Which selection that was is TouchPose's to remember. The artist's own
    show and hide of the viewport tools stays the artist's.
    """
    controller = _Controller(usdviewApi)
    try:
        return controller is not None and controller.HidesGizmo(paths)
    except Exception:
        return False
