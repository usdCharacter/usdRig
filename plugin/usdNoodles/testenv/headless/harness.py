#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""
NoodlesTestHarness — headless Qt/OpenGL setup for testing GraphView.

Handles QApplication creation, offscreen platform configuration,
GraphView instantiation, and screenshot capture. Works on Linux
(OSMesa), macOS (Apple software GL), and Windows (desktop OpenGL).

Usage:
    harness = NoodlesTestHarness()
    harness.setup()
    stage, parent_path = harness.create_empty_stage()
    harness.load_stage(stage)
    image = harness.capture_screenshot()
    harness.teardown()
"""

import os
import sys


class GLNotAvailableError(RuntimeError):
    """Raised when the offscreen platform cannot provide an OpenGL context."""

    pass


def _configure_offscreen_env():
    """Set environment variables for headless Qt/GL before any Qt import.

    Platform strategy:
    - Linux: Use QT_QPA_PLATFORM=offscreen + OSMesa (no display in CI).
    - macOS: Use native Cocoa plugin — the macOS offscreen plugin does NOT
      support OpenGL. Use WA_DontShowOnScreen to hide the window instead.
    - Windows: Use QT_QPA_PLATFORM=offscreen + force desktop OpenGL
      (ANGLE doesn't support GLSL 4.1 Core shaders).

    MUST be called before QApplication construction.
    """
    if sys.platform == "linux":
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    elif sys.platform == "win32":
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        os.environ.setdefault("QT_OPENGL", "desktop")
    # macOS: do NOT set QT_QPA_PLATFORM — use native Cocoa plugin


class NoodlesTestHarness:
    """Manages headless GraphView lifecycle for testing.

    All Qt/pxr imports are deferred to setup() to avoid triggering
    PySide6 loading during test listing (which fails if shared libs
    like libpcre.so.1 are missing from the PAR).
    """

    def __init__(self, width=800, height=600):
        self.width = width
        self.height = height
        self.app = None
        self.graph_view = None
        self._owns_app = False

    def setup(self):
        """Create QApplication and GraphView in offscreen mode.

        Raises:
            GLNotAvailableError: If the offscreen platform cannot provide
                an OpenGL context (e.g. macOS without OSMesa).
        """
        # Configure env BEFORE importing Qt
        _configure_offscreen_env()

        # Now import Qt (deferred from module level to avoid PySide6
        # import failures during test listing)
        from pxr.Usdviewq.qt import QtCore, QtWidgets

        self._QtCore = QtCore

        # Force desktop OpenGL on Windows before QApplication construction
        if sys.platform == "win32":
            QtCore.QCoreApplication.setAttribute(
                QtCore.Qt.ApplicationAttribute.AA_UseDesktopOpenGL
            )

        # Create QApplication if one doesn't exist (singleton constraint)
        self.app = QtWidgets.QApplication.instance()
        if self.app is None:
            self.app = QtWidgets.QApplication([])
            self._owns_app = True

        # Import GraphView after QApplication exists
        from UsdNoodles.api import open_editor
        try:
            self.graph_view = open_editor(parent=None)
        except Exception as e:
            raise GLNotAvailableError(
                f"Failed to create GraphView — GL may not be available "
                f"on this offscreen platform: {e}"
            ) from e

        self.graph_view.resize(self.width, self.height)

        # WA_DontShowOnScreen + show() makes isVisible() return True
        # without needing a display server. This bypasses the guard
        # in paintGL() at graphView.py:2580.
        self.graph_view.setAttribute(
            QtCore.Qt.WidgetAttribute.WA_DontShowOnScreen, True
        )
        self.graph_view.show()

        # Force GL initialization (loads fonts, shaders, render managers)
        self.graph_view.initializeGL()

        # Verify GL actually initialized
        if not self.graph_view.initialized:
            raise GLNotAvailableError(
                "GraphView GL initialization failed — the offscreen "
                "platform may not support OpenGL. On Linux, ensure "
                "OSMesa is available."
            )

    def teardown(self):
        """Clean up GL resources and widgets."""
        if self.graph_view is not None:
            self.graph_view.close()
            self.graph_view.deleteLater()
            self.graph_view = None

        if self._owns_app and self.app is not None:
            self.app.processEvents()

    def create_empty_stage(self):
        """Create an in-memory USD stage with an empty plain parent prim.

        New nodes are authored under the parent prim, so they stay out of
        the stage graph's root-children adoption.

        Returns:
            tuple: (stage, parent_path_str) e.g. (stage, "/TestGraph")
        """
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        parent_path = "/TestGraph"
        stage.DefinePrim(parent_path, "Scope")
        return stage, parent_path

    def load_stage(self, stage):
        """Open an empty stage graph on *stage* in the GraphView."""
        self.graph_view.session.loadStage(stage)

    def load_stage_with_nodes(self, stage, parent_path="/"):
        """Load *stage* and graph every child of *parent_path* as a node.

        ``loadStage`` opens an empty graph; the children are added the way
        the editor adds prims (``_addPrimAsNode``) and their links are
        rebuilt from USD.

        Returns:
            list[str]: the node ids added.
        """
        gv = self.graph_view
        gv.session.loadStage(stage)
        parent = stage.GetPrimAtPath(parent_path)
        added = []
        if parent and parent.IsValid():
            for child in parent.GetChildren():
                gv.session._addPrimAsNode(child, stage, added)
        gv.session._rebuildLinks()
        if gv.session.nodes:
            gv.session.frameScene()
        return added

    def render_frame(self):
        """Force a single render pass (offscreen)."""
        gv = self.graph_view
        gv.makeCurrent()
        gv._paintGLInner()
        gv.doneCurrent()

    def capture_screenshot(self):
        """Render and capture the framebuffer as a QImage.

        Returns:
            QImage: The captured framebuffer contents
        """
        self.render_frame()
        self.graph_view.makeCurrent()
        image = self.graph_view.grabFrameBuffer()
        self.graph_view.doneCurrent()
        return image

    def save_screenshot(self, path):
        """Render and save a screenshot to disk as PNG.

        Returns:
            bool: True if saved successfully
        """
        image = self.capture_screenshot()
        return image.save(path, "PNG")
