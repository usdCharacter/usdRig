#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

# (c) Meta Platforms, Inc. and affiliates. Confidential and proprietary.

"""Registers the Noodles Editor as a usdview plugin.

register() is what the UsdNoodles package runs on import. It needs Qt and
pxr.Usdviewq, so it imports the editor windows only when called, and returns
False (registering nothing) when they are not importable.
"""

import sys
import types

from pxr import Plug, Tf

# The names the UsdNoodles package has always offered at its top level.
_EDITOR_NAMES = (
    "GetEditorManager",
    "GetLayerEditorManager",
    "NoodlesEditorManager",
    "NoodlesEditorWidget",
    "NoodlesEditorWindow",
    "NoodlesLayerEditorManager",
    "NoodlesLayerEditorWidget",
    "NoodlesLayerEditorWindow",
    "NoodlesPluginContainer",
    "ShowNoodlesEditor",
    "ShowNoodlesLayerEditor",
)

_INSTALLED_COPY = "pxr.UsdNoodles"


def register(package):
    """Define the plugin container under ``package``; True when Qt is available.

    ``package`` is the UsdNoodles module. Its plugInfo.json declares the
    container as "UsdNoodles.NoodlesPluginContainer", so the editor names are
    set on it and the container takes its module name.
    """
    try:
        from . import editor
    except ImportError:
        return False

    for name in _EDITOR_NAMES:
        setattr(package, name, getattr(editor, name))
    # Tf.Type.Define uses __module__ to build the type path that must match
    # plugInfo.json ("UsdNoodles.NoodlesPluginContainer"). Since the class
    # lives in the editor module, we patch __module__ so the plugin registry
    # finds it.
    editor.NoodlesPluginContainer.__module__ = package.__name__
    Tf.Type.Define(editor.NoodlesPluginContainer)
    _supersedeInstalledCopy(package.__name__)
    return True


def _supersedeInstalledCopy(packageName):
    """Make this copy the process's only Noodles Editor.

    An OpenUSD built from PR #4156 with noodles installs the editor this
    package was localized from as ``pxr.UsdNoodles``, on the standard plugin
    path. When both are registered, usdview loads both, both containers
    register the same command names, and usdview answers the duplicate by
    loading *no* plugins. Leaving this copy unregistered avoids that but runs
    the installed editor instead, which predates everything added here --
    double-click rename among it -- so the editor silently lacks features.

    usdview loads plugins in name order, and "UsdNoodles" sorts before
    "pxr.UsdNoodles", so this runs first. It puts a stand-in module in the
    installed package's place, whose container registers nothing. usdview's
    ``import pxr.UsdNoodles`` then finds the stand-in, and the installed
    package, native module included, is never imported. If something did import
    it first, its container is disarmed instead.
    """
    if Plug.Registry().GetPluginWithName(_INSTALLED_COPY) is None:
        return

    from pxr.Usdviewq import plugin as usdviewPlugin

    def _registerNothing(self, plugRegistry, plugCtx):
        pass

    def _configureNothing(self, plugRegistry, plugUIBuilder):
        pass

    installed = sys.modules.get(_INSTALLED_COPY)
    if installed is not None:
        container = getattr(installed, "NoodlesPluginContainer", None)
        if container is not None:
            container.registerPlugins = _registerNothing
            container.configureView = _configureNothing
        return

    # Tf.Type.Define names the type from __module__ and __name__, so the
    # stand-in claims exactly the type the installed plugInfo.json declares.
    standIn = types.new_class(
        "NoodlesPluginContainer", (usdviewPlugin.PluginContainer,))
    standIn.__module__ = _INSTALLED_COPY
    standIn.__doc__ = "Superseded by UsdNoodles; registers nothing."
    standIn.registerPlugins = _registerNothing
    standIn.configureView = _configureNothing

    module = types.ModuleType(
        _INSTALLED_COPY, "Stand-in: the in-repo UsdNoodles supersedes this copy.")
    module.NoodlesPluginContainer = standIn
    module.SUPERSEDED_BY = packageName
    sys.modules[_INSTALLED_COPY] = module
    import pxr
    pxr.UsdNoodles = module
    Tf.Type.Define(standIn)
