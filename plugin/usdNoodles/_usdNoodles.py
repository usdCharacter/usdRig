#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Compatibility module: every name of the former ``_usdNoodles`` extension.

The noodles bindings are now two extensions behind the facades
``UsdNoodles.native.core`` and ``UsdNoodles.native.render``. This module
re-exports both so that ``from UsdNoodles import _usdNoodles`` and the
package's ``Tf.PreparePythonModule()`` keep working while callers move to
the facades. It goes away once nothing imports it; new code imports the
facades instead.

It leaves no other names behind (no ``__all__`` either):
PreparePythonModule copies this module's namespace into the UsdNoodles
package.
"""

from .native import core as _core
from .native import render as _render

for _facade in (_core, _render):
    globals().update(
        (name, getattr(_facade, name)) for name in _facade.__all__)
del _core, _render, _facade
