#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The Noodles Editor: a node-graph editor for USD stages.

Embedders open the editor through ``UsdNoodles.api``. Importing the package
registers the usdview plugin (host/usdview) when Qt and pxr.Usdviewq are
available, and does nothing more when they are not.
"""

import sys as _sys

from .host.usdview import register as _register

_HAS_QT = _register(_sys.modules[__name__])
del _sys, _register
