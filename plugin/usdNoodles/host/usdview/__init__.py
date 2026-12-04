#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The usdview host adapter: usdview's implementations of the model ports.

UsdviewSettings is the SettingsPort over state.json, UsdviewSelection the
SelectionSink over the prim tree, and register() defines the usdview plugin
container that opens the editor windows. Importing this package needs no
usdview: each adapter only calls the usdview objects it is handed, and
register() imports the Qt windows only when it runs.
"""

from .internal.plugin import register
from .internal.selection import UsdviewSelection
from .internal.settings import UsdviewSettings

__all__ = ["UsdviewSelection", "UsdviewSettings", "register"]
