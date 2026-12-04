#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The usdview host adapter: usdview's implementations of the model ports.

UsdviewSettings is the SettingsPort over state.json, UsdviewSelection the
SelectionSink over the prim tree. Importing this package needs no usdview:
each adapter only calls the usdview objects it is handed.
"""

from .internal.selection import UsdviewSelection
from .internal.settings import UsdviewSettings

__all__ = ["UsdviewSelection", "UsdviewSettings"]
