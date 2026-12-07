#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The noodles C++ fork and its two Python extension modules.

Import the extensions through ``UsdNoodles.native.core`` (no OpenGL) and
``UsdNoodles.native.render`` (OpenGL); those facades are the only modules
that import ``_noodlesCore`` and ``_noodlesRender`` directly.
"""
