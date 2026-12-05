#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Population and reconciliation: a stage in, ``GraphDelta`` lists out.

Nothing here mutates a graph or a view; the caller applies the deltas
(``NodeGraphStage.load``, the view model's stage handlers).
"""
