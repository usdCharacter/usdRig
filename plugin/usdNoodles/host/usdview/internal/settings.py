#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""SettingsPort over usdview's state.json settings tree."""


class UsdviewSettings:
    """The usdview SettingsPort: the noodles StateSource in state.json.

    *data* is the NoodlesSettingsDataModel the host attached to usdview's
    settings (noodlesSettings.noodlesSettingsFor). A known key is an
    attribute of it; saving saves usdview's whole settings tree.
    """

    def __init__(self, data):
        self._data = data

    def get(self, key, default=None):
        data = self._data
        if data and hasattr(data, key):
            return getattr(data, key)
        return default

    def set(self, key, value):
        data = self._data
        if data and hasattr(data, key):
            setattr(data, key, value)
            return True
        return False

    def save(self):
        data = self._data
        parent = data._parentStateSource if data else None
        if parent:
            parent.save()

    def source(self):
        return self._data
