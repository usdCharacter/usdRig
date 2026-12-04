#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""SelectionSink over usdview's prim tree (dataModel.selection)."""


class UsdviewSelection:
    """The usdview SelectionSink: usdview's selection and its prim tree.

    Reads and replaces ``usdviewApi.dataModel.selection`` and scrolls the
    prim tree through the app controller, the only code below the host's
    own windows that touches either.
    """

    def __init__(self, usdviewApi):
        self._api = usdviewApi

    def _selection(self):
        api = self._api
        dataModel = getattr(api, "dataModel", None) if api else None
        return getattr(dataModel, "selection", None) if dataModel else None

    def available(self):
        return bool(self._selection())

    def prims(self):
        return self._selection().getPrims()

    def props(self):
        return self._selection().getProps()

    def focus_prim(self):
        getFocusPrim = getattr(self._selection(), "getFocusPrim", None)
        if getFocusPrim is None:
            return None
        try:
            return getFocusPrim()
        except Exception:
            return None

    def show_prims(self, prims):
        selection = self._selection()
        with selection.batchPrimChanges:
            selection.clearPrims()
            for prim in prims:
                selection.addPrim(prim)

    def show_props(self, props):
        selection = self._selection()
        with selection.batchPropChanges:
            selection.clearProps()
            for prop in props:
                selection.addProp(prop)

    def reveal(self, prim):
        if not self._api or not prim:
            return
        try:
            appController = getattr(
                self._api, "_UsdviewApi__appController", None
            )
            if not appController:
                return

            item = appController._getItemAtPath(prim.GetPath(), ensureExpanded=True)
            if (
                item
                and hasattr(appController, "_ui")
                and hasattr(appController._ui, "primView")
            ):
                # Scroll to make the item visible, centered if possible
                appController._ui.primView.scrollToItem(item)
        except Exception:
            pass
