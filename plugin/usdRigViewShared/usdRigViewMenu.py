from pxr.Usdviewq.qt import QtWidgets

_SUBMENU_RANKS = {"Viewport": 10, "General Editors": 20,
                  "Animation Editors": 30}
_MENU_RANK = "rigExecMenuRank"
_COMMAND = "usdRigCommandPlugin"


def _Rank(action):
    return action.property(_MENU_RANK)


def _OrderTopLevel(qMenu):
    for child in qMenu.children():
        if isinstance(child, QtWidgets.QMenu) and \
                child.title() in _SUBMENU_RANKS:
            child.menuAction().setProperty(_MENU_RANK,
                                           _SUBMENU_RANKS[child.title()])
    actions = qMenu.actions()
    ranks = [_Rank(action) for action in actions]
    ranked = sorted((action for action, rank in zip(actions, ranks)
                     if rank is not None), key=_Rank)
    slots = iter(ranked)
    ordered = [action if rank is None else next(slots)
               for action, rank in zip(actions, ranks)]
    if ordered == actions:
        return
    before = None
    for action in reversed(ordered):
        if _Rank(action) is not None:
            qMenu.removeAction(action)
            qMenu.insertAction(before, action)
        before = action


def AddToRigExecMenu(plugUIBuilder, submenu, commandPlugin, rank):
    top = plugUIBuilder.findOrCreateMenu("RigExec")
    menu = top if submenu is None else top.findOrCreateSubmenu(submenu)
    qMenu = menu._qMenu
    for action in qMenu.actions():
        if action.property(_COMMAND) is commandPlugin:
            _OrderTopLevel(top._qMenu)
            return action

    action = menu.addItem(commandPlugin)
    action.setProperty(_COMMAND, commandPlugin)
    action.setProperty(_MENU_RANK, rank)
    for other in qMenu.actions():
        if other == action:
            break
        otherRank = _Rank(other)
        if otherRank is not None and otherRank > rank:
            qMenu.removeAction(action)
            qMenu.insertAction(other, action)
            break
    _OrderTopLevel(top._qMenu)
    return action
