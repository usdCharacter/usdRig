#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""
NoodlesConfig - Unified configuration access layer for the usdNoodles editor.

NoodlesConfig is the editor's one entry point for settings. It delegates to
an injected SettingsPort (UsdNoodles.model): the host builds the port and
hands it to open_editor(), and tests inject a fake. With no port, every lookup
answers the caller's default and set() warns, as before initialization.

The usdview host's port (host/usdview UsdviewSettings) reads and writes the
noodles StateSource in ~/.usdview/state.json, whose defaults are in
NoodlesSettingsDataModel.

Usage:
    # The host injects its port (open_editor(settings=port) does this)
    NoodlesConfig.initialize(port)

    # Access config values anywhere
    fontSize = NoodlesConfig.get("nodeTitleFontSize", 24.0)
    linkWidth = NoodlesConfig.get("linkLineWidth", 10.0)

    # Save settings
    NoodlesConfig.save()

    # Tests: swap in a fake port and put the previous one back
    previous = NoodlesConfig.inject(fake)
    NoodlesConfig.inject(previous)
"""

from pxr import Tf


class NoodlesConfig:
    """
    Singleton configuration manager over the injected SettingsPort.
    Provides simple API for accessing settings throughout the editor.
    """

    _instance = None
    _port = None  # SettingsPort (None: answer defaults)
    _uiState = None  # Host UI layout state (usdview: NoodlesUIState)

    @classmethod
    def initialize(cls, settings, uiState=None):
        """
        Install the host's settings port.

        Args:
            settings: SettingsPort the host built (usdview: UsdviewSettings)
            uiState: The host's UI layout state, kept for uiState() (optional)
        """
        if cls._instance is None:
            cls._instance = cls()
        cls._port = settings
        if uiState is not None:
            cls._uiState = uiState

    @classmethod
    def inject(cls, port):
        """Install *port* (a SettingsPort, or None) and return the previous one."""
        previous = cls._port
        cls._port = port
        return previous

    @classmethod
    def get(cls, key, default=None):
        """
        Get a configuration value.

        Args:
            key: Setting key (e.g., "nodeTitleFontSize")
            default: Fallback if the port has no such setting (or no port)

        Returns:
            Configuration value
        """
        port = cls._port
        if port is not None:
            return port.get(key, default)
        return default

    @classmethod
    def set(cls, key, value):
        """
        Set a configuration value through the port.

        To persist changes, call save() after setting values.

        Args:
            key: Setting key (e.g., "nodeTitleFontSize")
            value: New value for the setting
        """
        port = cls._port
        if port is None or not port.set(key, value):
            Tf.Warn(f"Attempted to set unknown config key: {key}")

    @classmethod
    def settings(cls):
        """
        Get the object the preference dialogs edit, for advanced use.

        Returns:
            The port's source (usdview: NoodlesSettingsDataModel) or None if
            no port is installed
        """
        port = cls._port
        return port.source() if port is not None else None

    @classmethod
    def uiState(cls):
        """
        Get direct access to the host's UI state for UI state management.

        Returns:
            NoodlesUIState instance or None if not initialized
        """
        return cls._uiState

    @classmethod
    def save(cls):
        """
        Persist current settings through the port (usdview: Settings.save()
        writes ~/.usdview/state.json).
        """
        port = cls._port
        if port is not None:
            port.save()

    @classmethod
    def isInitialized(cls):
        """
        Check if a settings port is installed.

        Returns:
            True if initialized, False otherwise
        """
        return cls._port is not None
